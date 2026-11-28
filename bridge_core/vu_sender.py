"""
VU meter sender: Windows output levels -> ESP32 over UDP.

Packet (7 bytes): b"VU2" + avgL + avgR + peakL + peakR, each 0..255 on a dB scale:
    0 = VU_FLOOR_DB (or silence), 255 = 0 dBFS (full scale).
  - avg  = RMS-like level integrated over ~VU_INTEGRATION_S (what a real VU needle shows) -> the bar
  - peak = highest sample peak since the previous packet                             -> the peak marker
The ESP draws the bars, peak-hold and decay; the PC only measures and sends.

Windows' meter returns the peak of the most recent ~10 ms, so we sample it at SAMPLE_HZ
(faster than we send) to catch short peaks and to build a smooth average.

Sends only while there is signal, plus a short tail of zeros so the ESP bars drop.
Runs in its own daemon thread; any error is logged and retried (never kills the bridge).
"""

from __future__ import annotations

import math
import socket
import sys
import threading
import time

# Display scale (dB of the measured level): byte 0 = VU_FLOOR_DB, byte 255 = VU_TOP_DB.
# VU_TOP_DB > 0 leaves headroom like a real VU: full scale (0 dBFS) lands on the first red
# segment, so the bar (average) sits in green/yellow and only full-scale peaks reach red.
# Tunable without reflashing the ESP: --vu-floor-db / --vu-top-db.
VU_FLOOR_DB = -30.0
VU_TOP_DB = 3.0
VU_INTEGRATION_S = 0.3    # abs mode: averaging time constant for the bar (classic VU ~300 ms)

# auto mode (default): scale follows the music. Heavily compressed tracks vary only ~3 dB,
# which barely moves a fixed dB scale; here the bar shows the level RELATIVE to the track's
# recent loudness, normalized by its recent variation, so every track "dances".
AUTO_BAR_TAU_S = 0.025    # bar smoothing (fast, lively; the ESP adds gravity on the way down)
AUTO_REF_TAU_S = 2.5      # how fast the reference loudness / variation follow the track
# Tuned offline on 12 s of live music (2026-11-28): 0.4/1.7 sat in red 24% of the time;
# 0.35/2.5 + knee 0.7 -> median at half height, 90% of the time below segment 16/22, red ~3%.
AUTO_CENTER = 0.35        # where the reference loudness sits on the bar (0..1)
AUTO_SPAN_DEV = 2.5       # bar range = this many "typical deviations" (smaller = more movement)
AUTO_KNEE = 0.7           # above this height the bar is soft-compressed (tanh), like a needle near full scale
AUTO_MIN_DEV_DB = 0.75    # floor for the deviation, so near-constant signals don't explode
SAMPLE_HZ = 100.0         # meter sampling rate (packets are sent at --vu-fps)
SILENCE_PEAK = 0.0005     # below this (~ -66 dBFS) we treat the output as silent
TAIL_S = 1.0              # keep sending zeros this long after the signal stops
DEVICE_RECHECK_S = 5.0    # re-bind to the default device periodically (user may switch output)


def level_to_byte(p: float, floor_db: float = VU_FLOOR_DB, top_db: float = VU_TOP_DB) -> int:
    """Linear amplitude 0..1 -> 0..255 on the floor_db..top_db scale."""
    if p <= SILENCE_PEAK:
        return 0
    db = 20.0 * math.log10(min(p, 1.0))
    v = (db - floor_db) / (top_db - floor_db)
    return max(0, min(255, int(round(v * 255))))


# Backward-compatible name (used by older tests/tools).
peak_to_byte = level_to_byte


def _db(p: float) -> float:
    return -120.0 if p <= 1e-6 else 20.0 * math.log10(min(p, 1.0))


class AutoScale:
    """Maps dB levels to 0..1 relative to the track's recent loudness and variation."""

    def __init__(self, update_hz: float) -> None:
        self.k = 1.0 - math.exp(-1.0 / (update_hz * AUTO_REF_TAU_S))
        self.ref = None  # type: float | None
        self.dev = 3.0

    def update(self, db: float) -> None:
        if self.ref is None:
            self.ref = db
            return
        self.ref += self.k * (db - self.ref)
        self.dev += self.k * (abs(db - self.ref) - self.dev)

    def pos(self, db: float) -> float:
        if self.ref is None:
            return 0.0
        span = AUTO_SPAN_DEV * max(self.dev, AUTO_MIN_DEV_DB)
        v = AUTO_CENTER + (db - self.ref) / span
        if v > AUTO_KNEE:  # soft knee: approaching the top gets progressively harder
            v = AUTO_KNEE + (1.0 - AUTO_KNEE) * math.tanh((v - AUTO_KNEE) / (1.0 - AUTO_KNEE))
        return v


def _pos_to_byte(v: float) -> int:
    return max(0, min(255, int(round(v * 255))))


def _run(host: str, port: int, fps: float, verbose: bool, floor_db: float, top_db: float, mode: str = "auto") -> None:
    from bridge_core.win_peak_meter import WinPeakMeter  # import here: COM init must happen on this thread

    send_period = 1.0 / max(1.0, fps)
    sample_period = 1.0 / SAMPLE_HZ
    alpha = 1.0 - math.exp(-sample_period / VU_INTEGRATION_S)  # abs mode: EMA of the mean square
    a_bar = 1.0 - math.exp(-sample_period / AUTO_BAR_TAU_S)      # auto mode: fast bar smoothing
    auto = AutoScale(max(1.0, fps))
    fast = [0.0, 0.0]

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    addr = None
    meter = None
    last_signal = 0.0
    last_recheck = 0.0
    last_send = 0.0
    last_name = ""
    ms = [0.0, 0.0]        # mean square (EMA) per channel -> avg level
    pk = [0.0, 0.0]        # max peak since last packet
    while True:
        t0 = time.monotonic()
        try:
            if addr is None:
                addr = (socket.gethostbyname(host), port)  # resolve once (supports a hostname too)
                if verbose:
                    print(f"[VU] sending to {addr[0]}:{addr[1]} at {fps:.0f} fps", flush=True)
            if meter is None:
                meter = WinPeakMeter()
                last_recheck = t0
            elif t0 - last_recheck >= DEVICE_RECHECK_S:
                meter.reopen()
                last_recheck = t0
            if verbose and meter.device_name != last_name:
                last_name = meter.device_name
                print(f"[VU] metering device: {last_name}", flush=True)

            levels = meter.read()
            for ch in (0, 1):
                v = levels[ch]
                ms[ch] += alpha * (v * v - ms[ch])
                fast[ch] += a_bar * (v - fast[ch])
                if v > pk[ch]:
                    pk[ch] = v
            signal = max(levels) > SILENCE_PEAK
            if signal:
                last_signal = t0

            if t0 - last_send >= send_period:
                last_send = t0
                if t0 - last_signal <= TAIL_S:
                    if mode == "abs":
                        avg = [math.sqrt(m) for m in ms]
                        b = lambda x: level_to_byte(x, floor_db, top_db)  # noqa: E731
                        payload = (b(avg[0]), b(avg[1]), b(pk[0]), b(pk[1]))
                    else:
                        if signal:  # don't let silence drag the reference down
                            auto.update(_db(max(fast)))
                        bars = [0 if fast[c] <= SILENCE_PEAK else _pos_to_byte(auto.pos(_db(fast[c]))) for c in (0, 1)]
                        # Peak line = highest point the BAR reached (classic LED peak-hold). Using the raw
                        # sample peaks here kept the peak line glued to the top in auto mode.
                        payload = (bars[0], bars[1], bars[0], bars[1])
                    sock.sendto(b"VU2" + bytes(payload), addr)
                pk = [0.0, 0.0]
        except Exception as e:  # noqa: BLE001 — keep the bridge alive whatever happens here
            if verbose:
                print(f"[VU] error: {e!r} (retrying)", file=sys.stderr, flush=True)
            if meter is not None:
                try:
                    meter.close()
                except Exception:  # noqa: BLE001
                    pass
            meter = None
            addr = None
            time.sleep(2.0)
            continue
        dt = time.monotonic() - t0
        if dt < sample_period:
            time.sleep(sample_period - dt)


def start_vu_sender(host: str, port: int, fps: float = 30.0, verbose: bool = False,
                    floor_db: float = VU_FLOOR_DB, top_db: float = VU_TOP_DB, mode: str = "auto") -> threading.Thread:
    if top_db <= floor_db:
        floor_db, top_db = VU_FLOOR_DB, VU_TOP_DB
    mode = mode if mode in ("auto", "abs") else "auto"
    t = threading.Thread(target=_run, args=(host, port, fps, verbose, floor_db, top_db, mode), name="vu-sender", daemon=True)
    t.start()
    return t
