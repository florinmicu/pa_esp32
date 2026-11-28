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
VU_INTEGRATION_S = 0.3    # averaging time constant for the bar (classic VU ~300 ms)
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


def _run(host: str, port: int, fps: float, verbose: bool, floor_db: float, top_db: float) -> None:
    from bridge_core.win_peak_meter import WinPeakMeter  # import here: COM init must happen on this thread

    send_period = 1.0 / max(1.0, fps)
    sample_period = 1.0 / SAMPLE_HZ
    alpha = 1.0 - math.exp(-sample_period / VU_INTEGRATION_S)  # EMA coefficient for the mean square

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
                if v > pk[ch]:
                    pk[ch] = v
            if max(levels) > SILENCE_PEAK:
                last_signal = t0

            if t0 - last_send >= send_period:
                last_send = t0
                if t0 - last_signal <= TAIL_S:
                    avg = [math.sqrt(m) for m in ms]
                    b = lambda x: level_to_byte(x, floor_db, top_db)  # noqa: E731
                    sock.sendto(b"VU2" + bytes((b(avg[0]), b(avg[1]), b(pk[0]), b(pk[1]))), addr)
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
                    floor_db: float = VU_FLOOR_DB, top_db: float = VU_TOP_DB) -> threading.Thread:
    if top_db <= floor_db:
        floor_db, top_db = VU_FLOOR_DB, VU_TOP_DB
    t = threading.Thread(target=_run, args=(host, port, fps, verbose, floor_db, top_db), name="vu-sender", daemon=True)
    t.start()
    return t
