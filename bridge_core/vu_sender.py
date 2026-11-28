"""
VU meter sender: Windows output peak levels -> ESP32 over UDP.

Packet (5 bytes): b"VU1" + L + R, where L/R are 0..255 on a dB scale:
    0 = VU_FLOOR_DB (or silence), 255 = 0 dBFS (full scale).
The ESP draws the bars, peak-hold and decay; the PC only samples and sends.

Sends only while there is signal, plus a short tail of zeros so the ESP bars drop.
Runs in its own daemon thread; any error is logged and retried (never kills the bridge).
"""

from __future__ import annotations

import math
import socket
import sys
import threading
import time

VU_FLOOR_DB = -48.0       # bottom of the scale; must match VU_FLOOR_DB comment on the ESP side
SILENCE_PEAK = 0.0005     # below this (~ -66 dBFS) we treat the output as silent
TAIL_S = 1.0              # keep sending zeros this long after the signal stops
DEVICE_RECHECK_S = 5.0    # re-bind to the default device periodically (user may switch output)


def peak_to_byte(p: float) -> int:
    if p <= SILENCE_PEAK:
        return 0
    db = 20.0 * math.log10(min(p, 1.0))
    v = (db - VU_FLOOR_DB) / (-VU_FLOOR_DB)
    return max(0, min(255, int(round(v * 255))))


def _run(host: str, port: int, fps: float, verbose: bool) -> None:
    from bridge_core.win_peak_meter import WinPeakMeter  # import here: COM init must happen on this thread

    period = 1.0 / max(1.0, fps)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    addr = None
    meter = None
    last_signal = 0.0
    last_recheck = 0.0
    last_name = ""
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

            left, right = meter.read()
            if max(left, right) > SILENCE_PEAK:
                last_signal = t0
            if t0 - last_signal <= TAIL_S:
                sock.sendto(b"VU1" + bytes((peak_to_byte(left), peak_to_byte(right))), addr)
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
        if dt < period:
            time.sleep(period - dt)


def start_vu_sender(host: str, port: int, fps: float = 30.0, verbose: bool = False) -> threading.Thread:
    t = threading.Thread(target=_run, args=(host, port, fps, verbose), name="vu-sender", daemon=True)
    t.start()
    return t
