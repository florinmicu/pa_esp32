"""
Spectrum analyser sender: PC output audio -> band levels -> ESP32 over UDP.

Captures the Windows default playback device via WASAPI loopback (PyAudioWPatch), runs an FFT
(numpy) and sends one byte per band. The ESP only draws the bars.

Packet: b"VS1" + nbands + level[0..nbands-1], each 0..255 (0 = silence, 255 = top of the display).
Purely decorative, like the VU: levels are scaled relative to the track's own recent loudness so
every kind of music fills the display.

Needs: numpy, PyAudioWPatch. Without them the bridge keeps working (VU only).
"""

from __future__ import annotations

import math
import socket
import sys
import threading
import time

try:
    import numpy as np
    import pyaudiowpatch as pa
    AVAILABLE = True
except Exception:  # noqa: BLE001
    AVAILABLE = False

# Band edges in Hz (bass on the left, treble on the right; roughly logarithmic).
# 12 bands => ~7 px per bar in the ESP's ~100 px wide column; 8 bands would give ~11 px.
# Changing this needs no reflash: the ESP lays out whatever number of bands it receives.
BAND_EDGES = [40, 80, 150, 260, 430, 700, 1100, 1800, 2900, 4700, 7500, 12000, 18000]
N_BANDS = len(BAND_EDGES) - 1

TARGET_RATE = 48000      # capture is decimated to about this rate (FFT resolution for bass)
FFT_N = 2048             # ~43 ms window at 48 kHz => 23 Hz per bin
SILENCE_RMS = 0.0004     # below this the display drops to zero
TAIL_S = 1.0             # keep sending zeros this long after the sound stops

# Display scaling (same idea as the VU's auto mode).
SPAN_DB = 42.0           # dB from the bottom of the display to the top
HEADROOM_DB = 5.0        # top of the display sits this far above the reference, so the loudest
                         # band rests just below full scale instead of pinning there
REF_TAU_S = 2.5          # how fast the reference loudness follows the music
ATTACK = 0.55            # per-frame smoothing upward (1 = instant)
TILT_DB_PER_BAND = 1.7   # lift the high bands: music has far less energy up there
DEVICE_RECHECK_S = 5.0


def _band_bins(freqs, lo: float, hi: float):
    return (freqs >= lo) & (freqs < hi)


def _run(host: str, port: int, fps: float, verbose: bool) -> None:
    period = 1.0 / max(1.0, fps)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    addr = None
    audio = None
    stream = None
    ring = None
    masks = None
    win = np.hanning(FFT_N).astype(np.float32)
    smooth = np.zeros(N_BANDS, dtype=np.float32)
    ref_db = None
    last_signal = 0.0
    last_open = 0.0
    dev_name = ""

    while True:
        t0 = time.monotonic()
        try:
            if addr is None:
                addr = (socket.gethostbyname(host), port)

            if stream is None or (t0 - last_open >= DEVICE_RECHECK_S and audio is not None
                                  and audio.get_default_wasapi_loopback()["name"] != dev_name):
                if stream is not None:
                    try:
                        stream.close()
                        audio.terminate()
                    except Exception:  # noqa: BLE001
                        pass
                audio = pa.PyAudio()
                dev = audio.get_default_wasapi_loopback()
                dev_name = dev["name"]
                rate = int(dev["defaultSampleRate"])
                chans = int(dev["maxInputChannels"])
                decim = max(1, int(round(rate / TARGET_RATE)))
                eff_rate = rate / decim
                chunk = FFT_N * decim // 4  # ~1/4 window per read => overlapping frames
                stream = audio.open(format=pa.paInt16, channels=chans, rate=rate, input=True,
                                    input_device_index=dev["index"], frames_per_buffer=chunk)
                ring = np.zeros(FFT_N, dtype=np.float32)
                freqs = np.fft.rfftfreq(FFT_N, 1.0 / eff_rate)
                masks = [_band_bins(freqs, BAND_EDGES[i], BAND_EDGES[i + 1]) for i in range(N_BANDS)]
                last_open = t0
                if verbose:
                    print(f"[SPEC] {dev_name} {rate} Hz /{decim} -> {eff_rate:.0f} Hz, {N_BANDS} benzi", flush=True)

            # --- capture one chunk, mono-mix, decimate into the ring buffer ---
            raw = np.frombuffer(stream.read(chunk, exception_on_overflow=False), dtype=np.int16)
            if raw.size == 0:
                continue
            mono = raw.reshape(-1, chans).mean(axis=1).astype(np.float32) / 32768.0
            if decim > 1:  # average groups of `decim` samples (crude but adequate anti-aliasing)
                usable = (mono.size // decim) * decim
                mono = mono[:usable].reshape(-1, decim).mean(axis=1)
            n = min(mono.size, FFT_N)
            ring = np.roll(ring, -n)
            ring[-n:] = mono[-n:]

            rms = float(np.sqrt(np.mean(ring * ring)))
            if rms > SILENCE_RMS:
                last_signal = t0
            if t0 - last_signal > TAIL_S:
                continue  # silence: stop sending, the ESP bars fall on their own

            # --- spectrum -> bands in dB ---
            mag = np.abs(np.fft.rfft(ring * win))
            vals = np.empty(N_BANDS, dtype=np.float32)
            for i, m in enumerate(masks):
                v = float(mag[m].mean()) if m.any() else 0.0
                vals[i] = v
            db = 20.0 * np.log10(np.maximum(vals, 1e-9) / (FFT_N / 4.0))
            db += np.arange(N_BANDS, dtype=np.float32) * TILT_DB_PER_BAND  # lift the treble

            cur_ref = float(db.max())
            k = 1.0 - math.exp(-period / REF_TAU_S)
            ref_db = cur_ref if ref_db is None else ref_db + k * (cur_ref - ref_db)
            ref = max(ref_db, cur_ref - 6.0)  # follow sudden loud passages quickly

            top = ref + HEADROOM_DB
            pos = np.clip((db - (top - SPAN_DB)) / SPAN_DB, 0.0, 1.0)
            # fast up, the ESP's gravity handles the way down
            smooth = np.maximum(pos, smooth + ATTACK * (pos - smooth))
            payload = bytes(int(round(v * 255)) for v in np.clip(smooth, 0.0, 1.0))
            sock.sendto(b"VS1" + bytes((N_BANDS,)) + payload, addr)

        except Exception as e:  # noqa: BLE001 — device switched / stream died: reopen and carry on
            if verbose:
                print(f"[SPEC] eroare: {e!r} (reincerc)", file=sys.stderr, flush=True)
            try:
                if stream is not None:
                    stream.close()
                if audio is not None:
                    audio.terminate()
            except Exception:  # noqa: BLE001
                pass
            stream = None
            audio = None
            addr = None
            time.sleep(2.0)
            continue

        dt = time.monotonic() - t0
        if dt < period:
            time.sleep(period - dt)


def start_spectrum_sender(host: str, port: int, fps: float = 30.0, verbose: bool = False) -> threading.Thread | None:
    if not AVAILABLE:
        if verbose:
            print("[SPEC] numpy/PyAudioWPatch lipsesc — analizorul de spectru e dezactivat", flush=True)
        return None
    t = threading.Thread(target=_run, args=(host, port, fps, verbose), name="spectrum-sender", daemon=True)
    t.start()
    return t
