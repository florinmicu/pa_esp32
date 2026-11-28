"""
Windows media sessions (SMTC = System Media Transport Controls) as a player backend.

Whatever app publishes "now playing" to Windows (YouTube in Edge/Chrome/Firefox, Spotify,
Media Player, Netflix, ...) — the same info shown in the Windows volume flyout — becomes a source
for /state and /cmd when foobar is not playing.

Requires the `winsdk` package (pip install winsdk). If it is missing, everything here degrades to
"not available" and the bridge keeps working with foobar only.

All WinRT calls run on ONE background thread with its own asyncio loop; callers get results
with a short timeout, so a stuck media app can never block the HTTP bridge.
"""

from __future__ import annotations

import asyncio
import threading
import unicodedata
from dataclasses import dataclass

try:
    from winsdk.windows.media.control import (
        GlobalSystemMediaTransportControlsSessionManager as _Manager,
        GlobalSystemMediaTransportControlsSessionPlaybackStatus as _Status,
    )
    AVAILABLE = True
except Exception:  # noqa: BLE001 — winsdk missing or WinRT unavailable
    AVAILABLE = False

CALL_TIMEOUT_S = 1.0

# Friendly names for common apps (source_app_user_model_id -> label shown on the ESP).
_APP_LABELS = {
    "msedge": "Edge",
    "chrome": "Chrome",
    "firefox": "Firefox",
    "opera": "Opera",
    "brave": "Brave",
    "spotify": "Spotify",
    "netflix": "Netflix",
    "zunemusic": "Media Player",
    "vlc": "VLC",
    "foobar2000": "foobar",
}


@dataclass
class MediaInfo:
    state: str      # play | pause | stop
    title: str
    artist: str
    app: str        # friendly app label


def ascii_fold(text: str) -> str:
    """'Magyarország Ț' -> 'Magyarorszag T' (the ESP's built-in TFT font is ASCII only)."""
    norm = unicodedata.normalize("NFKD", text or "")
    out = "".join(c for c in norm if not unicodedata.combining(c))
    return out.encode("ascii", "replace").decode("ascii").replace("?", "")


def _app_label(aumid: str) -> str:
    a = (aumid or "").lower()
    for key, label in _APP_LABELS.items():
        if key in a:
            return label
    # e.g. "Company.App_hash!App" or "something.exe"
    tail = (aumid or "?").split("!")[-1].split("\\")[-1]
    return tail[:-4] if tail.lower().endswith(".exe") else tail


class _Worker:
    def __init__(self) -> None:
        self._loop = asyncio.new_event_loop()
        self._mgr = None
        t = threading.Thread(target=self._loop.run_forever, name="smtc", daemon=True)
        t.start()

    def run(self, coro_fn):
        fut = asyncio.run_coroutine_threadsafe(coro_fn(), self._loop)
        return fut.result(timeout=CALL_TIMEOUT_S)

    async def manager(self):
        if self._mgr is None:
            self._mgr = await _Manager.request_async()
        return self._mgr

    def reset(self) -> None:
        self._mgr = None


_worker = None  # type: _Worker | None
_worker_lock = threading.Lock()


def _get_worker() -> _Worker:
    global _worker
    with _worker_lock:
        if _worker is None:
            _worker = _Worker()
        return _worker


def _status_to_state(st) -> str:
    if st == _Status.PLAYING:
        return "play"
    if st == _Status.PAUSED:
        return "pause"
    return "stop"


async def _pick_session(mgr):
    """Prefer a session that is actually playing; otherwise Windows' 'current' session."""
    sessions = list(mgr.get_sessions())
    for s in sessions:
        try:
            if s.get_playback_info().playback_status == _Status.PLAYING:
                return s
        except Exception:  # noqa: BLE001
            continue
    return mgr.get_current_session()


def get_info() -> MediaInfo | None:
    """Now-playing info of the most relevant Windows media session, or None."""
    if not AVAILABLE:
        return None
    w = _get_worker()

    async def _q():
        mgr = await w.manager()
        s = await _pick_session(mgr)
        if s is None:
            return None
        props = await s.try_get_media_properties_async()
        st = _status_to_state(s.get_playback_info().playback_status)
        return MediaInfo(
            state=st,
            title=ascii_fold(props.title or "") or "-",
            artist=ascii_fold(props.artist or "") or "-",
            app=_app_label(s.source_app_user_model_id),
        )

    try:
        return w.run(_q)
    except Exception:  # noqa: BLE001 — timeout / WinRT error: drop the cached manager and report nothing
        w.reset()
        return None


def control(cmd: str) -> None:
    """PREV / NEXT / PLAYPAUSE / PLAY / PAUSE / STOP on the most relevant session. Raises on failure."""
    if not AVAILABLE:
        raise RuntimeError("winsdk not installed")
    c = (cmd or "").strip().upper()
    w = _get_worker()

    async def _c():
        mgr = await w.manager()
        s = await _pick_session(mgr)
        if s is None:
            raise RuntimeError("no media session")
        if c == "NEXT":
            ok = await s.try_skip_next_async()
        elif c == "PREV":
            ok = await s.try_skip_previous_async()
        elif c in ("PLAYPAUSE", "TOGGLE"):
            ok = await s.try_toggle_play_pause_async()
        elif c == "PLAY":
            ok = await s.try_play_async()
        elif c == "PAUSE":
            ok = await s.try_pause_async()
        elif c == "STOP":
            ok = await s.try_stop_async()
        else:
            raise ValueError("bad cmd")
        if not ok:
            raise RuntimeError(f"app refused {c}")

    try:
        w.run(_c)
    except Exception:
        w.reset()
        raise
