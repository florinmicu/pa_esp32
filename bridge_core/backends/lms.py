"""
Lyrion Music Server (ex Logitech Media Server) as a player backend.

Squeezelite-X on this PC is only the player; the server (NAS) knows the track and takes the
commands, so we talk to the server's JSON-RPC endpoint: http://<host>:9000/jsonrpc.js

The player is matched by MAC address (its "playerid"), or by name, or — by default — the first
player whose IP is this PC, so "the Squeezelite running here" keeps working after a rename.

Config via env vars (optional):
  LMS_HOST (default 192.168.7.100), LMS_PORT (9000),
  LMS_PLAYER (MAC or name; empty = auto-detect the local player),
  LMS_USER / LMS_PASSWORD (only if the server requires auth).
"""

from __future__ import annotations

import base64
import json
import socket
from dataclasses import dataclass
from urllib import request

from bridge_core.config import env_int, env_str
from bridge_core.protocol import sanitize_field

LMS_HOST = env_str("LMS_HOST", "192.168.7.100")
LMS_PORT = env_int("LMS_PORT", 9000)
LMS_PLAYER = env_str("LMS_PLAYER", "")
LMS_USER = env_str("LMS_USER", "")
LMS_PASSWORD = env_str("LMS_PASSWORD", "")

TIMEOUT_S = 0.7
_player_id: str | None = None   # cached playerid ("mac"); refreshed when a request fails


@dataclass
class LmsInfo:
    state: str      # play | pause | stop
    title: str
    artist: str
    player: str     # player name, shown as the source badge on the ESP


def _local_ips() -> set[str]:
    ips = set()
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            ips.add(info[4][0])
    except Exception:  # noqa: BLE001
        pass
    return ips


def _rpc(player: str, cmd: list[str]) -> dict:
    payload = json.dumps({"id": 1, "method": "slim.request", "params": [player, cmd]}).encode("utf-8")
    req = request.Request(f"http://{LMS_HOST}:{LMS_PORT}/jsonrpc.js", data=payload, method="POST")
    req.add_header("Content-Type", "application/json")
    if LMS_USER or LMS_PASSWORD:
        token = base64.b64encode(f"{LMS_USER}:{LMS_PASSWORD}".encode("utf-8")).decode("ascii")
        req.add_header("Authorization", f"Basic {token}")
    with request.urlopen(req, timeout=TIMEOUT_S) as resp:
        return json.loads(resp.read().decode("utf-8", errors="ignore")).get("result", {})


def _find_player() -> tuple[str, str] | None:
    """Return (playerid, name) for the configured player, or the one running on this PC."""
    res = _rpc("-", ["serverstatus", "0", "99"])
    players = res.get("players_loop") or []
    if not players:
        return None
    want = (LMS_PLAYER or "").strip().lower()
    if want:
        for p in players:
            if want in (str(p.get("playerid", "")).lower(), str(p.get("name", "")).lower()):
                return str(p.get("playerid")), str(p.get("name", "?"))
    mine = _local_ips()
    for p in players:
        ip = str(p.get("ip", "")).split(":")[0]
        if ip in mine:
            return str(p.get("playerid")), str(p.get("name", "?"))
    return str(players[0].get("playerid")), str(players[0].get("name", "?"))


def get_info() -> LmsInfo | None:
    """Now-playing info of the Squeezelite player, or None when unavailable/stopped."""
    global _player_id
    try:
        if _player_id is None:
            found = _find_player()
            if not found:
                return None
            _player_id, name = found
        else:
            name = None
        st = _rpc(_player_id, ["status", "-", "1", "tags:al"])
        if not st:
            _player_id = None
            return None
        if name is None:
            name = str(st.get("player_name") or "Squeezelite")
        mode = str(st.get("mode", "stop")).lower()
        state = {"play": "play", "pause": "pause"}.get(mode, "stop")
        track = (st.get("playlist_loop") or [{}])[0]
        title = sanitize_field(track.get("title") or st.get("current_title") or "-", "-")
        artist = sanitize_field(track.get("artist") or track.get("albumartist") or "-", "-")
        return LmsInfo(state=state, title=title, artist=artist, player=name)
    except Exception:  # noqa: BLE001 — server down / renamed player: forget the cache, report nothing
        _player_id = None
        return None


def control(cmd: str) -> None:
    """PREV / NEXT / PLAYPAUSE / PLAY / PAUSE / STOP on the Squeezelite player. Raises on failure."""
    global _player_id
    c = (cmd or "").strip().upper()
    cmds = {
        "NEXT": ["playlist", "index", "+1"],
        "PREV": ["playlist", "index", "-1"],
        "PLAYPAUSE": ["pause"],
        "TOGGLE": ["pause"],
        "PLAY": ["play"],
        "PAUSE": ["pause", "1"],
        "STOP": ["stop"],
    }
    if c not in cmds:
        raise ValueError("bad cmd")
    try:
        if _player_id is None:
            found = _find_player()
            if not found:
                raise RuntimeError("no LMS player")
            _player_id = found[0]
        _rpc(_player_id, cmds[c])
    except Exception:
        _player_id = None
        raise
