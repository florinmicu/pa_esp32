"""
Windows output peak meter (no third-party packages, ctypes + COM only).

Reads the same per-channel peak values that drive the Windows volume flyout meter,
from the default render endpoint (IAudioMeterInformation). Works for shared-mode
output (DirectSound / WASAPI shared) — which is how foobar2000 is configured here.

COM is per-thread: create and use a WinPeakMeter on ONE thread only.
"""

from __future__ import annotations

import ctypes
from ctypes import POINTER, byref, c_float, c_uint, c_ulong, c_void_p, c_wchar_p, HRESULT

ole32 = ctypes.OleDLL("ole32")

CLSCTX_ALL = 23
COINIT_MULTITHREADED = 0
E_RENDER, E_CONSOLE = 0, 0
STGM_READ = 0
VT_LPWSTR = 31


class GUID(ctypes.Structure):
    _fields_ = [("Data1", c_ulong), ("Data2", ctypes.c_ushort), ("Data3", ctypes.c_ushort), ("Data4", ctypes.c_ubyte * 8)]

    def __init__(self, s: str):
        super().__init__()
        ole32.CLSIDFromString(c_wchar_p("{" + s + "}"), byref(self))


class PROPERTYKEY(ctypes.Structure):
    _fields_ = [("fmtid", GUID), ("pid", c_ulong)]


class PROPVARIANT(ctypes.Structure):
    _fields_ = [("vt", ctypes.c_ushort), ("r1", ctypes.c_ushort), ("r2", ctypes.c_ushort), ("r3", ctypes.c_ushort),
                ("ptr", c_void_p), ("pad", c_void_p)]


CLSID_MMDeviceEnumerator = GUID("BCDE0395-E52F-467C-8E3D-C4579291692E")
IID_IMMDeviceEnumerator = GUID("A95664D2-9614-4F35-A746-DE8DB63617E6")
IID_IAudioMeterInformation = GUID("C02216F6-8C67-4B5B-9D00-D008E73E0064")
PKEY_Device_FriendlyName = PROPERTYKEY(GUID("A45C254E-DF1C-4EFD-8020-67D146A850E0"), 14)


def _method(obj: c_void_p, index: int, restype, *argtypes):
    """Return a callable for vtable slot `index` of COM object `obj`."""
    vtbl = ctypes.cast(obj, POINTER(POINTER(c_void_p))).contents
    proto = ctypes.WINFUNCTYPE(restype, c_void_p, *argtypes)
    fn = proto(vtbl[index])
    return lambda *args: fn(obj, *args)


def _release(obj: c_void_p) -> None:
    if obj:
        _method(obj, 2, c_ulong)()


class WinPeakMeter:
    """Peak meter of the default Windows playback device. read() -> (left, right) in 0.0..1.0."""

    def __init__(self) -> None:
        try:
            ole32.CoInitializeEx(None, COINIT_MULTITHREADED)
        except OSError:
            pass  # already initialized on this thread (possibly in another mode) — fine
        self._enum = c_void_p()
        self._dev = c_void_p()
        self._meter = c_void_p()
        self.device_name = "?"
        ole32.CoCreateInstance(byref(CLSID_MMDeviceEnumerator), None, CLSCTX_ALL,
                               byref(IID_IMMDeviceEnumerator), byref(self._enum))
        self.reopen()

    def reopen(self) -> None:
        """(Re)bind to the current default playback device (call after a device change)."""
        _release(self._meter)
        _release(self._dev)
        self._meter, self._dev = c_void_p(), c_void_p()
        _method(self._enum, 4, HRESULT, c_uint, c_uint, POINTER(c_void_p))(E_RENDER, E_CONSOLE, byref(self._dev))
        _method(self._dev, 3, HRESULT, POINTER(GUID), c_ulong, c_void_p, POINTER(c_void_p))(
            byref(IID_IAudioMeterInformation), CLSCTX_ALL, None, byref(self._meter))
        self.device_name = self._friendly_name()

    def _friendly_name(self) -> str:
        store = c_void_p()
        try:
            _method(self._dev, 4, HRESULT, c_ulong, POINTER(c_void_p))(STGM_READ, byref(store))
            pv = PROPVARIANT()
            _method(store, 5, HRESULT, POINTER(PROPERTYKEY), POINTER(PROPVARIANT))(byref(PKEY_Device_FriendlyName), byref(pv))
            name = ctypes.wstring_at(pv.ptr) if pv.vt == VT_LPWSTR and pv.ptr else "?"
            ole32.PropVariantClear(byref(pv))
            return name
        except OSError:
            return "?"
        finally:
            _release(store)

    def read(self) -> tuple[float, float]:
        n = c_uint(0)
        _method(self._meter, 4, HRESULT, POINTER(c_uint))(byref(n))
        if n.value == 0:
            return 0.0, 0.0
        vals = (c_float * n.value)()
        _method(self._meter, 5, HRESULT, c_uint, POINTER(c_float))(n.value, vals)
        left = float(vals[0])
        right = float(vals[1]) if n.value > 1 else left
        return left, right

    def close(self) -> None:
        _release(self._meter)
        _release(self._dev)
        _release(self._enum)
        self._meter = self._dev = self._enum = c_void_p()


if __name__ == "__main__":
    import time

    m = WinPeakMeter()
    print("device:", m.device_name)
    for _ in range(40):
        l, r = m.read()
        print(f"L {l:5.3f} {'#' * int(l * 40):40s}  R {r:5.3f} {'#' * int(r * 40)}")
        time.sleep(0.1)
