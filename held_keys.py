"""Held movement input for the Linux/X11 MuJoCo viewer.

Use a private X11 connection to query held keys and window focus consistently.
This backend also works with MuJoCo passive viewers whose callbacks only
report key presses.
"""
from __future__ import annotations

import ctypes as C
import ctypes.util
import math
import os


class HeldMovementKeys:
    def __init__(self):
        name = ctypes.util.find_library('X11')
        if not name:
            raise RuntimeError('Held WASD input requires libX11 and an X11 display.')
        self.x = C.CDLL(name)
        display, window = C.c_void_p, C.c_ulong
        signatures = {
            'XOpenDisplay': ([C.c_char_p], display),
            'XCloseDisplay': ([display], C.c_int),
            'XQueryKeymap': ([display, C.POINTER(C.c_ubyte)], C.c_int),
            'XKeysymToKeycode': ([display, C.c_ulong], C.c_ubyte),
            'XGetInputFocus': ([display, C.POINTER(window), C.POINTER(C.c_int)], C.c_int),
            'XQueryTree': ([display, window, C.POINTER(window), C.POINTER(window), C.POINTER(C.POINTER(window)), C.POINTER(C.c_uint)], C.c_int),
            'XInternAtom': ([display, C.c_char_p, C.c_int], C.c_ulong),
            'XGetWindowProperty': ([display, window, C.c_ulong, C.c_long, C.c_long, C.c_int, C.c_ulong, C.POINTER(C.c_ulong), C.POINTER(C.c_int), C.POINTER(C.c_ulong), C.POINTER(C.c_ulong), C.POINTER(C.POINTER(C.c_ubyte))], C.c_int),
            'XFetchName': ([display, window, C.POINTER(C.c_void_p)], C.c_int),
            'XFree': ([C.c_void_p], C.c_int),
        }
        for function, (args, result) in signatures.items():
            method = getattr(self.x, function)
            method.argtypes, method.restype = args, result
        self.display = self.x.XOpenDisplay(None)
        if not self.display:
            raise RuntimeError('Cannot open X11 display for held WASD input. Run in an X11/XWayland desktop (DISPLAY must be set).')
        self.pid_atom = self.x.XInternAtom(self.display, b'_NET_WM_PID', 0)
        self.keycodes = {key: self.x.XKeysymToKeycode(self.display, ord(key)) for key in 'wasd'}
        self.blocked: set[str] = set()
        self.focused = False

    def close(self):
        if self.display:
            self.x.XCloseDisplay(self.display)
            self.display = None

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.close()

    def _viewer_window(self, window: int) -> bool:
        actual_type, actual_format = C.c_ulong(), C.c_int()
        count, remaining = C.c_ulong(), C.c_ulong()
        data = C.POINTER(C.c_ubyte)()
        result = self.x.XGetWindowProperty(self.display, window, self.pid_atom, 0, 1, 0, 6,
            C.byref(actual_type), C.byref(actual_format), C.byref(count), C.byref(remaining), C.byref(data))
        own_pid = False
        if data:
            if result == 0 and actual_format.value == 32 and count.value == 1:
                own_pid = C.cast(data, C.POINTER(C.c_ulong))[0] == os.getpid()
            self.x.XFree(data)
        if not own_pid:
            return False
        name = C.c_void_p()
        self.x.XFetchName(self.display, window, C.byref(name))
        if not name:
            return False
        try:
            return C.string_at(name).startswith(b'MuJoCo')
        finally:
            self.x.XFree(name)

    def _has_focus(self) -> bool:
        focus, revert = C.c_ulong(), C.c_int()
        self.x.XGetInputFocus(self.display, C.byref(focus), C.byref(revert))
        window = focus.value
        # Follow child widgets to their top-level viewer, but never accept the
        # root window, another process, or a different window of this process.
        for _ in range(16):
            if window <= 1:
                return False
            if self._viewer_window(window):
                return True
            root, parent = C.c_ulong(), C.c_ulong()
            children, count = C.POINTER(C.c_ulong)(), C.c_uint()
            ok = self.x.XQueryTree(self.display, window, C.byref(root), C.byref(parent), C.byref(children), C.byref(count))
            if children:
                self.x.XFree(children)
            if not ok or window == root.value or parent.value == window:
                return False
            window = parent.value
        return False

    def poll(self, speed_mps: float, *, inhibit: bool = False) -> tuple[float, float]:
        bits = (C.c_ubyte * 32)()
        self.x.XQueryKeymap(self.display, bits)
        held = {key for key, code in self.keycodes.items() if bits[code // 8] & (1 << (code % 8))}
        self.focused = self._has_focus()
        # Keys held through pause/reset/focus loss must be released before they
        # can move the robot again. No stale command survives those boundaries.
        self.blocked.intersection_update(held)
        if inhibit or not self.focused:
            self.blocked.update(held)
            return 0.0, 0.0
        held -= self.blocked
        vx = float('w' in held) - float('s' in held)
        vy = float('a' in held) - float('d' in held)
        norm = math.hypot(vx, vy)
        return (vx * speed_mps / norm, vy * speed_mps / norm) if norm else (0.0, 0.0)
