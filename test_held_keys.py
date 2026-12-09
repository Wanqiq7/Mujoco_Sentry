#!/usr/bin/env python3
"""Exercise real X11 key state, release, chords, focus and inhibition."""
import ctypes as C
import math
import os

from held_keys import HeldMovementKeys


def test_x11_held_movement():
    with HeldMovementKeys() as keys:
        x, d = keys.x, keys.display
        def bind(name, args, result=C.c_int):
            fn = getattr(x, name)
            fn.argtypes, fn.restype = args, result
            return fn
        ptr, win = C.c_void_p, C.c_ulong
        root = bind('XDefaultRootWindow', [ptr], win)(d)
        create = bind('XCreateSimpleWindow', [ptr, win, C.c_int, C.c_int, C.c_uint, C.c_uint, C.c_uint, win, win], win)
        class Attributes(C.Structure):
            _fields_ = [(name, kind) for name, kind in [
                ('background_pixmap', win), ('background_pixel', win),
                ('border_pixmap', win), ('border_pixel', win),
                ('bit_gravity', C.c_int), ('win_gravity', C.c_int), ('backing_store', C.c_int),
                ('backing_planes', win), ('backing_pixel', win), ('save_under', C.c_int),
                ('event_mask', C.c_long), ('do_not_propagate_mask', C.c_long),
                ('override_redirect', C.c_int), ('colormap', win), ('cursor', win)]]
        attributes = Attributes(override_redirect=1)
        change_attributes = bind('XChangeWindowAttributes', [ptr, win, win, C.POINTER(Attributes)])
        map_window = bind('XMapWindow', [ptr, win])
        focus = bind('XSetInputFocus', [ptr, win, C.c_int, C.c_ulong])
        sync = bind('XSync', [ptr, C.c_int])
        destroy = bind('XDestroyWindow', [ptr, win])
        store_name = bind('XStoreName', [ptr, win, C.c_char_p])
        change = bind('XChangeProperty', [ptr, win, win, win, C.c_int, C.c_int, C.c_void_p, C.c_int])
        previous, revert = win(), C.c_int()
        x.XGetInputFocus(d, C.byref(previous), C.byref(revert))
        test_window = create(d, root, 0, 0, 80, 80, 0, 0, 0)
        other_window = create(d, root, 0, 0, 80, 80, 0, 0, 0)
        store_name(d, test_window, b'MuJoCo : held-key regression')
        store_name(d, other_window, b'Other : focus regression')
        pid = C.c_ulong(os.getpid())
        for window in (test_window, other_window):
            change(d, window, keys.pid_atom, 6, 32, 0, C.byref(pid), 1)
            change_attributes(d, window, 1 << 9, C.byref(attributes))
            map_window(d, window)
        sync(d, 0)
        xtest = C.CDLL('libXtst.so.6')
        xtest.XTestFakeKeyEvent.argtypes = [ptr, C.c_uint, C.c_int, C.c_ulong]
        def press(key, down):
            xtest.XTestFakeKeyEvent(d, keys.keycodes[key], down, 0)
            sync(d, 0)
        try:
            # Do not interfere with a key that the operator already holds.
            bits = (C.c_ubyte * 32)()
            x.XQueryKeymap(d, bits)
            assert not any(bits[c // 8] & (1 << (c % 8)) for c in keys.keycodes.values()), 'Release WASD before running the input test'
            focus(d, test_window, 1, 0)
            sync(d, 0)
            assert keys.poll(1.5) == (0.0, 0.0)
            for key, expected in [('w', (1.5, 0)), ('s', (-1.5, 0)), ('a', (0, 1.5)), ('d', (0, -1.5))]:
                press(key, 1)
                assert keys.poll(1.5) == expected, (key, keys.poll(1.5))
                press(key, 0)
                assert keys.poll(1.5) == (0, 0), 'Release must stop immediately'
            press('w', 1); press('a', 1)
            vx, vy = keys.poll(3.0)
            assert math.isclose(vx, 3 / math.sqrt(2)) and math.isclose(vy, vx)
            press('s', 1)
            assert keys.poll(1.5) == (0, 1.5)
            press('s', 0); press('a', 0)
            focus(d, other_window, 1, 0); sync(d, 0)
            assert keys.poll(1.5) == (0, 0)
            focus(d, test_window, 1, 0); sync(d, 0)
            assert keys.poll(1.5) == (0, 0), 'Focus return must not revive held W'
            press('w', 0); keys.poll(1.5); press('w', 1)
            assert keys.poll(1.5) == (1.5, 0)
            assert keys.poll(1.5, inhibit=True) == (0, 0)
            assert keys.poll(1.5) == (0, 0), 'Pause/reset must require fresh keypress'
            press('w', 0); keys.poll(1.5); press('w', 1)
            assert keys.poll(1.5) == (1.5, 0)
        finally:
            for key in 'wasd':
                press(key, 0)
            focus(d, previous.value, revert.value, 0)
            destroy(d, test_window); destroy(d, other_window)
            sync(d, 0)
    print('[PASS] Real X11 press/release, four directions, diagonals, opposite keys, focus loss and pause/reset')


if __name__ == '__main__':
    test_x11_held_movement()
