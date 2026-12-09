#!/usr/bin/env python3
"""Drive real WASD events through the actual MuJoCo interactive loop.

Requires DISPLAY; briefly focuses the test viewer. Runs in a timed subprocess.
"""
import ctypes as C
from pathlib import Path
import subprocess
import sys
import threading
import time


def child():
    import visualize_patrol as v
    from held_keys import HeldMovementKeys

    keys = HeldMovementKeys()
    x, d = keys.x, keys.display
    win = C.c_ulong
    x.XDefaultRootWindow.argtypes, x.XDefaultRootWindow.restype = [C.c_void_p], win
    root = x.XDefaultRootWindow(d)
    x.XSetInputFocus.argtypes = [C.c_void_p, win, C.c_int, win]
    x.XSync.argtypes = [C.c_void_p, C.c_int]
    xtest = C.CDLL('libXtst.so.6')
    xtest.XTestFakeKeyEvent.argtypes = [C.c_void_p, C.c_uint, C.c_int, win]
    previous, revert = win(), C.c_int()
    x.XGetInputFocus(d, C.byref(previous), C.byref(revert))

    def find_viewer(window):
        if keys._viewer_window(window):
            return window
        rt, parent = win(), win()
        children, count = C.POINTER(win)(), C.c_uint()
        x.XQueryTree(d, window, C.byref(rt), C.byref(parent), C.byref(children), C.byref(count))
        ids = [children[i] for i in range(count.value)]
        if children:
            x.XFree(children)
        for w in ids:
            result = find_viewer(w)
            if result:
                return result
        return 0

    def event(key, down):
        xtest.XTestFakeKeyEvent(d, keys.keycodes[key], down, 0)
        x.XSync(d, 0)

    original_launch = v.launch_viewer
    start = [0.0]
    samples = []
    commands = []
    callback = [None]
    actions = []
    plot_calls = [0, 0]

    class Viewer:
        def __init__(self, handle, threads):
            self.handle = handle
            self.threads = threads
        def __getattr__(self, name):
            return getattr(self.handle, name)
        def set_figures(self, figures):
            assert len(figures) == 6
            vp = self.handle.viewport
            assert all(rect.left >= 0 and rect.bottom >= 0 and rect.left + rect.width <= vp.width and rect.bottom + rect.height <= vp.height for rect, fig in figures)
            plot_calls[0] += 1
            self.handle.set_figures(figures)
        def clear_figures(self):
            plot_calls[1] += 1
            self.handle.clear_figures()
        def __enter__(self):
            self.window = find_viewer(root)
            assert self.window
            x.XSetInputFocus(d, self.window, 1, 0)
            x.XSync(d, 0)
            start[0] = time.monotonic()
            actions.extend([
                (.2, lambda: event('w', 1)),
                (.8, lambda: event('w', 0)),
                (1.2, lambda: (event('w', 1), event('a', 1))),
                (1.8, lambda: x.XSetInputFocus(d, root, 1, 0)),
                (2.2, lambda: x.XSetInputFocus(d, self.window, 1, 0)),
                (2.5, lambda: (event('w', 0), event('a', 0))),
                (2.8, lambda: event('w', 1)),
                (3.2, lambda: callback[0](ord('P'))),
                (3.5, lambda: callback[0](ord('P'))),
                (3.8, lambda: event('w', 0)),
                (4.0, lambda: event('w', 1)),
                (4.4, lambda: callback[0](ord('R'))),
                (4.8, lambda: event('w', 0)),
                (5.0, lambda: event('w', 1)),
                (5.4, lambda: event('w', 0)),
                (5.5, lambda: callback[0](ord('G'))),
                (5.7, lambda: callback[0](ord('G'))),
            ])
            return self
        def is_running(self):
            running = self.handle.is_running()
            elapsed = time.monotonic() - start[0]
            # Keep synthetic input targeted at this test window. Deliberate
            # loss-of-focus cases use the root window below; window-manager
            # activation animations must not steer keys into another app.
            focus_window = root if 1.8 <= elapsed < 2.2 else self.window
            x.XSetInputFocus(d, focus_window, 1, 0)
            x.XSync(d, 0)
            while actions and elapsed >= actions[0][0]:
                _, action = actions.pop(0)
                action()
                x.XSync(d, 0)
            return elapsed < 5.9 and running
        def __exit__(self, *args):
            for key in 'wasd':
                event(key, 0)
            x.XSetInputFocus(d, previous.value, revert.value, 0)
            x.XSync(d, 0)
            self.handle.close()
            for thread in self.threads:
                thread.join(timeout=5)
                assert not thread.is_alive(), "Viewer failed to finish closing"

    def launch(*args, **kwargs):
        callback[0] = kwargs['key_callback']
        before = set(threading.enumerate())
        handle = original_launch(*args, **kwargs)
        return Viewer(handle, set(threading.enumerate()) - before)

    original_poll = v.HeldMovementKeys.poll
    def poll(self, speed, **kwargs):
        target = original_poll(self, speed, **kwargs)
        commands.append((time.monotonic()-start[0], *target, self.focused, sorted(self.blocked)))
        return target
    original_append = v.MovementRecorder.append
    def append(self, tel):
        samples.append((time.monotonic()-start[0], tel.cmd_vx_world_mps, tel.cmd_vy_world_mps))
        original_append(self, tel)
    v.launch_viewer = launch
    v.HeldMovementKeys.poll = poll
    v.MovementRecorder.append = append
    sys.argv = ['visualize_patrol.py', '--variable-rotor']
    try:
        v.main()
    finally:
        keys.close()

    def target_between(a, b, expected):
        records = [row for row in commands if a < row[0] < b]
        assert records, (a, b)
        assert all(abs(row[1]-expected[0]) < 1e-8 and abs(row[2]-expected[1]) < 1e-8 for row in records), (a,b,[r for r in records if abs(r[1]-expected[0]) >= 1e-8 or abs(r[2]-expected[1]) >= 1e-8])
    target_between(.35, .75, (1.5, 0))
    target_between(.9, 1.1, (0, 0))
    target_between(1.35, 1.75, (1.5/2**.5, 1.5/2**.5))
    for a,b in [(1.9,2.1), (2.3,2.45), (3.3,3.45), (3.6,3.75), (4.5,4.75), (5.5,5.8)]:
        target_between(a,b,(0,0))
    target_between(2.9,3.1,(1.5,0))
    target_between(5.1,5.3,(1.5,0))
    ramp = [vx for t,vx,vy in samples if .81 < t < .96]
    assert any(0 < vx < 1.5 for vx in ramp), 'Release should decelerate, not instantly reset physics'
    stopped = [vx for t,vx,vy in samples if 1.03 < t < 1.16]
    assert stopped and max(map(abs,stopped)) < 1e-8
    assert plot_calls[0] > 0 and plot_calls[1] > 0, plot_calls
    print('[PASS] Six plots within viewport; G hides and restores plots')
    print('[PASS] Actual viewer: held/released WASD, diagonal, focus loss, pause/resume, reset; release retains deceleration')


if __name__ == '__main__':
    if '--child' in sys.argv:
        child()
    else:
        subprocess.run([sys.executable, '-u', str(Path(__file__).resolve()), '--child'], timeout=25, check=True)
