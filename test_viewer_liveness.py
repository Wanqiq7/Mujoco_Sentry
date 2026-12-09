#!/usr/bin/env python3
"""Real-viewer deadlock regression. Requires a working DISPLAY/OpenGL context.

Run with mujoco-python test_viewer_liveness.py. The child exercises the actual
interactive loop at a high update rate while repeatedly folding both
telemetry docks. A blocked viewer is killed by the parent's timeout.
"""
from pathlib import Path
import os
import subprocess
import sys
import tempfile
import time
import threading


def run_child(csv_path: str) -> None:
    import visualize_patrol as visualizer

    original_launch = visualizer.launch_viewer
    original_sleep = time.sleep

    class TimedViewer:
        def __init__(self, handle, threads, callback):
            self.handle = handle
            self.threads = threads
            self.callback = callback
            self.next_toggle = time.monotonic() + .5
            self.deadline = time.monotonic() + float(os.environ.get('PATROL_VIEWER_TEST_SECONDS', '5'))

        def __getattr__(self, name):
            return getattr(self.handle, name)

        def __enter__(self):
            return self

        def __exit__(self, *args):
            self.handle.close()
            for thread in self.threads:
                thread.join(timeout=5)
                assert not thread.is_alive(), "Viewer failed to finish closing"

        def is_running(self):
            now = time.monotonic()
            if now >= self.next_toggle:
                self.callback(ord('H'))
                self.callback(ord('G'))
                self.next_toggle = now + .5
            return now < self.deadline and self.handle.is_running()

    def launch(*args, **kwargs):
        before = set(threading.enumerate())
        handle = original_launch(*args, **kwargs)
        return TimedViewer(handle, set(threading.enumerate()) - before, kwargs['key_callback'])

    visualizer.launch_viewer = launch
    # Submit updates faster than rendering, forcing the pending-request path.
    if os.environ.get('PATROL_VIEWER_REALTIME') != '1':
        visualizer.time.sleep = lambda seconds: original_sleep(min(seconds, 0.001))
    sys.argv = ['visualize_patrol.py', '--variable-rotor', '--csv', csv_path]
    visualizer.main()
    import csv
    with open(csv_path, newline='') as handle:
        rows = list(csv.DictReader(handle))
    assert len(rows) > 100, f'Insufficient simulation progress: {len(rows)} samples'
    assert float(rows[-1]['t_s']) > 1.0, rows[-1]['t_s']
    print(f'[PASS] Viewer stayed live; CSV contains {len(rows)} samples', flush=True)


if __name__ == '__main__':
    if len(sys.argv) == 3 and sys.argv[1] == '--child':
        run_child(sys.argv[2])
    else:
        with tempfile.TemporaryDirectory(prefix='patrol-viewer-test-') as tmp:
            try:
                subprocess.run(
                    [sys.executable, '-u', str(Path(__file__).resolve()), '--child', str(Path(tmp) / 'move.csv')],
                    check=True, timeout=max(20, float(os.environ.get('PATROL_VIEWER_TEST_SECONDS', '5')) + 15),
                )
            except subprocess.TimeoutExpired:
                raise SystemExit('[FAIL] Interactive viewer stopped progressing or failed to close before the timeout')
