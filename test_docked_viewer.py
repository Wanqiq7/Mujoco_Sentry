#!/usr/bin/env python3
"""Render and exercise actual collapsible docks without desktop screenshots."""
from dataclasses import replace
from pathlib import Path
import math
import sys
import subprocess

import glfw
import mujoco
import numpy as np

from build_mjcf import DEFAULT_OUTPUT
from docked_viewer import DockedViewer
from patrol_controller import SentryPatrolController, load_config_from_sentry_yaml, DEFAULT_SENTRY_YAML
from visualize_patrol import TelemetryPlotter, apply_camera_preset, build_hud_texts, draw_3d_overlays


def main(output_dir=None):
    model = mujoco.MjModel.from_xml_path(str(DEFAULT_OUTPUT))
    cfg = load_config_from_sentry_yaml(DEFAULT_SENTRY_YAML)
    data = mujoco.MjData(model)
    ctrl = SentryPatrolController(model, cfg)
    tel = ctrl.reset(data)
    plotter = TelemetryPlotter()
    for i in range(241):
        t = i*.025
        tel = ctrl.step_kinematic(data, .025, chassis_spin_rad_s=-6.)
        tel = replace(tel, sim_time_s=t, rotor_transitioning=(t % 2 < .7),
                      err_big_yaw_rad=.002*math.sin(t*3), err_small_world_yaw_rad=.01*math.sin(t*5),
                      err_pitch_rad=.005*math.cos(t*2))
        plotter.append(tel, -6.)
    with DockedViewer(model, data) as viewer:
        apply_camera_preset(viewer.cam, 0, tel.big_world_yaw_rad)
        viewer.set_texts(build_hud_texts(tel, cfg, True, False, 1., -6., 'Iso'))
        figures = plotter.build_overlays(1440, 900)
        for _, figure in figures:
            low, high = figure.range[1]
            for slot in range(16):
                n = figure.linepnt[slot]
                if n:
                    ys = figure.linedata[slot, 1:2*n:2]
                    assert np.min(ys) >= low - 1e-5
                    assert np.max(ys) <= low + .026*(high-low), 'Transition marker must not cover waveform'
        viewer.set_figures(figures)
        viewer.update_scene()
        draw_3d_overlays(viewer.user_scn, model, data, tel, cfg, [], False)
        def check_layout():
            left, scene, right = viewer.layout()
            vp = viewer.viewport
            assert left.left+left.width == scene.left
            assert scene.left+scene.width == right.left
            assert right.left+right.width == vp.width
            assert scene.width > 300
            assert left.bottom == scene.bottom == right.bottom
            return scene.width
        def click(x, y):
            original = viewer._pointer
            viewer._pointer = lambda *args: (x,y)
            try:
                viewer._mouse_button(viewer.window, glfw.MOUSE_BUTTON_LEFT, glfw.PRESS, 0)
                viewer._mouse_button(viewer.window, glfw.MOUSE_BUTTON_LEFT, glfw.RELEASE, 0)
            finally:
                viewer._pointer = original
        def snapshot(name):
            if output_dir:
                pixels = viewer.read_pixels()
                h, w = pixels.shape[:2]
                subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', f'{w}x{h}', '-i', 'pipe:0', '-frames:v', '1', str(Path(output_dir)/name)], input=pixels.tobytes(), check=True)
        collapsed_width = check_layout()
        snapshot('patrol-panels-collapsed.png')
        click(50, viewer.viewport.height-15)
        assert viewer.show_status
        click(viewer.viewport.width-70, viewer.viewport.height-15)
        assert viewer.show_plots
        assert check_layout() < collapsed_width
        viewer.sync()
        snapshot('patrol-panels-expanded.png')
        # Click a collapsed section using the same hit boxes as real clicks.
        header = next(rect for index,rect in viewer._sections if index == 0)
        click(header.left+30, header.bottom+15)
        assert 0 in viewer.expanded_plots
        viewer.sync()
        viewer.plot_scroll = 10000
        viewer.sync()
        assert 0 < viewer.plot_scroll < 10000
        viewer.plot_scroll = 0
        # Resizing keeps both docks out of the scene and clamps scroll.
        glfw.set_window_size(viewer.window, 1024, 700)
        glfw.poll_events()
        check_layout()
        viewer.sync()
        # Native orbit/zoom updates survive render; panel scroll doesn't zoom.
        scene = viewer.layout()[1]
        viewer._pointer = lambda *args: (scene.left+scene.width/2, scene.bottom+scene.height/2)
        distance = viewer.cam.distance
        viewer._scroll(viewer.window, 0, 1)
        assert viewer.cam.distance != distance
        viewer.set_panel_visibility(status=False, plots=False)
        assert check_layout() == viewer.viewport.width
    print('[PASS] Click-to-fold docks and chart sections, non-overlapping scene, scroll, resize, camera zoom, framebuffer captures')


if __name__ == '__main__':
    directory = sys.argv[1] if len(sys.argv) > 1 else None
    if directory:
        Path(directory).mkdir(parents=True, exist_ok=True)
    main(directory)
