"""Single-threaded GLFW/MuJoCo viewer with collapsible, non-overlapping docks."""
from __future__ import annotations

from contextlib import nullcontext

import glfw
import mujoco
import numpy as np
from OpenGL import GL


class DockedViewer:
    BAR_HEIGHT = 34
    FOOTER_HEIGHT = 26
    SECTION_HEIGHT = 30
    PLOT_NAMES = (
        'World yaw rates', 'Gimbal angles', 'Chassis spin',
        'Move velocity', 'Tilt / wheel slip', 'Gimbal tracking error',
    )

    def __init__(self, model, data, key_callback=None, **_):
        if not glfw.init():
            raise RuntimeError('Could not initialize GLFW for the MuJoCo viewer')
        self.window = glfw.create_window(1440, 900, 'MuJoCo : sentry_real_patrol', None, None)
        if not self.window:
            glfw.terminate()
            raise RuntimeError('Could not create the MuJoCo viewer window')
        glfw.set_window_size_limits(self.window, 960, 640, glfw.DONT_CARE, glfw.DONT_CARE)
        glfw.make_context_current(self.window)
        glfw.swap_interval(1)
        self.model, self.data = model, data
        self.cam = mujoco.MjvCamera()
        mujoco.mjv_defaultCamera(self.cam)
        self.opt = mujoco.MjvOption()
        self.pert = mujoco.MjvPerturb()
        self.user_scn = mujoco.MjvScene(model, 4000)
        self.context = mujoco.MjrContext(model, mujoco.mjtFontScale.mjFONTSCALE_100)
        self.key_callback = key_callback
        self.show_status = False
        self.show_plots = False
        self.expanded_plots = {3, 5}
        self.status_scroll = 0.0
        self.plot_scroll = 0.0
        self._figures = []
        self._texts = []
        self._sections = []
        self._drag_button = None
        self._last_cursor = (0.0, 0.0)
        self._closed = False
        glfw.set_key_callback(self.window, self._key)
        glfw.set_mouse_button_callback(self.window, self._mouse_button)
        glfw.set_cursor_pos_callback(self.window, self._cursor)
        glfw.set_scroll_callback(self.window, self._scroll)

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()

    def lock(self):
        # Simulation, input, scene building and rendering share the same thread.
        return nullcontext()

    def close(self):
        if not self._closed:
            glfw.make_context_current(self.window)
            self.context.free()
            self.user_scn = None
            glfw.destroy_window(self.window)
            glfw.terminate()
            self._closed = True

    def is_running(self):
        if self._closed:
            return False
        glfw.poll_events()
        return not glfw.window_should_close(self.window)

    @property
    def viewport(self):
        width, height = glfw.get_framebuffer_size(self.window)
        return mujoco.MjrRect(0, 0, width, height)

    def layout(self):
        vp = self.viewport
        left = min(290, int(vp.width * .23)) if self.show_status else 0
        right = min(540, int(vp.width * .39)) if self.show_plots else 0
        height = max(1, vp.height - self.BAR_HEIGHT - self.FOOTER_HEIGHT)
        return (
            mujoco.MjrRect(0, self.FOOTER_HEIGHT, left, height),
            mujoco.MjrRect(left, self.FOOTER_HEIGHT, max(1, vp.width-left-right), height),
            mujoco.MjrRect(vp.width-right, self.FOOTER_HEIGHT, right, height),
        )

    def set_panel_visibility(self, *, status, plots):
        self.show_status, self.show_plots = status, plots

    def set_texts(self, texts):
        self._texts = texts

    def set_figures(self, figures):
        self._figures = list(figures)

    def clear_figures(self):
        self._figures = []

    def update_scene(self):
        mujoco.mjv_updateScene(self.model, self.data, self.opt, self.pert, self.cam,
                               mujoco.mjtCatBit.mjCAT_ALL, self.user_scn)

    def _key(self, window, key, scancode, action, mods):
        if action != glfw.PRESS:
            return
        if key == glfw.KEY_ESCAPE:
            glfw.set_window_should_close(window, True)
        elif self.key_callback:
            self.key_callback(key)

    def _pointer(self, x=None, y=None):
        if x is None:
            x, y = glfw.get_cursor_pos(self.window)
        ww, wh = glfw.get_window_size(self.window)
        vp = self.viewport
        return x * vp.width/max(1, ww), vp.height-y*vp.height/max(1, wh)

    @staticmethod
    def _inside(rect, x, y):
        return (rect.width > 0 and rect.left <= x < rect.left+rect.width
                and rect.bottom <= y < rect.bottom+rect.height)

    def _toggle(self, key):
        if self.key_callback:
            self.key_callback(ord(key))
        else:
            if key == 'H':
                self.show_status = not self.show_status
            elif key == 'G':
                self.show_plots = not self.show_plots

    def _mouse_button(self, window, button, action, mods):
        x, y = self._pointer()
        vp = self.viewport
        if action == glfw.RELEASE:
            self._drag_button = None
            return
        if button == glfw.MOUSE_BUTTON_LEFT:
            if y >= vp.height-self.BAR_HEIGHT:
                if x < 190:
                    self._toggle('H')
                elif x >= vp.width-210:
                    self._toggle('G')
                return
            for index, rect in self._sections:
                if self._inside(rect, x, y):
                    if index in self.expanded_plots:
                        self.expanded_plots.remove(index)
                    else:
                        self.expanded_plots.add(index)
                    return
        if self._inside(self.layout()[1], x, y):
            self._drag_button = button
            self._last_cursor = glfw.get_cursor_pos(window)

    def _cursor(self, window, x, y):
        if self._drag_button is None:
            return
        prev_x, prev_y = self._last_cursor
        self._last_cursor = x, y
        width, height = glfw.get_window_size(window)
        shift = (glfw.get_key(window, glfw.KEY_LEFT_SHIFT) == glfw.PRESS
                 or glfw.get_key(window, glfw.KEY_RIGHT_SHIFT) == glfw.PRESS)
        if self._drag_button == glfw.MOUSE_BUTTON_LEFT:
            action = mujoco.mjtMouse.mjMOUSE_ROTATE_H if shift else mujoco.mjtMouse.mjMOUSE_ROTATE_V
        elif self._drag_button == glfw.MOUSE_BUTTON_RIGHT:
            action = mujoco.mjtMouse.mjMOUSE_MOVE_H if shift else mujoco.mjtMouse.mjMOUSE_MOVE_V
        else:
            action = mujoco.mjtMouse.mjMOUSE_ZOOM
        mujoco.mjv_moveCamera(self.model, action, (x-prev_x)/max(1, height),
                              (y-prev_y)/max(1, height), self.cam)

    def _scroll(self, window, xoffset, yoffset):
        x, y = self._pointer()
        status, scene, plots = self.layout()
        if self._inside(status, x, y):
            self.status_scroll -= yoffset * 3
        elif self._inside(plots, x, y):
            self.plot_scroll -= yoffset*48
        elif self._inside(scene, x, y):
            mujoco.mjv_moveCamera(self.model, mujoco.mjtMouse.mjMOUSE_ZOOM,
                                  0, -.05*yoffset, self.cam)

    def _text(self, rect, text, right=''):
        mujoco.mjr_overlay(mujoco.mjtFont.mjFONT_NORMAL,
                            mujoco.mjtGridPos.mjGRID_TOPLEFT, rect, text, right, self.context)

    def _render(self):
        vp = self.viewport
        if vp.width <= 0 or vp.height <= 0:
            return
        left, scene, right = self.layout()
        GL.glDisable(GL.GL_SCISSOR_TEST)
        mujoco.mjr_rectangle(vp, .055, .065, .08, 1)
        mujoco.mjr_render(scene, self.user_scn, self.context)
        if left.width:
            GL.glEnable(GL.GL_SCISSOR_TEST)
            GL.glScissor(left.left, left.bottom, left.width, left.height)
            mujoco.mjr_rectangle(left, .07, .085, .105, 1)
            if self._texts:
                _, _, labels, values = self._texts[0]
                rows = [f'{label}\n  {value}' for label, value in zip(labels.splitlines(), values.splitlines())]
                lines = '\n'.join(rows).splitlines()
                capacity = max(2, (left.height-35)//24)
                self.status_scroll = min(max(0, self.status_scroll), max(0, len(lines)-capacity))
                start = int(self.status_scroll)
                for index, line in enumerate(lines[start:start+capacity]):
                    rect = mujoco.MjrRect(left.left+8, left.bottom+left.height-10-(index+1)*24,
                                         left.width-16, 24)
                    self._text(rect, line)
                if len(lines) > capacity:
                    self._text(mujoco.MjrRect(left.left+8, left.bottom, left.width-16, 22), 'Scroll for more')
            GL.glDisable(GL.GL_SCISSOR_TEST)
        self._sections = []
        if right.width:
            mujoco.mjr_rectangle(right, .07, .085, .105, 1)
            GL.glEnable(GL.GL_SCISSOR_TEST)
            GL.glScissor(right.left, right.bottom, right.width, right.height)
            graph_h = min(270, max(185, (right.height-6*self.SECTION_HEIGHT-16)//2))
            content_h = 16 + 6*self.SECTION_HEIGHT + len(self.expanded_plots)*graph_h
            self.plot_scroll = min(max(0, self.plot_scroll), max(0, content_h-right.height))
            top = right.bottom+right.height-8+int(self.plot_scroll)
            for i, title in enumerate(self.PLOT_NAMES):
                header = mujoco.MjrRect(right.left+8, top-self.SECTION_HEIGHT, right.width-16, self.SECTION_HEIGHT)
                if header.bottom < right.bottom+right.height and header.bottom+header.height > right.bottom:
                    self._sections.append((i, mujoco.MjrRect(header.left, max(header.bottom, right.bottom), header.width,
                        min(header.bottom+header.height, right.bottom+right.height)-max(header.bottom, right.bottom))))
                    mujoco.mjr_rectangle(header, .105, .13, .16, 1)
                    self._text(header, ('[-] ' if i in self.expanded_plots else '[+] ')+title)
                top -= self.SECTION_HEIGHT
                if i in self.expanded_plots:
                    plot = mujoco.MjrRect(right.left+8, top-graph_h, right.width-16, graph_h-4)
                    if i < len(self._figures) and plot.bottom < right.bottom+right.height and plot.bottom+plot.height > right.bottom:
                        mujoco.mjr_figure(plot, self._figures[i][1], self.context)
                    top -= graph_h
            GL.glDisable(GL.GL_SCISSOR_TEST)
            if content_h > right.height:
                self._text(mujoco.MjrRect(right.left+right.width-110, right.bottom, 105, 22), 'Scroll for more')
        # The toolbar and footer have their own reserved space, not scene overlays.
        topbar = mujoco.MjrRect(0, vp.height-self.BAR_HEIGHT, vp.width, self.BAR_HEIGHT)
        mujoco.mjr_rectangle(topbar, .085, .105, .13, 1)
        self._text(mujoco.MjrRect(8, topbar.bottom, 185, topbar.height),
                   ('[-] ' if self.show_status else '[+] ')+'Status  [H]')
        self._text(mujoco.MjrRect(vp.width-210, topbar.bottom, 205, topbar.height),
                   ('[-] ' if self.show_plots else '[+] ')+'Waveforms  [G]')
        self._text(mujoco.MjrRect(0, 0, vp.width, self.FOOTER_HEIGHT),
                   'WASD: hold to move   Q: sprint   B: slope comp   P: pause   R: reset   V: camera   Esc: close')

    def sync(self):
        glfw.make_context_current(self.window)
        self._render()
        glfw.swap_buffers(self.window)

    def read_pixels(self):
        """Capture only this viewer's framebuffer, independent of desktop occlusion."""
        glfw.make_context_current(self.window)
        self._render()
        vp = self.viewport
        pixels = np.empty((vp.height, vp.width, 3), dtype=np.uint8)
        mujoco.mjr_readPixels(pixels, None, vp, self.context)
        return np.flipud(pixels).copy()


def launch_viewer(model, data, key_callback=None, **kwargs):
    return DockedViewer(model, data, key_callback, **kwargs)
