import unittest
from types import SimpleNamespace

from PIL import Image

from ultron.live_view import DrawSchedule, LiveView, zoom_crop


class DrawScheduleTests(unittest.TestCase):
    def test_zoom_changes_preview_crop_without_mutating_original(self):
        image = Image.new("RGB", (100, 80), "white")
        for x in range(35, 65):
            for y in range(25, 55):
                image.putpixel((x, y), (255, 0, 0))
        zoomed = zoom_crop(image, 2)
        self.assertEqual(image.size, (100, 80))
        self.assertEqual(zoomed.size, (100, 80))
        red = zoomed.getpixel((50, 40))
        self.assertGreater(red[0], red[1] * 3)
        with self.assertRaises(ValueError):
            zoom_crop(image, 0.5)

    def test_zoom_hotkeys_apply_once_per_key_press_and_are_bounded(self):
        view = LiveView.__new__(LiveView)
        down = set()
        glfw = SimpleNamespace(
            KEY_Z=90, KEY_X=88, PRESS=1, get_key=lambda _window, key: 1 if key in down else 0
        )
        view.window = "window"
        view.capture_panel = object()
        view.capture_zoom = 1.0
        view.zoom_down = set()
        view.last_capture = ("rgb", {}, "UNKNOWN")
        rendered = []
        view._render_capture = lambda *args: rendered.append(args)
        down.add(glfw.KEY_Z)
        view._poll_zoom_keys(glfw)
        view._poll_zoom_keys(glfw)
        self.assertEqual(view.capture_zoom, 1.25)
        down.clear()
        view._poll_zoom_keys(glfw)
        down.add(glfw.KEY_X)
        view._poll_zoom_keys(glfw)
        self.assertEqual(view.capture_zoom, 1.0)
        self.assertEqual(len(rendered), 2)

    def test_viewer_draws_are_capped_and_never_catch_up_in_a_burst(self):
        schedule = DrawSchedule(5)
        self.assertTrue(schedule.ready(0))
        self.assertFalse(schedule.ready(0.05))
        self.assertFalse(schedule.ready(0.19))
        self.assertTrue(schedule.ready(0.2))
        self.assertTrue(schedule.ready(10))
        self.assertFalse(schedule.ready(10))

    def test_invalid_or_excessive_viewer_rates_are_rejected(self):
        for fps in [0, -1, float("nan"), float("inf"), 31]:
            with self.assertRaises(ValueError):
                DrawSchedule(fps)

    def make_view(self, render):
        current = ["camera-context"]
        view = LiveView.__new__(LiveView)
        view.glfw = SimpleNamespace(
            poll_events=lambda: None,
            window_should_close=lambda w: False,
            get_key=lambda *a: 0,
            KEY_ESCAPE=256,
            PRESS=1,
            get_current_context=lambda: current[0],
            make_context_current=lambda c: current.__setitem__(0, c),
            get_framebuffer_size=lambda w: (3840, 2160),
            swap_buffers=lambda w: None,
        )
        view.mj = SimpleNamespace(
            mjv_updateScene=lambda *a: None,
            mjr_render=render,
            MjrRect=lambda *a: a,
            mjtCatBit=SimpleNamespace(mjCAT_ALL=1),
            mjtRndFlag=SimpleNamespace(mjRND_SHADOW=0, mjRND_REFLECTION=1),
        )
        view.model = view.data = view.option = view.camera = view.context = None
        view.scene = SimpleNamespace(flags=[True, True])
        view.window = "window"
        view.capture_panel = None
        view.schedule = DrawSchedule(5)
        return view, current

    def test_hidpi_draw_is_bounded_and_camera_context_restored(self):
        rects = []
        view, current = self.make_view(lambda rect, *args: rects.append(rect))
        view.sync()
        self.assertEqual(rects, [(0, 0, 800, 450)])
        self.assertEqual(current[0], "camera-context")

    def test_render_error_still_restores_camera_context(self):
        def fail(*args):
            raise RuntimeError("render failed")

        view, current = self.make_view(fail)
        with self.assertRaises(RuntimeError):
            view.sync()
        self.assertEqual(current[0], "camera-context")
