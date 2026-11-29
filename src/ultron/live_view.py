"""Single-threaded, rate-capped MuJoCo overview for software-rendered desktops."""

import math
import time


def zoom_crop(image, factor):
    """Return a center-cropped preview; never modify the saved original."""
    from PIL import Image

    if not math.isfinite(factor) or factor < 1:
        raise ValueError("Zoom factor must be finite and at least 1")
    if factor == 1:
        return image
    width, height = image.size
    crop_width = max(1, round(width / factor))
    crop_height = max(1, round(height / factor))
    left = (width - crop_width) // 2
    top = (height - crop_height) // 2
    return image.crop((left, top, left + crop_width, top + crop_height)).resize(
        (width, height), Image.Resampling.LANCZOS
    )


class DrawSchedule:
    """Rate limiter deciding when the viewer may draw next (at most `fps` per second)."""

    def __init__(self, fps=5):
        if not math.isfinite(fps) or not 0 < fps <= 30:
            raise ValueError("Viewer FPS must be finite and in (0,30]")
        self.interval = 1 / fps
        self.next_draw = -math.inf

    def ready(self, now):
        if now < self.next_draw:
            return False
        self.next_draw = now + self.interval
        return True


class LiveView:
    """No background rendering loop; all window GL calls restore camera context."""

    def __init__(self, model, data, fps=5):
        import glfw
        import mujoco

        self.glfw = glfw
        self.mj = mujoco
        self.model = model
        self.data = data
        self.capture_panel = None
        self.capture_thumbnails = []
        self.capture_status = ""
        self.capture_preview_path = None
        self.capture_preview_pending = False
        self.capture_updates = 0
        self.capture_zoom = 1.0
        self.zoom_down = set()
        self.last_capture = None
        self.schedule = DrawSchedule(fps)
        # The offscreen GLFW camera context leaves VISIBLE=false behind.
        glfw.default_window_hints()
        glfw.window_hint(glfw.VISIBLE, glfw.TRUE)
        glfw.window_hint(glfw.RESIZABLE, glfw.FALSE)
        self.window = glfw.create_window(
            800, 450, "ULTRON | kinematic B2 patrol | oracle detection | Esc to stop", None, None
        )
        glfw.default_window_hints()
        if not self.window:
            raise RuntimeError(
                "Cannot open MuJoCo window on DISPLAY; use the desktop terminal or headless mode"
            )
        previous = glfw.get_current_context()
        try:
            glfw.make_context_current(self.window)
            glfw.swap_interval(0)
            self.scene = mujoco.MjvScene(model, maxgeom=1000)
            self.context = mujoco.MjrContext(model, mujoco.mjtFontScale.mjFONTSCALE_100)
            self.camera = mujoco.MjvCamera()
            self.camera.type = mujoco.mjtCamera.mjCAMERA_FIXED
            self.camera.fixedcamid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, "overview")
            self.option = mujoco.MjvOption()
        except BaseException:
            glfw.destroy_window(self.window)
            raise
        finally:
            glfw.make_context_current(previous)

    def sync(self):
        glfw = self.glfw
        mujoco = self.mj
        glfw.poll_events()
        if glfw.window_should_close(self.window) or glfw.get_key(self.window, glfw.KEY_ESCAPE) == glfw.PRESS:
            raise RuntimeError("Viewer closed: patrol stopped; partial evidence retained")
        self._poll_zoom_keys(glfw)
        if not self.schedule.ready(time.monotonic()):
            return
        previous = glfw.get_current_context()
        try:
            glfw.make_context_current(self.window)
            width, height = glfw.get_framebuffer_size(self.window)
            if width and height:
                mujoco.mjv_updateScene(
                    self.model,
                    self.data,
                    self.option,
                    None,
                    self.camera,
                    mujoco.mjtCatBit.mjCAT_ALL,
                    self.scene,
                )
                for flag in (mujoco.mjtRndFlag.mjRND_SHADOW, mujoco.mjtRndFlag.mjRND_REFLECTION):
                    self.scene.flags[flag] = False
                # Bound physical framebuffer pixels too, including HiDPI scaling.
                if getattr(self, "capture_panel", None) is None:
                    mujoco.mjr_render(
                        mujoco.MjrRect(0, 0, min(width, 800), min(height, 450)), self.scene, self.context
                    )
                else:
                    import numpy as np

                    mujoco.mjr_render(mujoco.MjrRect(0, 220, 540, 405), self.scene, self.context)
                    mujoco.mjr_drawPixels(
                        np.flipud(self.capture_panel).copy().ravel(),
                        None,
                        mujoco.MjrRect(540, 220, 540, 405),
                        self.context,
                    )
                    mujoco.mjr_drawPixels(
                        np.flipud(self.thumbnail_panel).copy().ravel(),
                        None,
                        mujoco.MjrRect(0, 0, 1080, 220),
                        self.context,
                    )
                    glfw.set_window_title(
                        self.window, "B2 SIM ONLY | " + self.capture_status + " | Esc stops"
                    )
                    if self.capture_preview_path is not None and self.capture_preview_pending:
                        from PIL import Image

                        pixels = np.empty(625 * 1080 * 3, dtype=np.uint8)
                        mujoco.mjr_readPixels(pixels, None, mujoco.MjrRect(0, 0, 1080, 625), self.context)
                        Image.fromarray(np.flipud(pixels.reshape(625, 1080, 3))).save(
                            self.capture_preview_path, compress_level=1
                        )
                        self.capture_preview_pending = False
                glfw.swap_buffers(self.window)
        finally:
            glfw.make_context_current(previous)

    def _poll_zoom_keys(self, glfw):
        if self.capture_panel is None:
            return
        keys = {glfw.KEY_Z: 1.25, glfw.KEY_X: 1 / 1.25}
        pressed = {key for key in keys if glfw.get_key(self.window, key) == glfw.PRESS}
        changed = False
        for key in pressed - self.zoom_down:
            self.capture_zoom = min(3.0, max(1.0, self.capture_zoom * keys[key]))
            changed = True
        self.zoom_down = pressed
        if changed and self.last_capture is not None:
            rgb, frame, label_status = self.last_capture
            self._render_capture(rgb, frame, label_status)

    def _render_capture(self, rgb, frame, label_status):
        import numpy as np
        from PIL import Image, ImageDraw

        image = Image.fromarray(rgb)
        preview = zoom_crop(image, self.capture_zoom)
        panel = Image.new("RGB", (540, 405), "#14212d")
        panel.paste(preview.resize((540, 304)), (0, 30))
        draw = ImageDraw.Draw(panel)
        draw.text((10, 8), "SAVED fixed-camera image | kinematic body pitch", fill="white")
        draw.text((10, 344), f"{frame['image_id']} | {frame['purpose']}", fill="white")
        draw.text(
            (10, 365),
            f"Pitch: {frame['body_rpy_deg'][1]:.1f} deg | label: {label_status} | preview {self.capture_zoom:.2f}x (Z/X)",
            fill="white",
        )
        self.capture_panel = np.asarray(panel)

    def show_capture(self, rgb, frame, label_status):
        """Display only images already saved, on the existing main-thread window."""
        import numpy as np
        from PIL import Image, ImageDraw

        image = Image.fromarray(rgb)
        self.last_capture = (rgb, frame, label_status)
        self._render_capture(rgb, frame, label_status)
        self.capture_thumbnails.append((image.resize((160, 90)), frame["image_id"]))
        self.capture_thumbnails = self.capture_thumbnails[-6:]
        thumbs = Image.new("RGB", (1080, 220), "#14212d")
        text = ImageDraw.Draw(thumbs)
        text.text(
            (10, 12),
            "Saved originals (all retained) | selected bundle and full gallery available after run",
            fill="white",
        )
        for i, (thumbnail, identifier) in enumerate(self.capture_thumbnails):
            thumbs.paste(thumbnail, (10 + i * 178, 48))
            text.text((10 + i * 178, 146), identifier, fill="white")
        self.thumbnail_panel = np.asarray(thumbs)
        self.capture_updates += 1
        self.capture_preview_pending = self.capture_updates == 1 or self.capture_updates % 10 == 0
        self.glfw.set_window_size(self.window, 1080, 625)
        self.sync()

    def close(self):
        previous = self.glfw.get_current_context()
        try:
            self.glfw.make_context_current(self.window)
            self.context.free()
        finally:
            self.glfw.make_context_current(previous)
            self.glfw.destroy_window(self.window)
