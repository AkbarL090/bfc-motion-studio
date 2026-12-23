"""Interactive MuJoCo viewport sharing the editor's model and pose."""
import time

from basketball_vision import BasketballVision

import numpy as np
import mujoco
from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtWidgets import QOpenGLWidget


class Viewport(QOpenGLWidget):
    def __init__(self, editor):
        super().__init__(editor)
        self.editor = editor
        self.vision = BasketballVision(self)
        self.setMinimumSize(320, 215)
        self.free_tip = "Seret untuk memutar • Klik kanan dan seret untuk menggeser • Gulir untuk zoom"
        self.setToolTip(self.free_tip)
        self.previous = None
        self.camera = mujoco.MjvCamera()
        self.pov = mujoco.MjvCamera()
        self.pov.type = mujoco.mjtCamera.mjCAMERA_FIXED
        self.options = mujoco.MjvOption()
        self.pov_options = mujoco.MjvOption()
        self.pov_options.geomgroup[4] = 0
        self.render_context = None
        self.reset_camera()
        self.show_guides(True)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.advance)
        self.timer.start(16)
        self.last_tick = time.monotonic()

    def pov_mode(self):
        return self.editor.pov_position.currentData() if self.editor.chk_pov.isChecked() else None

    def switch_view(self):
        if not self.editor.chk_pov.isChecked():
            self.editor.chk_vision.setChecked(False)
        self.previous = None
        self.unsetCursor()
        full = self.pov_mode() == "full"
        tip = "Pilih Kanan atas atau Kiri atas untuk melihat kedua kamera." if full else self.free_tip
        self.setToolTip(tip)
        self.editor.statusBar().showMessage(tip)
        self.editor.guides.setEnabled(not full)
        self.update()

    def reset_camera(self):
        if self.pov_mode() == "full":
            self.editor.chk_pov.setChecked(False)
        if self.editor.scene_combo.currentText() == "Rock Climbing":
            self.camera.lookat[:] = [.22, 0, .86]
            self.camera.azimuth, self.camera.elevation = 32, -12
            self.camera.distance = 2.85
            self.update()
            return
        self.camera.lookat[:] = [0.04, 0, 0.42]
        if self.editor.profile:
            self.camera.lookat[:] = self.editor.model.stat.center
        elif self.editor.model is not None:
            self.camera.lookat[:2] += self.editor.model.qpos0[:2]
        self.camera.azimuth = 158
        self.camera.elevation = -10
        self.camera.distance = self.editor.model.stat.extent * 1.6 if self.editor.profile else 1.38
        self.update()

    def show_arena(self):
        if self.pov_mode() == "full":
            self.editor.chk_pov.setChecked(False)
        if self.editor.scene_combo.currentText() == "Rock Climbing":
            self.camera.lookat[:] = [.12, 0, .83]
            self.camera.azimuth, self.camera.elevation = 0, -8
            self.camera.distance = 3.2
            self.update()
            return
        center = self.editor.model.geom("court").pos[0]
        self.camera.lookat[:] = [center, 0, .58]
        self.camera.azimuth = 73
        self.camera.elevation = -13
        self.camera.distance = max(5.65, 5.8 * self.height() / self.width())
        self.update()

    def show_field(self):
        if self.pov_mode() == "full":
            self.editor.chk_pov.setChecked(False)
        model = self.editor.model
        court = model.geom("court")
        self.camera.lookat[:] = [*court.pos[:2], 0]
        self.camera.azimuth = -90
        self.camera.elevation = -89.9
        half_width, half_height = court.size[:2]
        # Perspective makes the raised equipment project beyond the edge of the mat.
        aspect = self.height() / self.width()
        slope = np.tan(np.radians(model.vis.global_.fovy / 2))
        equipment_height = 1.8 if self.editor.scene_combo.currentText() == "Rock Climbing" else (1.7 if self.editor.target_spin is not None else 1.2)
        self.camera.distance = max(
            1.12 * half_height / slope,
            equipment_height + (half_width + .18) * aspect / slope,
        )
        self.update()

    def show_guides(self, enabled):
        self.options.geomgroup[4] = int(enabled)
        self.update()

    def release(self):
        if self.render_context is not None:
            self.makeCurrent()
            self.render_context.free()
            self.render_context = None
            self.doneCurrent()

    def initializeGL(self):
        self.context().aboutToBeDestroyed.connect(self.release)

    def paintGL(self):
        model = self.editor.model
        if model is None:
            return
        if self.render_context is None:
            self.scene = mujoco.MjvScene(model, maxgeom=1000)
            self.render_context = mujoco.MjrContext(model, mujoco.mjtFontScale.mjFONTSCALE_100)
            # MuJoCo context setup can leave framebuffer 0 bound instead of Qt's widget.
            self.makeCurrent()
        scale = self.devicePixelRatioF()
        view = mujoco.MjrRect(0, 0, round(self.width()*scale), round(self.height()*scale))
        mode = self.pov_mode()
        if mode != "full":
            self._render_view(view, self.camera, self.options)
            # mjr_render restores framebuffer 0. Rebind the widget before drawing
            # the inset border and camera, or both go to an invisible buffer.
            self.makeCurrent()
        if mode is None:
            return

        self.pov.fixedcamid = model.camera("robot_pov").id
        w, h = model.cam_resolution[self.pov.fixedcamid]
        if mode == "full":
            ratio = min(view.width / w, view.height / h)
            width, height = round(w * ratio), round(h * ratio)
            left, bottom = (view.width - width) // 2, (view.height - height) // 2
            mujoco.mjr_rectangle(view, .035, .04, .045, 1)
        else:
            # MuJoCo uses framebuffer pixels and a bottom-left origin.
            ratio = min(view.width * .31 / w, view.height * .38 / h)
            width, height = round(w * ratio), round(h * ratio)
            margin, edge = round(12 * scale), round(2 * scale)
            left = margin if mode == "left" else view.width - margin - width
            bottom = view.height - margin - height
            frame = mujoco.MjrRect(left - edge, bottom - edge, width + 2*edge, height + 2*edge)
            mujoco.mjr_rectangle(frame, .50, .84, .77, 1)
        rect = mujoco.MjrRect(left, bottom, width, height)
        vision_enabled = self.editor.chk_vision.isChecked()
        if vision_enabled and not self.vision.prepare(rect, scale):
            return
        self._render_view(rect, self.pov, self.pov_options)
        self.makeCurrent()
        if vision_enabled:
            self.vision.capture(rect)

    def _render_view(self, rect, camera, options):
        mujoco.mjv_updateScene(self.editor.model, self.editor.data, options, None, camera,
                               mujoco.mjtCatBit.mjCAT_ALL, self.scene)
        mujoco.mjr_render(rect, self.scene, self.render_context)

    def advance(self):
        now = time.monotonic()
        dt = min(now - self.last_tick, 0.05)
        self.last_tick = now
        editor = self.editor
        if editor.target_spin is not None and self.isVisible():
            editor.data.qpos[editor.target_spin] += dt * 1.875
            mujoco.mj_forward(editor.model, editor.data)
            self.update()

    def mousePressEvent(self, event):
        if self.pov_mode() == "full":
            return
        self.previous = event.pos()
        self.setCursor(Qt.ClosedHandCursor)

    def mouseReleaseEvent(self, event):
        self.previous = None
        self.unsetCursor()

    def mouseMoveEvent(self, event):
        if self.previous is None or not event.buttons():
            return
        delta = event.pos() - self.previous
        self.previous = event.pos()
        action = mujoco.mjtMouse.mjMOUSE_ROTATE_V
        if event.buttons() & (Qt.RightButton | Qt.MiddleButton):
            action = mujoco.mjtMouse.mjMOUSE_MOVE_V
        self.move_camera(action, delta.x()/self.height(), delta.y()/self.height())

    def wheelEvent(self, event):
        self.move_camera(mujoco.mjtMouse.mjMOUSE_ZOOM, 0, event.angleDelta().y() / 1200)

    def move_camera(self, action, dx, dy):
        if self.pov_mode() == "full":
            return
        if self.render_context is not None:
            try:
                mujoco.mjv_moveCamera(self.editor.model, action, dx, dy, self.camera)
            except TypeError:
                # Older bindings also require the rendered scene.
                mujoco.mjv_moveCamera(self.editor.model, action, dx, dy, self.scene, self.camera)
            self.update()
