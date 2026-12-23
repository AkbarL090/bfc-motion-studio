"""Run the Basketball model on an actual MuJoCo camera crop, without ROS."""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from time import perf_counter

import numpy as np
from PyQt5.QtCore import QRect, QTimer, Qt
from PyQt5.QtWidgets import QLabel
from PyQt5.QtGui import QImage, QPixmap
from basket_pixels import annotate

WEIGHTS = Path(__file__).resolve().parent.parent / "weights" / "best.pt"


NANO = WEIGHTS.with_name("basketball_v8n.pt")


class BasketballVision:
    def __init__(self, viewport):
        self.view = viewport
        self.overlay = QLabel(viewport)
        self.overlay.setAttribute(Qt.WA_TransparentForMouseEvents)
        self.overlay.setScaledContents(True)
        self.overlay.hide()
        self.model = None
        self.loaded_path = None
        self.profile = viewport.editor.vision_profile
        for path, label in ((NANO, "v8n"), (WEIGHTS, "v8s")):
            if not path.is_file():
                continue
            for size in (416, 320, 640):
                self.profile.addItem(f"{label} · {size}", (path, size))
        if self.profile.count() == 0:
            viewport.editor.chk_vision.setEnabled(False)
            viewport.editor.chk_vision.setToolTip("Model Basketball tidak ditemukan")
        viewport.editor.color_help.toggled.connect(self.change_profile)
        self.profile.currentIndexChanged.connect(self.change_profile)
        self.worker = ThreadPoolExecutor(max_workers=1)
        self.pending = None
        self.image = None
        self.last_rgb = None
        self.timer = QTimer(viewport)
        self.timer.timeout.connect(self.poll)
        self.status = ""

    def change_profile(self):
        if self.view.editor.chk_vision.isChecked():
            self.set_enabled(True)

    def set_enabled(self, enabled):
        self.profile.setVisible(enabled)
        self.view.editor.color_help.setVisible(enabled)
        self.view.editor.vision_data.setVisible(enabled)
        self.view.editor.vision_data.setText("Memuat data deteksi…")
        self.image = None
        self.last_rgb = None
        self.overlay.clear()
        self.overlay.setStyleSheet("background:rgba(14,22,25,190); color:#aff5df;")
        self.overlay.setAlignment(Qt.AlignCenter)
        self.overlay.setText("Memuat YOLO...")
        self.overlay.setVisible(enabled)
        self.discard = self.pending is not None
        if enabled:
            self.view.editor.chk_pov.setChecked(True)
            self.timer.start(50)
        else:
            self.timer.stop()
        self.view.update()

    def predict(self, rgb, path, size, assisted=False):
        if self.loaded_path != path:
            if not path.is_file():
                raise FileNotFoundError(path)
            import torch
            from ultralytics import YOLO
            torch.set_num_threads(min(2, torch.get_num_threads()))
            model = YOLO(str(path))
            if set(model.names.values()) != {"ball", "rim", "backboard"}:
                raise ValueError(f"Kelas model {path.name} tidak sesuai dengan Basketball")
            self.model = model
            self.loaded_path = path
        start = perf_counter()
        # OpenGL starts at bottom left, Ultralytics expects top-left BGR.
        bgr = np.ascontiguousarray(rgb[::-1, :, ::-1])
        result = self.model(bgr, imgsz=size, conf=.25, verbose=False)[0]
        count, details = annotate(bgr, result, assisted)
        pixels = np.ascontiguousarray(bgr[:, :, ::-1])
        h, w = pixels.shape[:2]
        image = QImage(pixels.data, w, h, 3*w, QImage.Format_RGB888).copy()
        return image, count, details, len(result.boxes), round(1000 * (perf_counter() - start))

    def fail(self, error):
        editor = self.view.editor
        editor.chk_vision.setChecked(False)
        editor.statusBar().showMessage(f"Vision Basket gagal: {error}", 15000)

    def poll(self):
        if self.pending is None or not self.pending.done():
            return
        job, self.pending = self.pending, None
        if self.discard:
            self.discard = False
        else:
            try:
                self.image, count, details, raw_count, elapsed = job.result()
            except Exception as error:
                self.fail(error)
                return
            self.status = f"YOLO {raw_count}   ·   Tampil {count}   ·   {elapsed} ms"
            self.view.editor.vision_data.setText(
                f"{self.status}   ·   POV {self.image.width()}×{self.image.height()} px   ·   Pusat (x, y) dan ukuran (lebar × tinggi)\n{details}")
            self.overlay.setPixmap(QPixmap.fromImage(self.image))
        self.view.update()

    def prepare(self, rect, scale):
        area = QRect(round(rect.left/scale), self.view.height()-round((rect.bottom+rect.height)/scale),
                     round(rect.width/scale), round(rect.height/scale))
        self.overlay.setGeometry(area)
        # The opaque Qt image covers the POV until a new prediction is ready.
        return self.pending is None

    def capture(self, rect):
        try:
            from OpenGL import GL
            raw = GL.glReadPixels(rect.left, rect.bottom, rect.width, rect.height,
                                  GL.GL_RGB, GL.GL_UNSIGNED_BYTE)
            rgb = np.frombuffer(raw, np.uint8).reshape(rect.height, rect.width, 3)
            if not np.array_equal(rgb, self.last_rgb):
                self.last_rgb = rgb
                self.pending = self.worker.submit(
                        self.predict, rgb, *self.profile.currentData(), self.view.editor.color_help.isChecked())
        except Exception as error:
            self.fail(error)
            return
