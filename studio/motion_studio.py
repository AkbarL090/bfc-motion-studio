#!/usr/bin/env python3
"""
BFC Motion Studio - Humanoid Keyframe Motion Editor & MuJoCo Simulator
Khusus untuk humanoid demonstrasi (FIRA HuroCup & RoboCup)
Mendukung ekspor langsung ke format keyframe .lua (walk_server.lua & LongRight.lua)
"""

import json
import sys
import os
import math
import time
import numpy as np


# Konfigurasi Environment SEBELUM mengimpor GUI/Qt
# Mencegah crash tema GTK Yaru di Ubuntu
os.environ["QT_QPA_PLATFORMTHEME"] = ""
os.environ["QT_STYLE_OVERRIDE"] = "Fusion"
if sys.platform.startswith("linux"):
    os.environ.setdefault("QT_QPA_PLATFORM", "xcb")
os.environ["NO_AT_BRIDGE"] = "1"
for var in ["GDK_BACKEND", "GLFW_PLATFORM"]:
    if var in os.environ:
        del os.environ[var]

from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
    QGridLayout, QGroupBox, QLabel, QSlider, QDoubleSpinBox,
    QPushButton, QTableWidget, QTableWidgetItem, QHeaderView, QFileDialog,
    QMessageBox, QComboBox, QCheckBox, QSplitter, QStatusBar, QScrollArea
)
from PyQt5.QtCore import Qt, QTimer, QEvent

import mujoco
from viewer_runner import Viewport

# ==============================================================================
# KONFIGURASI JOINT & SERVO ROBOT BFC ADULT (SESUAI PEMETAAN PERSIS LongRight.lua)
# Baris 1: ID 19, 20 (Kepala)
# Baris 2: ID 1, 3, 5 (Tangan Kanan)
# Baris 3: ID 7, 9, 11, 13, 15, 17 (Kaki Kanan)
# Baris 4: ID 8, 10, 12, 14, 16, 18 (Kaki Kiri)
# Baris 5: ID 2, 4, 6 (Tangan Kiri)
# ==============================================================================
STUDIO_DIR = os.path.dirname(os.path.abspath(__file__))
CLIMBING_SCENE = os.path.join(STUDIO_DIR, "scene_climbing.xml")
DEFAULT_SCENE = os.path.join(STUDIO_DIR, "scene_basketball.xml")
ARCHERY_SCENE = os.path.join(STUDIO_DIR, "scene_archery.xml")
ROBOT_ONLY_SCENE = os.path.join(STUDIO_DIR, "humanoid.xml")

# Daftar Joint yang dikontrol oleh servo (ID 1 sampai 20)
# Batas derajat sudut (min/max) disesuaikan 100% dari Motion_Gui.py (servo_limits)
# Pose awal Basketball AdultSize dalam derajat Player.
CONTROL_JOINTS = [
    # Baris 1: id 19, 20 (Kepala)
    {"id": 19, "name": "head_yaw",             "label": "ID 19 - Head Pan (Yaw)",       "group": "Kepala",       "min_deg": -150, "max_deg": 150, "default": 0},
    {"id": 20, "name": "head_pitch",           "label": "ID 20 - Head Tilt (Pitch)",     "group": "Kepala",       "min_deg": -90,  "max_deg": 90,  "default": 35},

    # Baris 2: id 1, 3, 5 (Tangan Kanan)
    {"id": 1,  "name": "right_shoulder_pitch", "label": "ID 1 - R Shoulder Pitch",      "group": "Tangan Kanan", "min_deg": -120, "max_deg": 160, "default": 112},
    {"id": 3,  "name": "right_shoulder_roll",  "label": "ID 3 - R Shoulder Roll",       "group": "Tangan Kanan", "min_deg": -180, "max_deg": 180, "default": -5},
    {"id": 5,  "name": "right_elbow_pitch",    "label": "ID 5 - R Elbow Pitch",         "group": "Tangan Kanan", "min_deg": -180, "max_deg": 180, "default": -86},

    # Baris 3: id 7, 9, 11, 13, 15, 17 (Kaki Kanan)
    {"id": 7,  "name": "right_hip_yaw",        "label": "ID 7 - R Hip YawPitch",        "group": "Kaki Kanan",   "min_deg": -45,  "max_deg": 45,  "default": 0},
    {"id": 9,  "name": "right_hip_roll",       "label": "ID 9 - R Hip Roll",            "group": "Kaki Kanan",   "min_deg": -25,  "max_deg": 45,  "default": 0},
    {"id": 11, "name": "right_hip_pitch",      "label": "ID 11 - R Hip Pitch",          "group": "Kaki Kanan",   "min_deg": -90,  "max_deg": 30,  "default": -47},
    {"id": 13, "name": "right_knee_hip",       "label": "ID 13 - R Knee Pitch",         "group": "Kaki Kanan",   "min_deg": -120, "max_deg": 120, "default": -47},
    {"id": 15, "name": "right_ankle_pitch",    "label": "ID 15 - R Ankle Pitch",        "group": "Kaki Kanan",   "min_deg": -90,  "max_deg": 45,  "default": -32},
    {"id": 17, "name": "right_ankle_roll",     "label": "ID 17 - R Ankle Roll",         "group": "Kaki Kanan",   "min_deg": -25,  "max_deg": 25,  "default": 2.29},

    # Baris 4: id 8, 10, 12, 14, 16, 18 (Kaki Kiri)
    {"id": 8,  "name": "left_hip_yaw",         "label": "ID 8 - L Hip YawPitch",        "group": "Kaki Kiri",    "min_deg": -45,  "max_deg": 45,  "default": 0},
    {"id": 10, "name": "left_hip_roll",        "label": "ID 10 - L Hip Roll",           "group": "Kaki Kiri",    "min_deg": -45,  "max_deg": 25,  "default": 2.29},
    {"id": 12, "name": "left_hip_pitch",       "label": "ID 12 - L Hip Pitch",          "group": "Kaki Kiri",    "min_deg": -90,  "max_deg": 30,  "default": -47},
    {"id": 14, "name": "left_knee_pitch",      "label": "ID 14 - L Knee Pitch",         "group": "Kaki Kiri",    "min_deg": -120, "max_deg": 120, "default": -47},
    {"id": 16, "name": "left_ankle_pitch",     "label": "ID 16 - L Ankle Pitch",        "group": "Kaki Kiri",    "min_deg": -90,  "max_deg": 45,  "default": -33},
    {"id": 18, "name": "left_ankle_roll",      "label": "ID 18 - L Ankle Roll",         "group": "Kaki Kiri",    "min_deg": -25,  "max_deg": 25,  "default": -2.29},

    # Baris 5: id 2, 4, 6 (Tangan Kiri)
    {"id": 2,  "name": "left_shoulder_pitch",  "label": "ID 2 - L Shoulder Pitch",      "group": "Tangan Kiri",  "min_deg": -120, "max_deg": 120, "default": 120},
    {"id": 4,  "name": "left_shoulder_roll",   "label": "ID 4 - L Shoulder Roll",       "group": "Tangan Kiri",  "min_deg": -180, "max_deg": 180, "default": 5},
    {"id": 6,  "name": "left_elbow_pitch",     "label": "ID 6 - L Elbow Pitch",         "group": "Tangan Kiri",  "min_deg": -180, "max_deg": 180, "default": -86},
]


# mot.servos indexes Body joints (Config_OP_Robot.servo.idMap), starting at 1.
# Keep the five LongRight rows, but label them using the active Player idMap.
PLAYER_ROWS = (
    (19, 20),
    (2, 4, 6),
    (8, 10, 12, 14, 16, 18),
    (7, 9, 11, 13, 15, 17),
    (1, 3, 5),
)
PLAYER_SERVO_IDS = tuple(i for row in PLAYER_ROWS for i in row)
NAME_BY_ID = {joint["id"]: joint["name"] for joint in CONTROL_JOINTS}
START_ANGLES = {joint["name"]: joint["default"] for joint in CONTROL_JOINTS}


class MotionStudioApp(QMainWindow):
    open_editors = set()

    def __init__(self, profile=None):
        super().__init__()
        self.profile = profile
        self.controls = profile.controls if profile else CONTROL_JOINTS
        self.start_angles = {j["name"]: j["default"] for j in self.controls}
        self.channel_names = ([j["name"] for j in self.controls] if profile else
                              [NAME_BY_ID[i] for i in PLAYER_SERVO_IDS])

        self.setWindowTitle("BFC Motion Studio  /  " + (profile.name if profile else "Demo Humanoid"))
        screen = QApplication.primaryScreen().availableGeometry()
        self.resize(min(1380, int(screen.width()*.94)), min(910, int(screen.height()*.9)))

        # MuJoCo Physics State
        self.model = None
        self.data = None
        self.current_scene_path = DEFAULT_SCENE

        # Timeline / Keyframes Data
        self.keyframes = []
        self.playback_active = False
        self.playback_start_time = 0.0
        self.playback_timer = QTimer(self)
        self.playback_timer.timeout.connect(self._update_playback)

        # UI Widgets Storage
        self.joint_sliders = {}
        self.joint_spinboxes = {}

        # Inisialisasi
        if profile:
            self.model = profile.model
            self.model.vis.headlight.ambient[:] = 0.42
            self.data = mujoco.MjData(self.model)
            self.target_spin = None
            self.current_scene_path = None
        else:
            self._init_mujoco(self.current_scene_path)
        self._init_ui()
        self._reset_to_default_pose()
        self._add_current_as_keyframe()

    # ==========================================================================
    # INISIALISASI MUJOCO
    # ==========================================================================
    def _init_mujoco(self, scene_path):
        try:
            self.model = mujoco.MjModel.from_xml_path(scene_path)
            self.model.vis.headlight.ambient[:] = 0.42
            self.model.vis.headlight.diffuse[:] = 0.47
            self.data = mujoco.MjData(self.model)
            self.drives = [self.model.actuator(i).name for i in range(self.model.nu)]
            self.soles = [self.model.geom(side + "_sole").id for side in ("left", "right")]
            target = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, "target_spin")
            self.target_spin = self.model.jnt_qposadr[target] if target >= 0 else None
            self.current_scene_path = scene_path
            self.statusBar().showMessage("Seret untuk memutar   •   Seret kanan untuk menggeser   •   Gulir untuk zoom")
        except Exception as e:
            QMessageBox.critical(self, "MuJoCo Load Error", f"Gagal memuat scene:\n{str(e)}")

    def _open_urdf(self):
        path, _ = QFileDialog.getOpenFileName(self, "Buka model robot", "", "URDF (*.urdf *.URDF)")
        if not path:
            return
        try:
            from urdf_profile import UrdfProfile
            window = MotionStudioApp(UrdfProfile(path))
        except Exception as exc:
            QMessageBox.warning(self, "URDF tidak dapat dibuka", str(exc))
            return
        # Keep independent timelines and preserve unsaved work in the original editor.
        editors = self.open_editors
        editors.add(window)
        window.setAttribute(Qt.WA_DeleteOnClose)
        window.destroyed.connect(lambda: editors.discard(window))
        window.show()

    def closeEvent(self, event):
        self.viewport.vision.worker.shutdown(wait=False)
        self.viewport.release()
        super().closeEvent(event)

    def _init_ui(self):
        def button(layout, title, callback, primary=False):
            btn = QPushButton(title)
            if primary:
                btn.setObjectName("primary")
            btn.clicked.connect(callback)
            layout.addWidget(btn)
            return btn

        def panel(title):
            widget = QWidget()
            layout = QVBoxLayout(widget)
            layout.setContentsMargins(14, 10, 14, 10)
            label = QLabel(title)
            label.setObjectName("title")
            layout.addWidget(label)
            return widget, layout

        central = QWidget()
        self.setCentralWidget(central)
        main = QVBoxLayout(central)
        main.setContentsMargins(0, 0, 0, 0)
        top = QHBoxLayout()
        top.setContentsMargins(16, 8, 16, 6)
        brand = QLabel("BFC   /   Motion Studio")
        brand.setObjectName("title")
        top.addWidget(brand)
        button(top, "Buka URDF…", self._open_urdf)
        self.scene_combo = QComboBox()
        self.scene_combo.addItems(["Robot saja", "Rock Climbing"] if self.profile else
                                  ["Basketball", "Archery", "Robot saja", "Rock Climbing"])
        self.scene_combo.currentIndexChanged.connect(self._on_scene_changed)
        top.addWidget(self.scene_combo)
        self.side_pose = QCheckBox("Badan 90°")
        self.side_pose.setToolTip("Orientasi awal robot di simulasi Archery. Tidak disimpan dalam Lua.")
        self.side_pose.setChecked(True)
        self.side_pose.hide()
        self.side_pose.toggled.connect(self._orient_preview)
        top.addWidget(self.side_pose)
        self.field_button = button(top, "Lapangan", self._show_field)
        self.arena_button = button(top, "Arena", lambda: self.viewport.show_arena())
        self.random_button = button(top, "Acak bola", self._randomize_start)
        self.guides = QCheckBox("Garis bantu")
        self.guides.setChecked(True)
        top.addWidget(self.guides)
        self.chk_vision = QCheckBox("Vision Basket")
        self.chk_vision.setToolTip("Tampilkan hasil YOLO Basketball pada POV robot")
        top.addWidget(self.chk_vision)
        self.vision_profile = QComboBox()
        self.vision_profile.setToolTip("Model dan ukuran input YOLO. Ukuran rendah bisa melewatkan objek kecil.")
        self.vision_profile.hide()
        top.addWidget(self.vision_profile)
        if self.profile:
            for widget in (self.field_button, self.arena_button, self.random_button,
                           self.guides, self.chk_vision):
                widget.hide()
            top.addWidget(QLabel(f"URDF   /   {len(self.controls)} kanal   /   Kinematik"))
        top.addStretch()
        button(top, "Impor Lua", self._import_from_lua)
        button(top, "Ekspor Lua", self._export_to_lua)
        main.addLayout(top)

        workspace = QSplitter(Qt.Horizontal)
        left = QSplitter(Qt.Vertical)
        for split in (workspace, left):
            split.setChildrenCollapsible(False)
            split.setHandleWidth(6)
        main.addWidget(workspace)
        workspace.addWidget(left)
        preview = QWidget()
        view = QVBoxLayout(preview)
        view.setContentsMargins(0, 0, 0, 0)
        self.chk_pov = QCheckBox("POV robot")
        self.chk_pov.setToolTip("Kamera simulasi mengikuti kepala robot selama edit dan pemutaran motion")
        self.pov_position = QComboBox()
        self.pov_position.addItem("Kanan atas", "right")
        self.pov_position.addItem("Kiri atas", "left")
        self.pov_position.addItem("Penuh", "full")
        self.pov_position.setToolTip("Posisi tampilan kamera robot")
        self.pov_position.setVisible(False)
        self.chk_pov.toggled.connect(self.pov_position.setVisible)
        self.color_help = QCheckBox("Bantu warna")
        self.color_help.setChecked(True)
        self.color_help.setToolTip("Cek bola kuning dan pasangan ring merah dengan papan putih. Matikan untuk melihat YOLO asli.")
        self.color_help.hide()
        self.vision_data = QLabel()
        self.vision_data.setWordWrap(True)
        self.vision_data.setStyleSheet("color:#bfe7df; padding:2px 10px")
        self.vision_data.hide()
        self.viewport = Viewport(self)
        self.chk_vision.toggled.connect(self.viewport.vision.set_enabled)
        self.pov_position.currentIndexChanged.connect(self.viewport.switch_view)
        self.chk_pov.toggled.connect(self.viewport.switch_view)
        self.guides.toggled.connect(self.viewport.show_guides)
        view.addWidget(self.viewport, 1)
        controls = QHBoxLayout()
        controls.setContentsMargins(12, 0, 12, 5)
        button(controls, "Reset kamera", self.viewport.reset_camera)
        controls.addWidget(self.chk_pov)
        controls.addWidget(self.pov_position)
        controls.addWidget(self.color_help)
        controls.addStretch()
        self.chk_physics = QCheckBox("Fisika")
        self.chk_hold_torso = QCheckBox("Tahan torso")
        self.chk_physics.setChecked(True)
        self.chk_physics.setToolTip("Simulasikan gravitasi, aktuator, dan kontak saat Putar")
        self.chk_hold_torso.toggled.connect(self._hold_torso)
        controls.addWidget(self.chk_physics)
        controls.addWidget(self.chk_hold_torso)
        view.addLayout(controls)
        view.addWidget(self.vision_data)
        left.addWidget(preview)

        timeline, layout = panel("Keyframe")
        self.table_keyframes = QTableWidget(0, 3)
        table = self.table_keyframes
        table.setHorizontalHeaderLabels(["Frame", "Nama pose", "Durasi (s)"])
        table.verticalHeader().hide()
        table.setShowGrid(False)
        table.setColumnWidth(0, 68)
        table.horizontalHeader().setSectionResizeMode(1, QHeaderView.Stretch)
        table.setSelectionBehavior(QTableWidget.SelectRows)
        table.setSelectionMode(QTableWidget.SingleSelection)
        table.itemSelectionChanged.connect(self._on_keyframe_selected)
        table.itemChanged.connect(self._edit_frame)
        table.setMinimumHeight(72)
        layout.addWidget(table)
        edit = QHBoxLayout()
        button(edit, "+ Tambah", self._add_current_as_keyframe)
        button(edit, "Perbarui", self._update_selected_keyframe)
        button(edit, "Hapus", self._delete_selected_keyframe)
        edit.addStretch()
        button(edit, "Naik", self._move_keyframe_up)
        button(edit, "Turun", self._move_keyframe_down)
        layout.addLayout(edit)
        play = QHBoxLayout()
        self.btn_play_motion = button(play, "Putar", self._toggle_playback, True)
        self.btn_play_motion.setMinimumWidth(95)
        self.clock = QLabel()
        play.addWidget(self.clock)
        play.addStretch()
        self.chk_auto_reset = QCheckBox("Kembali ke awal")
        self.chk_auto_reset.setChecked(True)
        play.addWidget(self.chk_auto_reset)
        layout.addLayout(play)
        left.addWidget(timeline)
        left.setSizes([550, 230])
        left.setStretchFactor(0, 1)

        joints, column = panel("Sudut sendi")
        actions = QHBoxLayout()
        button(actions, "Pose awal", self._reset_to_default_pose)
        button(actions, "Nol", self._zero_all_pose)
        if not self.profile:
            button(actions, "Cermin kanan ke kiri", self._mirror_right_to_left)
        else:
            self.chk_physics.setChecked(False)
            for widget in (self.chk_pov, self.chk_hold_torso, self.chk_physics):
                widget.hide()
        column.addLayout(actions)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        column.addWidget(scroll)
        content = QWidget()
        grid = QGridLayout(content)
        grid.setContentsMargins(0, 0, 8, 0)
        grid.setHorizontalSpacing(10)
        grid.setVerticalSpacing(4)
        grid.setColumnStretch(2, 1)
        scroll.setWidget(content)
        row = 0
        group = None
        order = ["Kepala", "Tangan Kanan", "Tangan Kiri", "Kaki Kanan", "Kaki Kiri"]
        ordered = self.controls if self.profile else sorted(self.controls, key=lambda j: order.index(j["group"]))
        for joint in ordered:
            if joint["group"] != group:
                group = joint["group"]
                heading = QLabel(group)
                heading.setObjectName("section")
                grid.addWidget(heading, row, 0, 1, 4)
                row += 1
            name = joint["name"]
            number = QLabel(f"{joint['id']:02}")
            number.setObjectName("number")
            grid.addWidget(number, row, 0)
            title = name.replace("right_", "").replace("left_", "").replace("_", " ")
            label = QLabel(title.replace("knee hip", "knee pitch").capitalize())
            if self.profile:
                label.setText(label.fontMetrics().elidedText(name, Qt.ElideMiddle, 165))
                label.setToolTip(name)
                number.setToolTip("Urutan kanal Studio, bukan ID servo fisik")
            grid.addWidget(label, row, 1)
            slider = QSlider(Qt.Horizontal)
            factor = 100 if self.profile else 1
            slider.setRange(round(joint["min_deg"] * factor), round(joint["max_deg"] * factor))
            slider.setMinimumWidth(55)
            spin = QDoubleSpinBox()
            spin.setRange(joint["min_deg"], joint["max_deg"])
            spin.setSuffix("°")
            spin.setAlignment(Qt.AlignRight)
            spin.setButtonSymbols(QDoubleSpinBox.NoButtons)
            spin.setFixedWidth(110 if self.profile else 82)
            spin.setKeyboardTracking(False)
            for control in (slider, spin):
                control.installEventFilter(self)
            if self.profile:
                spin.setDecimals(5)
                spin.setRange(joint["min_deg"], joint["max_deg"])
            slider.valueChanged.connect(lambda value, box=spin: box.setValue(value / factor))
            spin.valueChanged.connect(lambda value, n=name, sl=slider: self._on_joint_changed(n, sl, value))
            self.joint_sliders[name] = slider
            self.joint_spinboxes[name] = spin
            if not self.profile and name in ("right_knee_hip", "left_knee_pitch"):
                slider.setEnabled(False)
                spin.setReadOnly(True)
                spin.setToolTip("Mengikuti hip pitch")
            grid.addWidget(slider, row, 2)
            grid.addWidget(spin, row, 3)
            row += 1
        grid.setRowStretch(row, 1)
        joints.setMinimumWidth(content.minimumSizeHint().width() + 52)
        workspace.addWidget(joints)
        workspace.setSizes([820, 420])
        workspace.setStretchFactor(0, 1)

    def eventFilter(self, obj, event):
        # Let the scroll area handle the wheel, even over joint values.
        if event.type() == QEvent.Wheel and isinstance(obj, (QSlider, QDoubleSpinBox)):
            event.ignore()
            return True
        return super().eventFilter(obj, event)

    def _hold_torso(self, checked):
        if checked:
            self.fixed_pose = self.data.qpos[:7].copy()

    def _edit_frame(self, item):
        frame = self.keyframes[item.row()]
        if item.column() == 1:
            frame["name"] = item.text()
        elif item.column() == 2:
            try:
                value = float(item.text().replace(",", "."))
                if math.isfinite(value) and value >= 0.01:
                    frame["duration"] = round(value, 2)
            except ValueError:
                pass
            self.table_keyframes.blockSignals(True)
            item.setText(f"{frame['duration']:.2f}")
            self.table_keyframes.blockSignals(False)
            self._update_clock()

    def _update_clock(self, elapsed=0):
        total = sum(frame["duration"] for frame in self.keyframes)
        self.clock.setText(f"{elapsed:.2f} / {total:.2f} s")

    def _show_field(self):
        self.viewport.show_field()

    def _randomize_start(self):
        if self.playback_active:
            self._toggle_playback()
        if self.current_scene_path == DEFAULT_SCENE:
            # BB-7.6: sample uniformly inside the ball circle, outside the 3-point arc.
            center = self.model.body("ball_zone").pos[:2]
            basket = self.model.body("basket_side").pos[:2]
            while True:
                offset = np.random.uniform(-.5, .5, size=2)
                point = center + offset
                if np.linalg.norm(offset) < .5 and np.linalg.norm(point - basket) > 1:
                    break
            self.model.body("ball_holder").pos[:2] = point
            start = self.model.joint("ball_freejoint").qposadr[0]
            self.model.qpos0[start:start+2] = point
        elif self.current_scene_path == ARCHERY_SCENE:
            # Leave clearance for both feet within the white lines.
            self.model.qpos0[:2] = np.random.uniform([-.42, -.31], [.17, .31])
        mujoco.mj_resetData(self.model, self.data)
        self._apply_current_sliders_to_mujoco()

    def _orient_preview(self, checked):
        if self.current_scene_path != ARCHERY_SCENE:
            return
        if self.playback_active:
            self._toggle_playback()
        half_angle = math.pi / 4 if checked else 0
        self.model.qpos0[3:7] = [math.cos(half_angle), 0, 0, math.sin(half_angle)]
        self._apply_current_sliders_to_mujoco()

    def _on_scene_changed(self, idx):
        if self.playback_active:
            self._toggle_playback()
        self.chk_vision.setChecked(False)
        if self.profile:
            try:
                model = self.profile.climbing_model() if idx else self.profile.model
            except Exception as exc:
                self.scene_combo.blockSignals(True)
                self.scene_combo.setCurrentIndex(0)
                self.scene_combo.blockSignals(False)
                QMessageBox.warning(self, "Gagal memuat arena", str(exc))
                return
            self.viewport.release()
            self.model = model
            self.data = mujoco.MjData(model)
            self.current_scene_path = CLIMBING_SCENE if idx else None
            for widget in (self.field_button, self.arena_button, self.guides):
                widget.setVisible(bool(idx))
            self._apply_current_sliders_to_mujoco()
            self.viewport.reset_camera()
            return
        self.chk_vision.setVisible(idx == 0)
        self.viewport.release()
        self._init_mujoco([DEFAULT_SCENE, ARCHERY_SCENE, ROBOT_ONLY_SCENE, CLIMBING_SCENE][idx])
        is_archery = self.current_scene_path == ARCHERY_SCENE
        self.side_pose.setVisible(is_archery)
        if is_archery:
            self._orient_preview(self.side_pose.isChecked())
        self.field_button.setVisible(idx != 2)
        self.arena_button.setVisible(idx != 2)
        self.random_button.setVisible(idx in (0, 1))
        self.random_button.setText("Acak bola" if idx == 0 else "Acak start")
        self.guides.setVisible(idx in (0, 3))
        self.viewport.reset_camera()
        self._apply_current_sliders_to_mujoco()

    def _on_joint_changed(self, joint_name, slider, val_deg):
        slider.blockSignals(True)
        slider.setValue(round(val_deg * (100 if self.profile else 1)))
        slider.blockSignals(False)

        if self.playback_active:
            return
        if not self.profile and joint_name.endswith("_hip_pitch"):
            knee = "right_knee_hip" if joint_name.startswith("right") else "left_knee_pitch"
            self.joint_spinboxes[knee].setValue(val_deg)
        self._apply_current_sliders_to_mujoco()

    def to_mujoco_angle(self, name, deg):
        if self.profile:
            return math.radians(deg)
        # Demo arms hang down at zero. Player uses 90 degrees for this pose.
        if name.endswith("_shoulder_pitch"):
            deg -= 90
        if name.endswith("_ankle_pitch"):
            deg = -deg
        return math.radians(deg)

    def _set_model_pose(self, angles_rad):
        if self.profile:
            self.profile.apply(self.data, angles_rad)
            return
        # RLWalk commands the knee servo in tandem with hip pitch.
        # Each parallel pair has one independent angle in the demo model.
        angles_rad.pop("right_knee_hip")
        angles_rad.pop("left_knee_pitch")
        for side in ("left", "right"):
            hip = angles_rad[side + "_hip_pitch"]
            ankle = angles_rad[side + "_ankle_pitch"]
            angles_rad[side + "_knee_return"] = -hip
            angles_rad[side + "_ankle_return"] = -ankle

        self.data.ctrl[:] = [angles_rad[name] for name in self.drives]
        if self.playback_active and self.chk_physics.isChecked():
            return

        self.data.qpos[:7] = self.model.qpos0[:7]
        self.data.qvel[:] = 0
        outside = []
        for name, angle in angles_rad.items():
            low, high = self.model.joint(name).range
            if not low <= angle <= high and not name.endswith(("_support", "_return")):
                outside.append(name)
            self.data.joint(name).qpos[0] = angle
        # Translate the free base until the lowest sole corner reaches the floor.
        mujoco.mj_fwdPosition(self.model, self.data)
        heights = []
        for sole in self.soles:
            vertical = self.data.geom_xmat[sole].reshape(3, 3)[2]
            extent = abs(vertical) @ self.model.geom_size[sole]
            heights.append(self.data.geom_xpos[sole, 2] - extent)
        self.data.qpos[2] -= min(heights)
        self.fixed_pose = self.data.qpos[:7].copy()
        if outside:
            self.statusBar().showMessage("Di luar batas simulasi: " + ", ".join(outside), 1500)

    def _apply_current_sliders_to_mujoco(self):
        if self.model is None or self.data is None:
            return

        angles_rad = {}
        for jnt in self.controls:
            name = jnt["name"]
            deg = self.joint_spinboxes[name].value()
            rad = self.to_mujoco_angle(name, deg)
            angles_rad[name] = rad

        self._set_model_pose(angles_rad)

        mujoco.mj_forward(self.model, self.data)

        self.viewport.update()

    def _reset_to_default_pose(self):
        mujoco.mj_resetData(self.model, self.data)
        for jnt in self.controls:
            name = jnt["name"]
            self.joint_spinboxes[name].setValue(jnt["default"])
        self._apply_current_sliders_to_mujoco()

    def _zero_all_pose(self):
        for jnt in self.controls:
            name = jnt["name"]
            self.joint_spinboxes[name].setValue(0.0)
        self._apply_current_sliders_to_mujoco()

    def _mirror_right_to_left(self):
        # Mirror Tangan Kanan (1, 3, 5) -> Tangan Kiri (2, 4, 6)
        r_pitch = self.joint_spinboxes["right_shoulder_pitch"].value()
        r_roll = self.joint_spinboxes["right_shoulder_roll"].value()
        r_elbow = self.joint_spinboxes["right_elbow_pitch"].value()

        self.joint_spinboxes["left_shoulder_pitch"].setValue(r_pitch)
        self.joint_spinboxes["left_shoulder_roll"].setValue(-r_roll)
        self.joint_spinboxes["left_elbow_pitch"].setValue(r_elbow)

        # Mirror Kaki Kanan (7, 9, 11, 13, 15, 17) -> Kaki Kiri (8, 10, 12, 14, 16, 18)
        self.joint_spinboxes["left_hip_yaw"].setValue(-self.joint_spinboxes["right_hip_yaw"].value())
        self.joint_spinboxes["left_hip_roll"].setValue(-self.joint_spinboxes["right_hip_roll"].value())
        self.joint_spinboxes["left_hip_pitch"].setValue(self.joint_spinboxes["right_hip_pitch"].value())
        self.joint_spinboxes["left_knee_pitch"].setValue(self.joint_spinboxes["right_knee_hip"].value())
        self.joint_spinboxes["left_ankle_pitch"].setValue(self.joint_spinboxes["right_ankle_pitch"].value())
        self.joint_spinboxes["left_ankle_roll"].setValue(-self.joint_spinboxes["right_ankle_roll"].value())

        self.statusBar().showMessage("Pose tangan & kaki kanan berhasil dicerminkan ke kiri!")

    # ==========================================================================
    # MANAJEMEN KEYFRAME
    # ==========================================================================
    def _add_current_as_keyframe(self):
        angles = {}
        for jnt in self.controls:
            name = jnt["name"]
            angles[name] = self.joint_spinboxes[name].value()

        frame_idx = len(self.keyframes) + 1
        default_name = f"Pose {frame_idx}"
        if frame_idx == 1:
            default_name = "Pose awal"
        elif not self.profile and frame_idx == 2:
            default_name = "Reach / Approach"
        elif not self.profile and frame_idx == 3:
            default_name = "Grab / Hold"
        elif not self.profile and frame_idx == 4:
            default_name = "Throw / Release"

        new_kf = {
            "name": default_name,
            "duration": 1.2,
            "angles": angles
        }
        self.keyframes.append(new_kf)
        self._refresh_keyframe_table()
        self.table_keyframes.selectRow(len(self.keyframes) - 1)

    def _refresh_keyframe_table(self):
        self._update_clock()
        self.table_keyframes.blockSignals(True)
        self.table_keyframes.setRowCount(len(self.keyframes))
        for row, kf in enumerate(self.keyframes):
            item_num = QTableWidgetItem(f"{row+1:02}")
            item_num.setFlags(item_num.flags() ^ Qt.ItemIsEditable)

            item_name = QTableWidgetItem(kf["name"])
            item_dur = QTableWidgetItem(f"{kf['duration']:.2f}")

            self.table_keyframes.setItem(row, 0, item_num)
            self.table_keyframes.setItem(row, 1, item_name)
            self.table_keyframes.setItem(row, 2, item_dur)

        self.table_keyframes.blockSignals(False)

    def _on_keyframe_selected(self):
        sel = self.table_keyframes.selectedIndexes()
        if not sel:
            return
        row = sel[0].row()
        kf = self.keyframes[row]

        for name, deg in kf["angles"].items():
            if name in self.joint_spinboxes:
                self.joint_spinboxes[name].setValue(deg)

    def _update_selected_keyframe(self):
        sel = self.table_keyframes.selectedIndexes()
        if not sel:
            return
        row = sel[0].row()

        for jnt in self.controls:
            name = jnt["name"]
            self.keyframes[row]["angles"][name] = self.joint_spinboxes[name].value()

        item_name = self.table_keyframes.item(row, 1)
        item_dur = self.table_keyframes.item(row, 2)
        if item_name:
            self.keyframes[row]["name"] = item_name.text()
        if item_dur:
            try:
                self.keyframes[row]["duration"] = float(item_dur.text())
            except ValueError:
                pass

        self.statusBar().showMessage(f"Keyframe {row+1} berhasil diperbarui!")

    def _delete_selected_keyframe(self):
        sel = self.table_keyframes.selectedIndexes()
        if not sel:
            return
        row = sel[0].row()
        self.keyframes.pop(row)
        self._refresh_keyframe_table()

    def _move_keyframe_up(self):
        sel = self.table_keyframes.selectedIndexes()
        if not sel or sel[0].row() == 0:
            return
        row = sel[0].row()
        self.keyframes[row], self.keyframes[row-1] = self.keyframes[row-1], self.keyframes[row]
        self._refresh_keyframe_table()
        self.table_keyframes.selectRow(row - 1)

    def _move_keyframe_down(self):
        sel = self.table_keyframes.selectedIndexes()
        if not sel or sel[0].row() >= len(self.keyframes) - 1:
            return
        row = sel[0].row()
        self.keyframes[row], self.keyframes[row+1] = self.keyframes[row+1], self.keyframes[row]
        self._refresh_keyframe_table()
        self.table_keyframes.selectRow(row + 1)

    # ==========================================================================
    # SIMULASI & PLAYBACK MOTION (INTERPOLASI HALUS)
    # ==========================================================================
    def _toggle_playback(self):
        if self.playback_active:
            self.playback_active = False
            self.playback_timer.stop()
            self.chk_physics.setEnabled(not self.profile)
            self.btn_play_motion.setText("Putar")
            return

        if not self.keyframes:
            QMessageBox.warning(self, "Peringatan", "Minimal buat 1 Keyframe untuk bisa disimulasikan!")
            return

        self.playback_total_time = sum(kf["duration"] for kf in self.keyframes)
        self._reset_to_default_pose()
        if self.chk_physics.isChecked():
            # Sample the linear Player trajectory at physics time, independent of GUI FPS.
            targets = [self.start_angles] + [frame["angles"] for frame in self.keyframes]
            self.control_points = np.array([
                [self.to_mujoco_angle(name, pose[name]) for name in self.drives]
                for pose in targets
            ])
            self.control_times = np.cumsum([0.] + [frame["duration"] for frame in self.keyframes])
        self.playback_start_time = time.monotonic()
        self.chk_physics.setEnabled(False)
        self.playback_active = True
        self.btn_play_motion.setText("Stop")

        self.playback_timer.start(16)

    def _simulate_until(self, elapsed):
        model, data = self.model, self.data
        while data.time + model.opt.timestep / 2 <= elapsed:
            index = self.control_times.searchsorted(data.time, side="right")
            start, end = self.control_times[index-1:index+1]
            fraction = (data.time - start) / (end - start)
            previous, target = self.control_points[index-1:index+1]
            data.ctrl[:] = previous + fraction * (target - previous)
            mujoco.mj_step(model, data)
            if self.chk_hold_torso.isChecked():
                data.qpos[:7] = self.fixed_pose
                data.qvel[:6] = 0

    def _update_playback(self):
        if not self.playback_active:
            return

        elapsed = time.monotonic() - self.playback_start_time
        if self.chk_physics.isChecked():
            self._simulate_until(min(elapsed, self.playback_total_time))
        self._update_clock(min(elapsed, self.playback_total_time))
        start_angles = self.start_angles
        for index, frame in enumerate(self.keyframes):
            duration = frame["duration"]
            if elapsed < duration:
                self.table_keyframes.blockSignals(True)
                self.table_keyframes.selectRow(index)
                self.table_keyframes.blockSignals(False)
                break
            elapsed -= duration
            start_angles = frame["angles"]
        else:
            mujoco.mj_forward(self.model, self.data)
            self.viewport.update()
            self._toggle_playback()
            if self.chk_auto_reset.isChecked():
                self._reset_to_default_pose()
            elif not self.chk_physics.isChecked():
                for name, angle in self.keyframes[-1]["angles"].items():
                    self.joint_spinboxes[name].setValue(angle)
                self._apply_current_sliders_to_mujoco()
            return

        fraction = elapsed / duration
        angles_rad = {}
        for jnt in self.controls:
            name = jnt["name"]
            deg_a = start_angles.get(name, 0.0)
            deg_b = frame["angles"].get(name, 0.0)
            interp_deg = deg_a + (deg_b - deg_a) * fraction

            self.joint_spinboxes[name].blockSignals(True)
            self.joint_spinboxes[name].setValue(interp_deg)
            self.joint_sliders[name].blockSignals(True)
            self.joint_sliders[name].setValue(round(interp_deg * (100 if self.profile else 1)))
            self.joint_spinboxes[name].blockSignals(False)
            self.joint_sliders[name].blockSignals(False)

            rad_val = self.to_mujoco_angle(name, interp_deg)
            angles_rad[name] = rad_val

        self._set_model_pose(angles_rad)

        mujoco.mj_forward(self.model, self.data)
        self.viewport.update()

    def _export_to_lua(self):
        if not self.keyframes:
            QMessageBox.warning(self, "Peringatan", "Belum ada keyframe untuk diekspor!")
            return

        default_dir = os.path.expanduser("~") if self.profile else os.path.join(STUDIO_DIR, "..", "examples")
        if not os.path.exists(default_dir):
            default_dir = os.path.expanduser("~")

        filepath, _ = QFileDialog.getSaveFileName(
            self, "Simpan File Keyframe .lua",
            os.path.join(default_dir, "km_custom_motion.lua"),
            "Lua Files (*.lua)"
        )

        if not filepath:
            return

        try:
            lines = ["local mot={};", "", "mot.servos={",
                     ",".join(str(i) for i in range(1, len(self.channel_names) + 1)) + ",",
                     "};", "mot.keyframes={"]

            if self.profile:
                lines.insert(0, "-- BFC-URDF " + json.dumps(self.channel_names))
            for idx, kf in enumerate(self.keyframes):
                name = " ".join(kf["name"].splitlines()).strip()
                lines.append("")
                if idx or name != "Frame 1":
                    lines.extend([f"--{idx}", f"-- {name}"])
                lines.extend(["{", "angles=vector.new({"])
                if self.profile:
                    lines.append(",".join(str(kf["angles"][n]) for n in self.channel_names))
                for row in (() if self.profile else PLAYER_ROWS):
                    values = [float(kf["angles"][NAME_BY_ID[i]]) for i in row]
                    text = ",".join(str(int(v)) if v.is_integer() else repr(v) for v in values)
                    if row != PLAYER_ROWS[-1]:
                        text += ","
                    if idx == 0:
                        text = f"{text:<32}  -- id " + ",".join(map(str, row))
                    lines.append(text)
                lines.extend(["})*math.pi/180,", f"duration = {kf['duration']};", "},"])

            lines.extend(["};", "", "return mot;", ""])
            with open(filepath, "w", encoding="utf-8") as f:
                f.write("\n".join(lines))

            if self.profile:
                QMessageBox.information(self, "Motion URDF", "Tersimpan dalam urutan kanal Studio. Verifikasi pemetaan Player sebelum dipakai di robot.")
                return
            QMessageBox.information(self, "Berhasil!", f"Motion berhasil diekspor ke:\n{filepath}\n\nProfil demonstrasi • Periksa urutan kanal sebelum memakai file ini di sistem lain.")
            self.statusBar().showMessage(f"Ekspor sukses: {os.path.basename(filepath)}")

        except Exception as e:
            QMessageBox.critical(self, "Gagal Ekspor", f"Terjadi kesalahan saat menyimpan:\n{str(e)}")

    def _import_from_lua(self):
        default_dir = os.path.expanduser("~") if self.profile else os.path.join(STUDIO_DIR, "..", "examples")
        if not os.path.exists(default_dir):
            default_dir = os.path.expanduser("~")

        filepath, _ = QFileDialog.getOpenFileName(
            self, "Buka File Keyframe .lua",
            default_dir,
            "Lua Files (*.lua)"
        )
        if not filepath:
            return

        try:
            with open(filepath, "r") as f:
                content = f.read()

            import re
            marker = re.search(r"^-- BFC-URDF (.+)$", content, re.MULTILINE)
            if marker and (not self.profile or json.loads(marker[1]) != self.channel_names):
                raise ValueError("Daftar sendi motion berbeda dari model yang aktif.")
            if self.profile and not marker:
                raise ValueError("Motion tidak memiliki daftar kanal BFC-URDF. Urutan Player belum diketahui.")
            # Preserve comment positions so a pose name can be read above each frame.
            source = re.sub(r"--\[\[.*?\]\]", "", content, flags=re.DOTALL)
            clean_text = re.sub(r"--[^\n]*", lambda m: " " * len(m[0]), source)

            # 2. Parsing regex fleksibel untuk vector.new({ ... })*math.pi/180 maupun { ... }
            pattern = r"\{\s*angles\s*=\s*(?:vector\.new\s*\(\s*)?\{([^}]+)\}(?:\s*\))?(\s*\*\s*math\.pi\s*/\s*180)?.*?duration\s*=\s*([0-9.]+(?:[eE][-+]?\d+)?)"
            keyframe_blocks = list(re.finditer(pattern, clean_text, re.DOTALL))

            if not keyframe_blocks:
                QMessageBox.warning(self, "Format Tidak Dikenal", "Gagal mem-parsing keyframe dari file Lua tersebut.\nPastikan file memiliki mot.keyframes dengan struktur angles dan duration.")
                return

            servos = re.search(r"mot\.servos\s*=\s*\{([^}]*)\}", clean_text)
            indices = [int(x) for x in servos[1].split(",") if x.strip()] if servos else []
            if not indices or any(i < 1 or i > len(self.channel_names) for i in indices):
                raise ValueError("Indeks mot.servos tidak valid.")
            names = [self.channel_names[i - 1] for i in indices]
            frames = []
            for idx, block in enumerate(keyframe_blocks):
                angles_str, is_deg_str, dur_str = block.groups()
                preceding = source[:block.start()].rstrip().rsplit("\n", 1)[-1].strip()
                pose_name = preceding[2:].strip() if preceding.startswith("--") else ""
                raw_nums = re.findall(r"[-+]?[0-9]*\.?[0-9]+(?:[eE][-+]?[0-9]+)?", angles_str)
                nums = [float(x) for x in raw_nums]
                is_deg = bool(is_deg_str.strip())

                if len(nums) != len(names):
                    raise ValueError(f"Jumlah sudut frame {idx+1} berbeda dari mot.servos.")
                angles_deg = self.start_angles.copy()
                for name, val in zip(names, nums):
                    angles_deg[name] = val if is_deg else math.degrees(val)

                if self.profile:
                    if not math.isfinite(float(dur_str)) or float(dur_str) < .01:
                        raise ValueError("Durasi frame tidak valid.")
                    for j in self.controls:
                        if not j["min_deg"] - 1e-5 <= angles_deg[j["name"]] <= j["max_deg"] + 1e-5:
                            raise ValueError(f"Frame {idx+1}: sudut {j['name']} di luar batas URDF.")
                frames.append({
                    "name": pose_name or f"Frame {idx+1}",
                    "duration": float(dur_str),
                    "angles": angles_deg
                })

            self.keyframes = frames
            self._refresh_keyframe_table()
            if self.keyframes:
                self.table_keyframes.selectRow(0)
                self._on_keyframe_selected()

            QMessageBox.information(self, "Berhasil!", f"Berhasil memuat {len(self.keyframes)} keyframe dari {os.path.basename(filepath)}!")
            self.statusBar().showMessage(f"Impor sukses: {os.path.basename(filepath)} ({len(self.keyframes)} frame)")

        except Exception as e:
            QMessageBox.critical(self, "Gagal Membaca", f"Error saat membaca file Lua:\n{str(e)}")


# ==============================================================================
# MAIN ENTRY POINT
# ==============================================================================
if __name__ == "__main__":
    QApplication.setAttribute(Qt.AA_DontUseNativeDialogs, True)

    app = QApplication(sys.argv)
    app.setStyle("Fusion")

    with open(os.path.join(STUDIO_DIR, "studio.qss")) as style:
        app.setStyleSheet(style.read())

    import argparse
    parser = argparse.ArgumentParser(description="BFC Motion Studio")
    parser.add_argument("--urdf", help="Buka editor kinematik dengan file URDF")
    args = parser.parse_args(app.arguments()[1:])
    profile = None
    if args.urdf:
        from urdf_profile import UrdfProfile
        try:
            profile = UrdfProfile(args.urdf)
        except Exception as exc:
            parser.error(str(exc))
    window = MotionStudioApp(profile)
    window.show()
    sys.exit(app.exec_())
