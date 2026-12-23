"""Exercise variable channel counts, mimic, timeline and custom Lua without hardware."""
import math
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch
from motion_studio import QApplication, MotionStudioApp, QFileDialog, QMessageBox
from urdf_profile import UrdfProfile

ROBOT = """<robot name="Mini">
<link name="base"><visual><geometry><box size=".1 .1 .2"/></geometry></visual></link>
<link name="leg"><visual><geometry><box size=".05 .05 .1"/></geometry></visual></link>
<link name="foot"/><link name="wheel"/><link name="follower"/>
<joint name="right_hip_pitch" type="revolute"><parent link="base"/><child link="leg"/>
<limit lower="-0.4" upper="0.7" velocity="1" effort="1"/></joint>
<joint name="sole" type="fixed"><parent link="leg"/><child link="foot"/></joint>
<joint name="wheel" type="continuous"><parent link="base"/><child link="wheel"/></joint>
<joint name="copy" type="continuous"><parent link="base"/><child link="follower"/>
<mimic joint="right_hip_pitch" multiplier="-1" offset="0.1"/></joint>
</robot>"""

app = QApplication(['test', '-platform', 'offscreen'])
with TemporaryDirectory() as tmp, patch.object(QMessageBox, 'information'), \
        patch.object(QMessageBox, 'critical', side_effect=AssertionError):
    path = Path(tmp) / 'mini.urdf'
    path.write_text(ROBOT)
    window = MotionStudioApp(UrdfProfile(path))
    assert window.channel_names == ['right_hip_pitch', 'wheel']
    assert not window.chk_physics.isChecked() and window.chk_pov.isHidden()
    window.joint_sliders['right_hip_pitch'].setValue(2015)
    assert math.isclose(window.data.joint('copy').qpos[0], .1 - math.radians(20.15))
    window.joint_spinboxes['wheel'].setValue(120)
    window._add_current_as_keyframe()
    dst = str(Path(tmp) / 'test.lua')
    with patch.object(QFileDialog, 'getSaveFileName', return_value=(dst, '')), \
            patch.object(QFileDialog, 'getOpenFileName', return_value=(dst, '')):
        window._export_to_lua()
        window.keyframes.clear()
        window._import_from_lua()
    assert len(window.keyframes) == 2 and window.keyframes[1]['angles']['wheel'] == 120
    window._toggle_playback()
    window.playback_start_time -= 1.8
    window._update_playback()
    assert 59 <= math.degrees(window.data.joint('wheel').qpos[0]) <= 65
    window._toggle_playback()
    window.close()
    path.write_text(ROBOT.replace('</robot>', '<transmission name="servo"><joint name="wheel"/></transmission></robot>'))
    profile = UrdfProfile(path)
    assert [c['name'] for c in profile.controls] == ['wheel']
    from PyQt5.QtCore import QEvent
    adult = MotionStudioApp()
    with patch.object(QFileDialog, 'getOpenFileName', return_value=(str(path), '')):
        adult._open_urdf()
    child, = adult.open_editors
    assert child.channel_names == ['wheel']
    assert len(adult.joint_sliders) == 20
    child.scene_combo.setCurrentText("Rock Climbing")
    assert child.model.geom("rc_wall").id >= 0
    child.joint_spinboxes['wheel'].setValue(30)
    assert math.isclose(child.data.joint('urdf_wheel').qpos[0], math.pi/6)
    child.scene_combo.setCurrentText("Robot saja")
    assert child.model is child.profile.model
    child._add_current_as_keyframe()
    assert len(adult.keyframes) == 1
    child.close()
    app.sendPostedEvents(None, QEvent.DeferredDelete)
    assert not adult.open_editors
    adult.close()
    print('URDF profile and Lua OK')
