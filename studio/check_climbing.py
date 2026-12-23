"""Smoke test the RC-1 map, ground clearance, and scene controls."""
import os
os.environ.setdefault("MUJOCO_GL", "egl")
import numpy as np
from motion_studio import QApplication, MotionStudioApp, mujoco as mj
from PyQt5.QtGui import QImage

app = QApplication(["test", "-platform", "offscreen"])
w = MotionStudioApp()
w.scene_combo.setCurrentText("Rock Climbing")
m = w.model
wall = m.geom("rc_wall")
assert np.allclose(2 * wall.size[1:], [.90, 1.80])
assert np.isclose(wall.pos[0] - wall.size[0] - m.qpos0[0], .50)
assert min(m.geom("court").size[:2]) >= 1.
holds = np.array([m.geom(i).pos.copy() for i in range(m.ngeom)
                  if m.geom(i).name.startswith("rc_hold_")])
assert np.isclose(holds[:, 2].min() + .004, .1)
distances = np.linalg.norm(holds[:, None] - holds, axis=2)
nearest = (distances + np.eye(len(holds))).min(axis=0)
assert nearest.min() >= .1 and nearest.max() <= .20
assert w.random_button.isHidden() and not w.guides.isHidden()
print(len(holds), 'holds', nearest.min(), nearest.max())
with mj.Renderer(m, height=360, width=640, max_geom=1000) as renderer:
    renderer.update_scene(w.data, camera=w.viewport.camera)
    image = renderer.render()
    assert image.std() > 5
    if os.getenv('BFC_PREVIEW'):
        QImage(image.data, 640, 360, 640*3, QImage.Format_RGB888).save(os.environ['BFC_PREVIEW'])
w.viewport.show_field()
w.viewport.show_arena()
w.close()
