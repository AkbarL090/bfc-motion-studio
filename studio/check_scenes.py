"""Compile every shipped scene and exercise its dynamics without a display."""
from pathlib import Path
import mujoco
import numpy as np

here = Path(__file__).resolve().parent
for path in [here / "humanoid.xml", *sorted(here.glob("scene_*.xml"))]:
    model = mujoco.MjModel.from_xml_path(str(path))
    data = mujoco.MjData(model)
    assert model.nu == 18 and model.nmesh == 0
    assert model.camera("robot_pov").id >= 0
    mujoco.mj_step(model, data, nstep=50)
    assert np.isfinite(data.qpos).all() and np.isfinite(data.qvel).all()
    assert np.isclose(data.time, 50 * model.opt.timestep)
    print(path.name, "OK")
