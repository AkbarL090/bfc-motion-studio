# BFC Motion Studio

[Dokumentasi Bahasa Indonesia](../README.md) · [Download ZIP](https://github.com/AkbarL090/bfc-motion-studio/archive/refs/heads/main.zip)

I built this desktop editor to iterate on humanoid poses while working with Barelang FC at Politeknik Negeri Batam. The editor combines a joint panel, a keyframe timeline, an external camera and a robot head camera. It runs locally with PyQt5 and MuJoCo.

![Motion Studio showing the wave example](studio.png)

## Run on Ubuntu with Python 3.12

```bash
sudo apt install git python3-venv python3-pyqt5 libgl1 libegl1 libxkbcommon-x11-0 libxcb-xinerama0 libxcb-cursor0
git clone https://github.com/AkbarL090/bfc-motion-studio.git
cd bfc-motion-studio
/usr/bin/python3 -m venv --system-site-packages .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
bash run_studio.sh
```

For a first run, uncheck **Fisika** (physics), choose **Impor Lua**, open [wave.lua](../examples/wave.lua) and click **Putar** (play). Select a pose, change the elbow angle, then click **Perbarui** (update). **Tambah** adds a new pose. Double-click a duration to edit its value in seconds. Use **Ekspor Lua** to save a copy.

The public demo uses primitive geometry and synthetic physical parameters. It needs no team CAD, ROS installation or robot hardware. The 20 pose channels map to 18 independent actuators. These demo files are intended for simulation.

For a different robot, try `bash run_studio.sh --urdf examples/mini.urdf` or use **Buka URDF…**. The editor creates a separate fixed-base kinematic timeline for revolute and continuous joints. Channel numbers follow the editor's profile and do not identify physical servo addresses. Keep mesh folders with the URDF.

Basketball detection requires separate weights. Tournament strategies, Archery tracking, hardware bridges and private robot models are outside this distribution.

[Implementation notes and tests](engineering.md) · [Author](https://github.com/AkbarL090)
