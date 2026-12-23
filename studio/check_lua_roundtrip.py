"""Check Studio's Lua import and export without writing to Player files."""
import re
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

from motion_studio import QApplication, MotionStudioApp, QFileDialog, QMessageBox

KEYFRAMES = Path(__file__).resolve().parent.parent / "examples"


def numbers(path):
    code = re.sub(r"--.*", "", path.read_text())
    return [float(n) for n in re.findall(r"-?\d+(?:\.\d+)?(?:[eE][-+]?\d+)?", code)]


def convert(window, src, dst):
    with patch.object(QFileDialog, "getOpenFileName", return_value=(str(src), "")), \
         patch.object(QFileDialog, "getSaveFileName", return_value=(str(dst), "")):
        window._import_from_lua()
        window._export_to_lua()
    assert numbers(src) == numbers(dst), src
    return [kf["name"] for kf in window.keyframes]


def main():
    app = QApplication(["check", "-platform", "offscreen"])
    with TemporaryDirectory() as tmp, patch.object(QMessageBox, "information"), \
         patch.object(QMessageBox, "warning", side_effect=AssertionError), \
         patch.object(QMessageBox, "critical", side_effect=AssertionError):
        window = MotionStudioApp()
        for filename in ("wave.lua",):
            src = KEYFRAMES / filename
            dst = Path(tmp) / filename
            second = Path(tmp) / "second.lua"
            names = convert(window, src, dst)
            assert names[0] == "Frame 1"
            assert names == convert(window, dst, second)
            assert dst.read_bytes() == second.read_bytes()
            rows = re.findall(r"angles=vector.new\(\{\n([^}]+)", dst.read_text())
            assert len(rows) == len(names)
            for block in rows:
                assert [len(row.split("--")[0].strip().rstrip(",").split(","))
                        for row in block.splitlines()] == [2, 3, 6, 6, 3]
            print(filename, len(names), "OK")
        window.close()


if __name__ == "__main__":
    main()
