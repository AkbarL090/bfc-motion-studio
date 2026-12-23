"""Run with python3 check_pov_qt.py on a desktop with OpenGL."""
import numpy as np
from motion_studio import QApplication, MotionStudioApp


def capture(viewport, side):
    image = viewport.grabFramebuffer()
    scale = viewport.devicePixelRatioF()
    offset = round(11 * scale)
    x = offset if side == "left" else image.width() - 1 - offset
    color = image.pixelColor(x, offset).getRgb()[:3]
    assert np.allclose(color, [128, 214, 196], atol=3), (side, color)
    width = round(min(image.width() * .31, image.height() * .38 * 16 / 9))
    margin = round(12 * scale)
    left = margin if side == "left" else image.width() - margin - width
    return image.copy(left, margin, width, round(width * 9 / 16))


def main():
    app = QApplication([])
    window = MotionStudioApp()
    window.chk_pov.setChecked(True)
    window.show()
    try:
        app.processEvents()
        for side in ("right", "left"):
            window.pov_position.setCurrentIndex(window.pov_position.findData(side))
            initial = capture(window.viewport, side)
        window.keyframes[0]["angles"]["head_yaw"] = 40
        window._toggle_playback()
        window.playback_start_time -= .7
        window._update_playback()
        assert capture(window.viewport, "left") != initial, "POV did not change during playback"
        print("Qt POV OK")
    finally:
        window.close()


if __name__ == "__main__":
    main()
