"""Basketball-only pixel checks for the yellow ball and red cup under a white board."""
import numpy as np


def candidates(bgr):
    import cv2
    h, w = bgr.shape[:2]
    # Bound the cost for fullscreen previews.
    scale = min(1., 640 / w)
    if scale < 1:
        bgr = cv2.resize(bgr, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
    hue, sat, val = cv2.split(cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV))

    def regions(mask):
        stats = cv2.connectedComponentsWithStats(mask.astype(np.uint8))[2]
        for x, y, width, height, area in stats[1:]:
            if min(width, height) >= 5 and area > .44 * width * height:
                yield (x, y, width, height)

    def box(r):
        x, y, width, height = r
        return tuple(round(i / scale) for i in (x, y, x + width, y + height))

    found = {}
    yellow = (hue >= 20) & (hue <= 43) & (sat > 85) & (val > 80)
    balls = [r for r in regions(yellow) if .68 <= r[2]/r[3] <= 1.45]
    if balls:
        found["ball"] = box(max(balls, key=lambda r: r[2]*r[3]))
    white = (sat < 46) & (val > 170)
    # Break narrow white field lines touching the board.
    white = cv2.morphologyEx(white.astype(np.uint8), cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    boards = [r for r in regions(white) if .68 <= r[2]/r[3] <= 1.45]
    red = ((hue < 10) | (hue > 170)) & (sat > 90) & (val > 80)
    for rim in sorted(regions(red), key=lambda r: -r[2]*r[3]):
        x, y, rw, rh = rim
        if not .8 <= rw/rh <= 2.4:
            continue
        for board in boards:
            bx, by, bw, bh = board
            if (.5 < rw/bw < 1.35 and abs(bx+bw/2-x-rw/2) < .32*bw
                    and abs(by+bh-y) < .32*bh):
                found.update(rim=box(rim), backboard=box(board))
                return found
    return found


def annotate(bgr, result, assisted):
    import cv2
    hints = candidates(bgr) if assisted else {}
    detections = []
    for x1, y1, x2, y2, score, index in result.boxes.data.cpu().tolist():
        name = result.names[int(index)]
        if assisted and name == "ball":
            if "ball" not in hints:
                continue
            a, b, c, d = hints["ball"]
            if not (a <= (x1+x2)/2 <= c and b <= (y1+y2)/2 <= d):
                continue
        detections.append((name, score, tuple(map(round, (x1, y1, x2, y2)))))
    detections.sort(key=lambda item: -item[1])
    best = {}
    for name, score, bounds in detections:
        best.setdefault(name, (score, bounds))
    if assisted:
        for name, bounds in hints.items():
            best.setdefault(name, (None, bounds))
        detections = [(name, *values) for name, values in best.items()]
    h, w = bgr.shape[:2]
    font = cv2.FONT_HERSHEY_SIMPLEX
    size = max(.35, min(.75, w/980))
    for name, score, (x, y, right, bottom) in detections:
        color = (255, 210, 50) if score is not None else (45, 184, 255)
        label = f"{name} {score:.2f}" if score is not None else f"{name} CV"
        tw, th = cv2.getTextSize(label, font, size, 1)[0]
        left = max(0, min(x, w-tw-6))
        top = max(0, y-th-7) if y >= th+7 else y
        cv2.rectangle(bgr, (x, y), (right, bottom), color, 2)
        cv2.rectangle(bgr, (left, top), (left+tw+6, top+th+6), color, -1)
        cv2.putText(bgr, label, (left+3, top+th+2), font, size, (10, 15, 20), 1, cv2.LINE_AA)
    rows = []
    for name in ("ball", "rim", "backboard"):
        if name not in best:
            rows.append(f"{name}  —")
            continue
        score, (x, y, right, bottom) = best[name]
        source = f"YOLO {score:.2f}" if score is not None else "CV"
        rows.append(f"{name}  {source}  ({(x+right)//2}, {(y+bottom)//2})  {right-x}×{bottom-y}")
    return len(detections), "    |    ".join(rows)
