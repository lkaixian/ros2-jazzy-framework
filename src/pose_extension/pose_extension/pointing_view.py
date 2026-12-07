"""A picture that shows the pointing as the robot reads it, so the person pointing can see it works: the arm (shoulder, elbow, wrist),
the line it points along, the bag boxes, and the bag it chose. ROS-free (OpenCV only)."""
import math

import cv2

GREEN, YELLOW, WHITE, RED = (0, 220, 0), (0, 220, 255), (255, 255, 255), (0, 0, 255)


def _say(img, text, y, col):
    cv2.putText(img, text, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 0), 4)
    cv2.putText(img, text, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.8, col, 2)


def draw_pointing(frame, arm, boxes, hit, angles=(), max_angle=30.0, caption=''):
    """Draw on a copy of `frame` (BGR): arm = (shoulder, elbow, wrist) in pixels or None, boxes = [(label, (x1, y1, x2, y2))],
    hit = the chosen (label, box) or None, angles = degrees of each box from the line. Returns the picture."""
    img = frame.copy()
    for label, (x1, y1, x2, y2) in boxes:
        cv2.rectangle(img, (int(x1), int(y1)), (int(x2), int(y2)), WHITE, 1)
    if arm is None:
        _say(img, 'no arm seen: hold it out and point', 30, RED)
        return img
    sh, el, wr = ((int(x), int(y)) for x, y in arm)
    d = (wr[0] - el[0], wr[1] - el[1])
    n = math.hypot(*d) or 1.0
    far = (int(wr[0] + d[0] / n * 1500), int(wr[1] + d[1] / n * 1500))
    cv2.line(img, wr, far, YELLOW, 2)                                    # where the arm points
    cv2.line(img, sh, el, GREEN, 4)
    cv2.line(img, el, wr, GREEN, 4)
    for p in (sh, el, wr):
        cv2.circle(img, p, 8, GREEN, -1)
    if hit is not None:
        label, (x1, y1, x2, y2) = hit
        cv2.rectangle(img, (int(x1), int(y1)), (int(x2), int(y2)), GREEN, 4)
        _say(img, caption or f'pointing at the {label.replace("_", " ")}', 30, GREEN)
    else:
        best = f', closest bag {min(angles):.0f} deg off (limit {max_angle:.0f})' if len(angles) else ', no bag seen'
        _say(img, 'arm seen' + best, 30, YELLOW)
    return img
