"""Vision helpers that need no calibration and never touch the arm: smoke test and operator crops.

Pictures come from the bench camera service (a465.camcal.CAMERA_URL), which serves the image turned
90 degrees clockwise (1080 wide x 1920 tall, base at the bottom, gripper at the top).
"""
import os
import urllib.request

import numpy as np

from a465 import camcal

# Crop boxes as fractions (x0, y0, x1, y1) of the UPRIGHT picture. INFERRED, not measured: the wrist is
# assumed to be in the upper part of the frame, the J6 marks in the very top. The operator should look
# at the saved full picture and pass real boxes with --crop NAME=x0,y0,x1,y1.
DEFAULT_CROPS = {"wrist": (0.10, 0.00, 0.90, 0.40), "j6": (0.25, 0.00, 0.75, 0.15)}


def fetch(url=None, timeout=10):
    with urllib.request.urlopen(url or camcal.CAMERA_URL, timeout=timeout) as r:
        return r.read()


def decode(data):
    import cv2
    img = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
    if img is None:
        raise ValueError("not a readable picture")
    return img


def make_upright(img, rotate=0):
    """Turn `img` clockwise by `rotate` degrees (0, 90, 180, 270). 0 leaves it alone (the service already
    rotates); use 90 on a landscape picture from an unrotated camera."""
    import cv2
    code = {0: None, 90: cv2.ROTATE_90_CLOCKWISE, 180: cv2.ROTATE_180, 270: cv2.ROTATE_90_COUNTERCLOCKWISE}
    if rotate not in code:
        raise ValueError("rotate must be 0, 90, 180 or 270")
    return img if code[rotate] is None else cv2.rotate(img, code[rotate])


def sharpness(img):
    """Variance of the Laplacian of the grey picture: higher is sharper; compare like with like."""
    import cv2
    g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) if img.ndim == 3 else img
    return float(cv2.Laplacian(g, cv2.CV_64F).var())


def smoke(img, dictionary="DICT_5X5_100", board=None):
    """Look for ArUco markers and the ChArUco board in `img`. Needs no calibration. Returns a dict:
    size, size_warning, sharpness, marker_ids, marker_corners (list of 4x2), board_corners (count)."""
    import cv2
    grey = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) if img.ndim == 3 else img
    det = cv2.aruco.ArucoDetector(camcal._dict(dictionary), cv2.aruco.DetectorParameters())
    corners, ids, _ = det.detectMarkers(grey)
    ids = [] if ids is None else [int(i) for i in ids.reshape(-1)]
    _, bids = camcal.detect_board(grey, board)
    size = (img.shape[1], img.shape[0])
    return {"size": size, "size_warning": camcal.size_warning(size), "sharpness": sharpness(grey),
            "marker_ids": ids, "marker_corners": [c.reshape(4, 2) for c in (corners or [])],
            "board_corners": int(len(bids))}


def annotate(img, result):
    """A copy of `img` with the detected markers outlined and numbered."""
    import cv2
    out = img.copy()
    for c, i in zip(result["marker_corners"], result["marker_ids"]):
        cv2.polylines(out, [c.astype(np.int32).reshape(-1, 1, 2)], True, (0, 255, 0), 3)
        cv2.putText(out, str(i), tuple(int(v) for v in c[0]), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 0, 255), 3)
    return out


def parse_crop(text):
    """'name=x0,y0,x1,y1' (fractions of the picture) -> (name, box)."""
    name, _, box = text.partition("=")
    v = tuple(float(x) for x in box.split(","))
    if not name or len(v) != 4 or not (0 <= v[0] < v[2] <= 1 and 0 <= v[1] < v[3] <= 1):
        raise ValueError("crop must be NAME=x0,y0,x1,y1 with 0 <= x0 < x1 <= 1 and 0 <= y0 < y1 <= 1: %r" % text)
    return name, v


def crop(img, box, zoom=3.0):
    """The part of `img` inside the fractional `box`, enlarged `zoom` times (Lanczos)."""
    import cv2
    h, w = img.shape[:2]
    x0, y0, x1, y1 = box
    part = img[int(round(y0 * h)):int(round(y1 * h)), int(round(x0 * w)):int(round(x1 * w))]
    if part.size == 0:
        raise ValueError("crop box is empty")
    return cv2.resize(part, None, fx=zoom, fy=zoom, interpolation=cv2.INTER_LANCZOS4)


def save_set(img, out_dir, stamp, crops=None, zoom=3.0, quality=95):
    """Write the upright picture and the enlarged crops into out_dir; returns the paths written."""
    import cv2
    os.makedirs(out_dir, exist_ok=True)
    params = [cv2.IMWRITE_JPEG_QUALITY, quality]
    written = []
    for name, im in [("full", img)] + [(n, crop(img, b, zoom)) for n, b in (crops or DEFAULT_CROPS).items()]:
        path = os.path.join(out_dir, "%s_%s.jpg" % (stamp, name))
        if not cv2.imwrite(path, im, params):
            raise OSError("could not write " + path)
        written.append(path)
    return written
