import cv2
import numpy as np
import pytest

from a465 import camcal, vision

BOARD = dict(camcal.DEFAULT_BOARD)


def scene(w=1080, h=1920):
    """A white portrait frame with ArUco id 90 and id 60 on it, plus the ChArUco board."""
    img = np.full((h, w), 255, np.uint8)
    for mid, (x, y) in ((90, (700, 200)), (60, (100, 1500))):
        m = cv2.aruco.generateImageMarker(camcal._dict("DICT_5X5_100"), mid, 200)
        img[y:y + 200, x:x + 200] = m
    b = camcal.make_board(BOARD).generateImage((420, 540), marginSize=0, borderBits=1)
    img[600:1140, 100:520] = b
    return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)


def test_smoke_finds_markers_and_board_and_size():
    r = vision.smoke(scene())
    assert 90 in r["marker_ids"] and 60 in r["marker_ids"]
    assert r["board_corners"] >= 12
    assert r["size"] == (1080, 1920) and r["size_warning"] is None
    assert r["sharpness"] > 0


def test_smoke_warns_on_landscape_and_finds_nothing_in_blank():
    r = vision.smoke(np.full((1080, 1920, 3), 128, np.uint8))
    assert "landscape" in r["size_warning"]
    assert r["marker_ids"] == [] and r["board_corners"] == 0


def test_smoke_survives_a_jpeg_round_trip():
    ok, buf = cv2.imencode(".jpg", scene(), [cv2.IMWRITE_JPEG_QUALITY, 80])
    r = vision.smoke(vision.decode(buf.tobytes()))
    assert 90 in r["marker_ids"]


def test_make_upright_is_clockwise():
    img = np.zeros((1080, 1920, 3), np.uint8)
    img[:, -100:] = 255                       # right edge bright (the arm base side, in the old landscape picture)
    up = vision.make_upright(img, 90)
    assert up.shape[:2] == (1920, 1080)
    assert up[-100:].mean() == 255 and up[:100].mean() == 0      # right edge became the bottom
    assert vision.make_upright(img, 0) is img
    with pytest.raises(ValueError):
        vision.make_upright(img, 45)


def test_crop_and_zoom():
    img = scene()
    c = vision.crop(img, (0.5, 0.0, 1.0, 0.25), zoom=2.0)
    assert c.shape[:2] == (960, 1080)
    with pytest.raises(ValueError):
        vision.crop(img, (0.5, 0.5, 0.5, 0.5))


def test_parse_crop():
    assert vision.parse_crop("wrist=0.1,0,0.9,0.4") == ("wrist", (0.1, 0.0, 0.9, 0.4))
    for bad in ("wrist=0.9,0,0.1,0.4", "x=1,2,3", "=0,0,1,1", "a=0,0,1.5,1"):
        with pytest.raises(ValueError):
            vision.parse_crop(bad)


def test_save_set(tmp_path):
    paths = vision.save_set(scene(), str(tmp_path / "o"), "T", zoom=2.0)
    assert [p.rsplit("_", 1)[1] for p in paths] == ["full.jpg", "wrist.jpg", "j6.jpg"]
    assert cv2.imread(paths[0]).shape[:2] == (1920, 1080)
    assert cv2.imread(paths[2]).shape[:2] == (576, 1080)
