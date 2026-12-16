"""Unit tests for vision_core (no ROS needed): python3 -m pytest src/mec356_vision/test"""
import math
import sys
from pathlib import Path

import cv2
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))

from vision_core import (BoxDetector, CameraModel, Detection, FaceDetector,  # noqa: E402
                         annotate, bgr_to_image_fields, estimate_pose, find_face_cascade,
                         image_fields_to_bgr, iou, make_detector, non_max_suppression,
                         normalize_box_angle, parse_source)

DEMO = Path(__file__).resolve().parents[1] / 'media' / 'boxes_demo.mp4'


def scene(boxes, size=(480, 640)):
    """Plain desk with filled rotated rectangles: [(cx, cy, w, h, angle_deg)]."""
    img = np.full((*size, 3), (150, 170, 185), np.uint8)
    for cx, cy, w, h, a in boxes:
        pts = cv2.boxPoints(((cx, cy), (w, h), a)).astype(np.int32)
        cv2.fillConvexPoly(img, pts, (60, 110, 160), cv2.LINE_AA)
    return img


# ---- image conversion ------------------------------------------------------
@pytest.mark.parametrize('encoding', ['bgr8', 'rgb8', 'bgra8', 'rgba8'])
def test_color_roundtrip(encoding):
    rng = np.random.default_rng(1)
    bgr = rng.integers(0, 256, (7, 5, 3), dtype=np.uint8)
    conv = {'bgr8': None, 'rgb8': cv2.COLOR_BGR2RGB, 'bgra8': cv2.COLOR_BGR2BGRA,
            'rgba8': cv2.COLOR_BGR2RGBA}[encoding]
    raw = bgr if conv is None else cv2.cvtColor(bgr, conv)
    step = raw.shape[1] * raw.shape[2]
    out = image_fields_to_bgr(encoding, 7, 5, step, raw.tobytes())
    assert np.array_equal(out, bgr)


def test_padded_rows_and_mono():
    gray = np.arange(12, dtype=np.uint8).reshape(3, 4)
    padded = np.zeros((3, 8), np.uint8)
    padded[:, :4] = gray
    out = image_fields_to_bgr('mono8', 3, 4, 8, padded.tobytes())
    assert out.shape == (3, 4, 3) and np.array_equal(out[..., 1], gray)


def test_to_fields_roundtrip():
    bgr = np.random.default_rng(2).integers(0, 256, (6, 9, 3), dtype=np.uint8)
    f = bgr_to_image_fields(bgr)
    assert f['encoding'] == 'bgr8' and f['step'] == 27 and len(f['data']) == 6 * 27
    assert np.array_equal(image_fields_to_bgr('bgr8', f['height'], f['width'], f['step'],
                                              f['data']), bgr)


def test_bad_images_rejected():
    with pytest.raises(ValueError):
        image_fields_to_bgr('16UC1', 2, 2, 4, bytes(8))
    with pytest.raises(ValueError):
        image_fields_to_bgr('bgr8', 2, 2, 6, bytes(5))
    with pytest.raises(ValueError):
        bgr_to_image_fields(np.zeros((4, 4), np.uint8))


# ---- camera model and pose ---------------------------------------------------
def test_camera_from_fov():
    cam = CameraModel.from_fov(640, 480, 90.0)
    assert cam.fx == pytest.approx(320.0) and cam.cx == pytest.approx(319.5)
    assert CameraModel.from_k(cam.k()) == cam
    with pytest.raises(ValueError):
        CameraModel.from_fov(640, 480, 0.0)


def test_pose_centered_object_range():
    cam = CameraModel(500.0, 500.0, 320.0, 240.0)
    w = 100.0                                   # 0.15 m face 100 px wide -> 0.75 m
    det = Detection(320 - w / 2, 240 - w / 2, w, w)
    (x, y, z), q = estimate_pose(det, cam, 0.15)
    assert z == pytest.approx(0.75) and x == pytest.approx(0) and y == pytest.approx(0)
    assert q == (0.0, 0.0, 0.0, 1.0)


def test_pose_offset_and_rotation():
    cam = CameraModel(500.0, 500.0, 320.0, 240.0)
    det = Detection(420, 140, 50, 50, angle=math.pi / 2)   # centre (445, 165)
    (x, y, z), q = estimate_pose(det, cam, 0.10)
    assert z == pytest.approx(1.0)
    assert x == pytest.approx(0.25) and y == pytest.approx(-0.15)   # right and up
    assert q[2] == pytest.approx(math.sin(math.pi / 4)) and q[3] == pytest.approx(math.cos(math.pi / 4))


def test_pose_uses_rotated_side_for_boxes():
    cam = CameraModel(500.0, 500.0, 320.0, 240.0)
    corners = cv2.boxPoints(((320, 240), (100, 60), 45)).astype(np.float32)
    det = Detection(0, 0, 113, 113, corners=corners)   # axis-aligned bbox is wider
    (_, _, z), _ = estimate_pose(det, cam, 0.10)
    assert z == pytest.approx(0.5, rel=1e-3)


# ---- helpers ---------------------------------------------------------------------
def test_iou_and_nms():
    a, b, c = Detection(0, 0, 10, 10), Detection(5, 0, 10, 10, score=2), Detection(50, 50, 5, 5)
    assert iou(a, a) == pytest.approx(1.0) and iou(a, c) == 0.0
    assert iou(a, b) == pytest.approx(50 / 150)
    kept = non_max_suppression([a, Detection(1, 1, 10, 10), c], thresh=0.4)
    assert len(kept) == 2
    big, nested = Detection(0, 0, 100, 100, score=1), Detection(60, 60, 30, 30, score=5)
    assert non_max_suppression([big, nested]) == [nested]      # IoU 0.09 but nested


def test_angle_normalisation():
    assert normalize_box_angle(0, 100, 50) == pytest.approx(0)
    assert normalize_box_angle(0, 50, 100) == pytest.approx(math.pi / 2)
    for a in range(-180, 181, 15):
        v = normalize_box_angle(a, 80, 40)
        assert -math.pi / 2 < v <= math.pi / 2 + 1e-9


def test_parse_source():
    assert parse_source('0') == 0 and parse_source(' 2 ') == 2
    assert parse_source('face.mp4') == 'face.mp4'
    assert parse_source('http://host:8080/stream.mjpg') == 'http://host:8080/stream.mjpg'


def test_make_detector():
    assert isinstance(make_detector('box'), BoxDetector)
    assert isinstance(make_detector('Face'), FaceDetector)
    with pytest.raises(ValueError):
        make_detector('cat')


# ---- detectors ---------------------------------------------------------------------
def test_box_detector_finds_each_box():
    truth = [(150, 140, 120, 80, 0), (450, 150, 90, 90, 30), (320, 360, 140, 70, -20)]
    dets = BoxDetector().detect(scene(truth))
    assert len(dets) == 3
    for cx, cy, *_ in truth:
        assert any(abs(d.center[0] - cx) < 6 and abs(d.center[1] - cy) < 6 for d in dets)


def test_box_detector_rejects_non_boxes():
    img = scene([])
    cv2.circle(img, (200, 200), 60, (60, 60, 160), -1, cv2.LINE_AA)
    tri = np.array([[400, 100], [520, 300], [300, 300]], np.int32)
    cv2.fillConvexPoly(img, tri, (40, 40, 40), cv2.LINE_AA)
    cv2.rectangle(img, (40, 420), (600, 426), (0, 0, 0), -1)       # thin line
    assert BoxDetector().detect(img) == []


def test_box_angle_reported():
    dets = BoxDetector().detect(scene([(320, 240, 160, 80, 25)]))
    assert len(dets) == 1
    assert math.degrees(dets[0].angle) == pytest.approx(25, abs=3)


def test_face_cascade_loads_and_ignores_boxes():
    assert Path(find_face_cascade()).is_file()
    det = FaceDetector()
    assert det.detect(scene([(320, 240, 160, 80, 0)])) == []
    assert det.detect(np.zeros((240, 320, 3), np.uint8)) == []


def test_demo_video_detections():
    cap = cv2.VideoCapture(str(DEMO))
    assert cap.isOpened(), f'missing {DEMO}'
    det, counts = BoxDetector(), []
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        counts.append(len(det.detect(frame)))
    assert len(counts) == 360
    assert min(counts) >= 2 and max(counts) <= 3      # two boxes always, the third once inside


def test_annotate_draws_without_changing_input():
    img = scene([(320, 240, 160, 80, 0)])
    before = img.copy()
    dets = BoxDetector().detect(img)
    out = annotate(img, dets, 'box', [(0.0, 0.0, 0.5)], 'x')
    assert np.array_equal(img, before) and out.shape == img.shape
    assert not np.array_equal(out, img)
