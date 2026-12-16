"""Image conversion, face/box detection and pose estimation for MEC356 Lab 4.

Pure Python (OpenCV + NumPy only, no ROS imports) so it can be unit tested
without a ROS installation. The ROS nodes in this folder are thin wrappers
around these functions.

Conventions
-----------
* Images are OpenCV BGR ``uint8`` arrays of shape (h, w, 3).
* A detection box is (x, y, w, h) in pixels; (x, y) is the top-left corner.
* Poses are in the camera optical frame: x right, y down, z forward (metres),
  as in REP 103 ``*_optical_frame``.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Iterable, Sequence

import cv2
import numpy as np

# Average adult face width (bizygomatic breadth) used for face distance.
FACE_WIDTH_M = 0.15
# Default edge length of the boxes we look for (a small parcel / cube).
BOX_WIDTH_M = 0.10

SUPPORTED_ENCODINGS = ('bgr8', 'rgb8', 'mono8', 'bgra8', 'rgba8')


# --------------------------------------------------------------------------
# sensor_msgs/Image <-> NumPy, without cv_bridge
# --------------------------------------------------------------------------
def image_fields_to_bgr(encoding: str, height: int, width: int, step: int,
                        data: bytes | bytearray | Sequence[int]) -> np.ndarray:
    """Convert the fields of a sensor_msgs/Image to a BGR array.

    Raises ValueError for encodings this lab does not need (e.g. 16-bit depth).
    """
    channels = {'bgr8': 3, 'rgb8': 3, 'mono8': 1, 'bgra8': 4, 'rgba8': 4}
    if encoding not in channels:
        raise ValueError(f'unsupported image encoding {encoding!r}; '
                         f'expected one of {SUPPORTED_ENCODINGS}')
    ch = channels[encoding]
    if step < width * ch:
        raise ValueError(f'step {step} is smaller than width*channels {width * ch}')
    buf = np.frombuffer(bytes(data), dtype=np.uint8)
    if buf.size < step * height:
        raise ValueError(f'image data has {buf.size} bytes, expected {step * height}')
    rows = buf[:step * height].reshape(height, step)[:, :width * ch]
    img = rows.reshape(height, width, ch) if ch > 1 else rows.reshape(height, width)
    if encoding == 'bgr8':
        return img.copy()
    if encoding == 'rgb8':
        return cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    if encoding == 'mono8':
        return cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    if encoding == 'bgra8':
        return cv2.cvtColor(img, cv2.COLOR_BGRA2BGR)
    return cv2.cvtColor(img, cv2.COLOR_RGBA2BGR)


def bgr_to_image_fields(bgr: np.ndarray) -> dict:
    """Fields for a bgr8 sensor_msgs/Image built from a BGR array."""
    if bgr.ndim != 3 or bgr.shape[2] != 3 or bgr.dtype != np.uint8:
        raise ValueError(f'expected uint8 BGR image, got {bgr.dtype} {bgr.shape}')
    bgr = np.ascontiguousarray(bgr)
    h, w = bgr.shape[:2]
    return {'height': h, 'width': w, 'encoding': 'bgr8', 'is_bigendian': 0,
            'step': w * 3, 'data': bgr.tobytes()}


# --------------------------------------------------------------------------
# Camera model
# --------------------------------------------------------------------------
@dataclass(frozen=True)
class CameraModel:
    """Pinhole intrinsics (no distortion)."""
    fx: float
    fy: float
    cx: float
    cy: float

    @classmethod
    def from_fov(cls, width: int, height: int, hfov_deg: float) -> 'CameraModel':
        if not 1.0 < hfov_deg < 179.0:
            raise ValueError(f'horizontal FOV must be in (1, 179) deg, got {hfov_deg}')
        f = (width / 2.0) / math.tan(math.radians(hfov_deg) / 2.0)
        return cls(f, f, (width - 1) / 2.0, (height - 1) / 2.0)

    @classmethod
    def from_k(cls, k: Sequence[float]) -> 'CameraModel':
        """From the row-major 3x3 K of sensor_msgs/CameraInfo."""
        if len(k) != 9 or k[0] <= 0 or k[4] <= 0:
            raise ValueError('invalid camera matrix K')
        return cls(float(k[0]), float(k[4]), float(k[2]), float(k[5]))

    def k(self) -> list[float]:
        return [self.fx, 0.0, self.cx, 0.0, self.fy, self.cy, 0.0, 0.0, 1.0]


# --------------------------------------------------------------------------
# Detections
# --------------------------------------------------------------------------
@dataclass
class Detection:
    x: float
    y: float
    w: float
    h: float
    angle: float = 0.0            # in-image rotation (rad), boxes only
    corners: np.ndarray | None = field(default=None, repr=False)  # 4x2, boxes only
    score: float = 1.0

    @property
    def center(self) -> tuple[float, float]:
        return self.x + self.w / 2.0, self.y + self.h / 2.0

    @property
    def area(self) -> float:
        return self.w * self.h


def iou(a: Detection, b: Detection) -> float:
    x1, y1 = max(a.x, b.x), max(a.y, b.y)
    x2, y2 = min(a.x + a.w, b.x + b.w), min(a.y + a.h, b.y + b.h)
    inter = max(0.0, x2 - x1) * max(0.0, y2 - y1)
    union = a.area + b.area - inter
    return inter / union if union > 0 else 0.0


def non_max_suppression(dets: Iterable[Detection], thresh: float = 0.4,
                        contain_thresh: float = 0.7) -> list[Detection]:
    """Keep the higher-scoring (then larger) box of every overlapping pair.

    A pair overlaps when IoU >= thresh, or when most of the smaller box
    (>= contain_thresh) lies inside the other one.
    """
    def clash(a: Detection, b: Detection) -> bool:
        if iou(a, b) >= thresh:
            return True
        x1, y1 = max(a.x, b.x), max(a.y, b.y)
        x2, y2 = min(a.x + a.w, b.x + b.w), min(a.y + a.h, b.y + b.h)
        inter = max(0.0, x2 - x1) * max(0.0, y2 - y1)
        smaller = min(a.area, b.area)
        return smaller > 0 and inter / smaller >= contain_thresh

    kept: list[Detection] = []
    for d in sorted(dets, key=lambda d: (d.score, d.area), reverse=True):
        if not any(clash(d, k) for k in kept):
            kept.append(d)
    return kept


def find_face_cascade(explicit: str = '') -> str:
    """Locate haarcascade_frontalface_default.xml.

    Order: explicit path, the copy shipped in this package's models/ folder,
    the pip opencv-python data folder, Ubuntu's opencv-data folder.
    """
    name = 'haarcascade_frontalface_default.xml'
    here = Path(__file__).resolve().parent
    candidates = [Path(explicit)] if explicit else []
    candidates += [here.parent / 'models' / name,                    # source tree
                   here.parent.parent / 'share' / 'mec356_vision' / 'models' / name]  # install
    data = getattr(cv2, 'data', None)
    if data is not None:
        candidates.append(Path(data.haarcascades) / name)
    candidates += [Path('/usr/share/opencv4/haarcascades') / name,
                   Path('/usr/share/opencv/haarcascades') / name]
    for c in candidates:
        if c.is_file():
            return str(c)
    raise FileNotFoundError(f'{name} not found; tried: ' + ', '.join(map(str, candidates)))


class FaceDetector:
    """OpenCV Haar cascade frontal face detector (Viola-Jones)."""

    def __init__(self, cascade_path: str = '', scale_factor: float = 1.1,
                 min_neighbors: int = 8, min_size_px: int = 40):
        path = find_face_cascade(cascade_path)
        self.cascade = cv2.CascadeClassifier(path)
        if self.cascade.empty():
            raise RuntimeError(f'failed to load cascade {path}')
        self.path = path
        self.scale_factor = scale_factor
        self.min_neighbors = min_neighbors
        self.min_size = (min_size_px, min_size_px)

    def detect(self, bgr: np.ndarray) -> list[Detection]:
        gray = cv2.equalizeHist(cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY))
        rects, _, weights = self.cascade.detectMultiScale3(
            gray, scaleFactor=self.scale_factor, minNeighbors=self.min_neighbors,
            minSize=self.min_size, outputRejectLevels=True)
        dets = [Detection(float(x), float(y), float(w), float(h), score=float(s))
                for (x, y, w, h), s in zip(rects, np.ravel(weights))]
        return non_max_suppression(dets)


class BoxDetector:
    """Classical box detector: closed quadrilateral contours.

    gray -> blur -> Canny -> close gaps -> external contours -> keep contours
    whose polygon approximation has 4 convex corners, that fill most of their
    minimum-area rectangle, and whose size and aspect ratio are plausible.
    Works for boxes that contrast with the background (cardboard on a desk).
    """

    def __init__(self, min_area_frac: float = 0.004, max_area_frac: float = 0.6,
                 max_aspect: float = 4.0, min_fill: float = 0.80,
                 canny_low: int = 40, canny_high: int = 120):
        self.min_area_frac = min_area_frac
        self.max_area_frac = max_area_frac
        self.max_aspect = max_aspect
        self.min_fill = min_fill
        self.canny = (canny_low, canny_high)
        self._kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))

    def detect(self, bgr: np.ndarray) -> list[Detection]:
        h, w = bgr.shape[:2]
        img_area = float(h * w)
        gray = cv2.GaussianBlur(cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY), (5, 5), 0)
        edges = cv2.Canny(gray, *self.canny)
        edges = cv2.morphologyEx(edges, cv2.MORPH_CLOSE, self._kernel, iterations=2)
        contours, _ = cv2.findContours(edges, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        dets = []
        for c in contours:
            area = cv2.contourArea(c)
            if not self.min_area_frac * img_area <= area <= self.max_area_frac * img_area:
                continue
            approx = cv2.approxPolyDP(c, 0.04 * cv2.arcLength(c, True), True)
            if len(approx) != 4 or not cv2.isContourConvex(approx):
                continue
            (rcx, rcy), (rw, rh), rang = cv2.minAreaRect(c)
            if min(rw, rh) < 1 or max(rw, rh) / min(rw, rh) > self.max_aspect:
                continue
            fill = area / (rw * rh)
            if fill < self.min_fill:
                continue
            bx, by, bw, bh = cv2.boundingRect(approx)
            corners = cv2.boxPoints(((rcx, rcy), (rw, rh), rang)).astype(np.float32)
            dets.append(Detection(float(bx), float(by), float(bw), float(bh),
                                  angle=normalize_box_angle(rang, rw, rh),
                                  corners=corners, score=float(fill)))
        return non_max_suppression(dets)


def normalize_box_angle(angle_deg: float, rw: float, rh: float) -> float:
    """minAreaRect angle -> rotation of the box's long side from image x, in
    (-pi/2, pi/2]. Positive turns clockwise on screen (towards +y)."""
    a = angle_deg if rw >= rh else angle_deg + 90.0
    a = (a + 90.0) % 180.0 - 90.0
    if a <= -90.0:
        a += 180.0
    return math.radians(a)


def make_detector(mode: str, **kw):
    mode = mode.lower().strip()
    if mode == 'face':
        return FaceDetector(**kw)
    if mode == 'box':
        return BoxDetector(**kw)
    raise ValueError(f"mode must be 'face' or 'box', got {mode!r}")


# --------------------------------------------------------------------------
# Pose estimation (bonus)
# --------------------------------------------------------------------------
def estimate_pose(det: Detection, cam: CameraModel, real_width_m: float):
    """Pinhole range from the known object width.

    For a box, the apparent width is the long side of its rotated rectangle,
    so the range does not change as the box spins in the image.

    Returns (position (x, y, z), quaternion (x, y, z, w)) in the optical frame.
    """
    if real_width_m <= 0:
        raise ValueError('real_width_m must be positive')
    if det.corners is not None:
        e = np.linalg.norm(np.diff(np.vstack([det.corners, det.corners[:1]]), axis=0), axis=1)
        width_px = float(max(e))
    else:
        width_px = det.w
    if width_px <= 0:
        raise ValueError('detection has zero width')
    z = cam.fx * real_width_m / width_px
    u, v = det.center
    x = (u - cam.cx) * z / cam.fx
    y = (v - cam.cy) * z / cam.fy
    half = det.angle / 2.0
    return (x, y, z), (0.0, 0.0, math.sin(half), math.cos(half))


# --------------------------------------------------------------------------
# Drawing
# --------------------------------------------------------------------------
COLORS = {'face': (60, 220, 60), 'box': (0, 165, 255)}


def annotate(bgr: np.ndarray, dets: Sequence[Detection], mode: str,
             positions: Sequence[tuple[float, float, float]] | None = None,
             info: str = '') -> np.ndarray:
    """Copy of the image with boxes, labels and a status line drawn on it."""
    out = bgr.copy()
    color = COLORS.get(mode, (255, 255, 0))
    h = out.shape[0]
    thick = max(2, h // 240)
    font_scale = max(0.5, h / 900.0)
    for i, d in enumerate(dets):
        p1 = (int(round(d.x)), int(round(d.y)))
        p2 = (int(round(d.x + d.w)), int(round(d.y + d.h)))
        cv2.rectangle(out, p1, p2, color, thick)
        if d.corners is not None:
            cv2.polylines(out, [np.round(d.corners).astype(np.int32)], True, (255, 0, 255), 1,
                          cv2.LINE_AA)
        label = f'{mode} {i}'
        if positions is not None and i < len(positions):
            label += f'  z={positions[i][2]:.2f} m'
        (tw, th), base = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, font_scale, 1)
        ty = p1[1] - 4 if p1[1] - th - 6 > 0 else p2[1] + th + 4
        cv2.rectangle(out, (p1[0], ty - th - base), (p1[0] + tw + 4, ty + base), color, -1)
        cv2.putText(out, label, (p1[0] + 2, ty), cv2.FONT_HERSHEY_SIMPLEX, font_scale,
                    (0, 0, 0), 1, cv2.LINE_AA)
    plural = '' if len(dets) == 1 else ('es' if mode == 'box' else 's')
    status = f'{len(dets)} {mode}{plural} detected'
    if info:
        status += f'   {info}'
    (sw, sh), sb = cv2.getTextSize(status, cv2.FONT_HERSHEY_SIMPLEX, font_scale, 1)
    bar = out[h - sh - sb - 12:, :]
    bar[:] = (bar * 0.35).astype(np.uint8)          # darken a strip for contrast
    cv2.putText(out, status, (8, h - sb - 5), cv2.FONT_HERSHEY_SIMPLEX, font_scale,
                (255, 255, 255), 1, cv2.LINE_AA)
    return out


# --------------------------------------------------------------------------
# Video sources
# --------------------------------------------------------------------------
def parse_source(source: str):
    """'0' / '1' -> camera index (int); anything else (file path, URL) -> str."""
    s = str(source).strip()
    return int(s) if s.isdigit() else s
