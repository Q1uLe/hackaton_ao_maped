"""ROS-free ArUco logic: detector wrapper, shape checks, preprocessing, confirmation.

Works with OpenCV 4.5.x (cv2.aruco.detectMarkers) and >= 4.7 (ArucoDetector).
"""
import collections
import math

import cv2
import numpy as np

Detection = collections.namedtuple('Detection', 'id corners side_px')


def dictionary_names():
    return sorted(n for n in dir(cv2.aruco) if n.startswith('DICT_'))


def get_dictionary(name):
    if not hasattr(cv2.aruco, name):
        raise ValueError('unknown ArUco dictionary %r' % name)
    value = getattr(cv2.aruco, name)
    if hasattr(cv2.aruco, 'getPredefinedDictionary'):
        return cv2.aruco.getPredefinedDictionary(value)
    return cv2.aruco.Dictionary_get(value)


def make_detector_params(error_correction_rate=0.2, min_perimeter_rate=0.02,
                         refine=True):
    create = getattr(cv2.aruco, 'DetectorParameters_create', None)
    p = create() if create else cv2.aruco.DetectorParameters()
    p.errorCorrectionRate = float(error_correction_rate)
    p.minMarkerPerimeterRate = float(min_perimeter_rate)
    if refine:
        p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    return p


def side_lengths(quad):
    q = np.asarray(quad, dtype=np.float64).reshape(4, 2)
    return [float(np.linalg.norm(q[i] - q[(i + 1) % 4])) for i in range(4)]


class MarkerDetector:
    """Detect markers and drop shapes that cannot be a real wall marker."""

    def __init__(self, dictionary='DICT_4X4_50', error_correction_rate=0.2,
                 min_perimeter_rate=0.02, refine=True, min_side_px=20.0,
                 min_side_ratio=0.3, border_margin_px=2.0, allowed_ids=()):
        self.dictionary = get_dictionary(dictionary)
        self.params = make_detector_params(
            error_correction_rate, min_perimeter_rate, refine)
        self.min_side_px = float(min_side_px)
        self.min_side_ratio = float(min_side_ratio)
        self.border_margin_px = float(border_margin_px)
        self.allowed_ids = set(int(i) for i in allowed_ids if int(i) >= 0)
        self._new_api = hasattr(cv2.aruco, 'ArucoDetector')
        if self._new_api:
            self._det = cv2.aruco.ArucoDetector(self.dictionary, self.params)

    def detect_raw(self, gray):
        if self._new_api:
            corners, ids, _ = self._det.detectMarkers(gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(
                gray, self.dictionary, parameters=self.params)
        if ids is None or len(ids) == 0:
            return []
        return [(int(i), np.asarray(c, dtype=np.float32).reshape(4, 2))
                for i, c in zip(ids.flatten(), corners)]

    def sane(self, quad, shape):
        sides = side_lengths(quad)
        smin, smax = min(sides), max(sides)
        if smin < self.min_side_px or smin / max(smax, 1e-6) < self.min_side_ratio:
            return False
        if not cv2.isContourConvex(np.round(quad).astype(np.int32).reshape(-1, 1, 2)):
            return False
        h, w = shape[:2]
        m = self.border_margin_px
        if (quad[:, 0].min() < m or quad[:, 1].min() < m
                or quad[:, 0].max() > w - 1 - m or quad[:, 1].max() > h - 1 - m):
            return False
        return True

    def detect(self, gray):
        out = []
        for mid, quad in self.detect_raw(gray):
            if self.allowed_ids and mid not in self.allowed_ids:
                continue
            if not self.sane(quad, gray.shape):
                continue
            out.append(Detection(mid, quad, min(side_lengths(quad))))
        return out


class Preprocessor:
    """Optional per-camera crop (fractions x0,y0,x1,y1), rotation, scale, CLAHE."""

    def __init__(self, crop=(0.0, 0.0, 1.0, 1.0), rotate=0, scale=1.0, clahe=False):
        self.crop = tuple(float(v) for v in crop)
        self.rotate = int(rotate) % 360
        self.scale = float(scale)
        self.clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8)) if clahe else None

    def __call__(self, gray):
        x0, y0, x1, y1 = self.crop
        if (x0, y0, x1, y1) != (0.0, 0.0, 1.0, 1.0):
            h, w = gray.shape[:2]
            gray = gray[int(y0 * h):max(int(y1 * h), int(y0 * h) + 1),
                        int(x0 * w):max(int(x1 * w), int(x0 * w) + 1)]
        if self.rotate == 90:
            gray = cv2.rotate(gray, cv2.ROTATE_90_CLOCKWISE)
        elif self.rotate == 180:
            gray = cv2.rotate(gray, cv2.ROTATE_180)
        elif self.rotate == 270:
            gray = cv2.rotate(gray, cv2.ROTATE_90_COUNTERCLOCKWISE)
        if self.scale != 1.0:
            interp = cv2.INTER_AREA if self.scale < 1.0 else cv2.INTER_LINEAR
            gray = cv2.resize(gray, None, fx=self.scale, fy=self.scale, interpolation=interp)
        if self.clahe is not None:
            gray = self.clahe.apply(gray)
        return np.ascontiguousarray(gray)


_REDUCED = {1: cv2.IMREAD_GRAYSCALE,
            2: cv2.IMREAD_REDUCED_GRAYSCALE_2,
            4: cv2.IMREAD_REDUCED_GRAYSCALE_4,
            8: cv2.IMREAD_REDUCED_GRAYSCALE_8}


def decode_gray(data, reduce=1):
    """Decode JPEG bytes to grayscale; reduce in {1,2,4,8} uses libjpeg scaling."""
    buf = np.frombuffer(data, dtype=np.uint8)
    return cv2.imdecode(buf, _REDUCED.get(int(reduce), cv2.IMREAD_GRAYSCALE))


class Confirmer:
    """An id is confirmed after >= frames detections within window_s seconds.

    One detection per id per processed frame (the caller passes each frame once).
    """

    def __init__(self, frames=3, window_s=3.0):
        self.frames = int(frames)
        self.window_s = float(window_s)
        self._hits = collections.defaultdict(collections.deque)
        self.confirmed = {}

    def reset(self):
        self._hits.clear()
        self.confirmed.clear()

    def update(self, t, camera, dets):
        """dets: iterable of Detection. Returns list of (id, info) newly confirmed."""
        new = []
        for d in dets:
            if d.id in self.confirmed:
                self.confirmed[d.id]['seen'] += 1
                continue
            q = self._hits[d.id]
            q.append((t, camera, d.side_px))
            while q and t - q[0][0] > self.window_s:
                q.popleft()
            if len(q) >= self.frames:
                info = {'camera': camera, 'side_px': round(float(d.side_px), 1),
                        'mono_t': t, 'seen': len(q)}
                self.confirmed[d.id] = info
                del self._hits[d.id]
                new.append((d.id, info))
        return new

    def ids(self):
        return sorted(self.confirmed)


def annotate(gray, dets, confirmed_ids, camera, width=480):
    """Return a small BGR image with detections drawn."""
    h, w = gray.shape[:2]
    k = min(1.0, float(width) / w)
    small = cv2.resize(gray, None, fx=k, fy=k, interpolation=cv2.INTER_AREA) if k < 1.0 else gray
    img = cv2.cvtColor(small, cv2.COLOR_GRAY2BGR)
    for d in dets:
        pts = (d.corners * k).astype(np.int32).reshape(-1, 1, 2)
        color = (0, 255, 0) if d.id in confirmed_ids else (0, 200, 255)
        cv2.polylines(img, [pts], True, color, 2)
        cv2.putText(img, '%d' % d.id, tuple(pts[0, 0]), cv2.FONT_HERSHEY_SIMPLEX,
                    0.7, color, 2)
    cv2.putText(img, '%s ids=%s' % (camera, sorted(confirmed_ids)), (4, 16),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
    return img


def rms(values):
    return math.sqrt(sum(v * v for v in values) / max(len(values), 1))
