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
                         refine=True, poly_accuracy=None):
    create = getattr(cv2.aruco, 'DetectorParameters_create', None)
    p = create() if create else cv2.aruco.DetectorParameters()
    p.errorCorrectionRate = float(error_correction_rate)
    p.minMarkerPerimeterRate = float(min_perimeter_rate)
    if refine:
        p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    if poly_accuracy:
        p.polygonalApproxAccuracyRate = float(poly_accuracy)  # OpenCV default 0.03
    return p


def side_lengths(quad):
    q = np.asarray(quad, dtype=np.float64).reshape(4, 2)
    return [float(np.linalg.norm(q[i] - q[(i + 1) % 4])) for i in range(4)]


class MarkerDetector:
    """Detect markers and drop shapes that cannot be a real wall marker."""

    def __init__(self, dictionary='DICT_4X4_50', error_correction_rate=0.2,
                 min_perimeter_rate=0.02, refine=True, min_side_px=20.0,
                 min_side_ratio=0.3, border_margin_px=2.0, allowed_ids=(),
                 poly_accuracy=None):
        self.dictionary = get_dictionary(dictionary)
        self.params = make_detector_params(
            error_correction_rate, min_perimeter_rate, refine, poly_accuracy)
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

    def reject_reason(self, quad, shape):
        """None if the quad passes all guards, else the name of the first guard that fails."""
        sides = side_lengths(quad)
        smin, smax = min(sides), max(sides)
        if smin < self.min_side_px:
            return 'size'
        if smin / max(smax, 1e-6) < self.min_side_ratio:
            return 'ratio'
        if not cv2.isContourConvex(np.round(quad).astype(np.int32).reshape(-1, 1, 2)):
            return 'nonconvex'
        h, w = shape[:2]
        m = self.border_margin_px
        if (quad[:, 0].min() < m or quad[:, 1].min() < m
                or quad[:, 0].max() > w - 1 - m or quad[:, 1].max() > h - 1 - m):
            return 'border'
        return None

    def sane(self, quad, shape):
        return self.reject_reason(quad, shape) is None

    def detect_ex(self, gray):
        """Returns (accepted Detections, rejected [(id, reason, side_px)])."""
        ok, bad = [], []
        for mid, quad in self.detect_raw(gray):
            side = min(side_lengths(quad))
            if self.allowed_ids and mid not in self.allowed_ids:
                bad.append((mid, 'not_allowed', side))
                continue
            why = self.reject_reason(quad, gray.shape)
            if why:
                bad.append((mid, why, side))
            else:
                ok.append(Detection(mid, quad, side))
        return ok, bad

    def detect(self, gray):
        return self.detect_ex(gray)[0]


class Undistorter:
    """Fisheye / standard lens undistortion with maps computed once per frame size.

    Calibration YAML (own format or ROS camera_info style):
      model: fisheye            # fisheye (equidistant, 4 coeffs) | plumb_bob (standard, 4/5/8 coeffs)
      image_size: [464, 400]    # width, height the intrinsics belong to
      K: [fx, 0, cx, 0, fy, cy, 0, 0, 1]
      D: [k1, k2, k3, k4]
      balance: 0.0              # fisheye: 0 = crop to valid pixels, 1 = keep whole FOV
      fov_scale: 1.0            # fisheye: >1 zooms out
      alpha: 0.0                # standard: 0 = crop, 1 = keep all pixels
    If the frame size differs from image_size, K is scaled accordingly.
    """

    def __init__(self, model, K, D, calib_size, balance=0.0, fov_scale=1.0, alpha=0.0,
                 out_scale=1.0, guess_hfov_deg=0.0):
        self.guess_hfov_deg = float(guess_hfov_deg)
        self.model = model
        self.K = np.asarray(K, np.float64).reshape(3, 3)
        self.D = np.asarray(D, np.float64).reshape(-1)
        self.calib_size = tuple(calib_size) if calib_size else None
        self.balance, self.fov_scale, self.alpha = balance, fov_scale, alpha
        self.out_scale = float(out_scale)
        self._maps = {}

    @classmethod
    def from_file(cls, path):
        import yaml
        with open(path) as f:
            c = yaml.safe_load(f)
        return cls.from_dict(c)

    @classmethod
    def from_dict(cls, c):
        model = str(c.get('model', c.get('distortion_model', 'plumb_bob'))).lower()
        model = 'fisheye' if model in ('fisheye', 'equidistant', 'kannala_brandt') else 'standard'
        K = c.get('K', c.get('camera_matrix'))
        if isinstance(K, dict):
            K = K['data']
        D = c.get('D', c.get('distortion_coefficients', [0, 0, 0, 0]))
        if isinstance(D, dict):
            D = D['data']
        size = c.get('image_size')
        if size is None and 'image_width' in c:
            size = [c['image_width'], c['image_height']]
        if K is None or size is None:
            raise ValueError('calibration needs K (camera_matrix) and image_size')
        if model == 'fisheye':
            D = list(D)[:4]
        return cls(model, K, D, size, float(c.get('balance', 0.0)),
                   float(c.get('fov_scale', 1.0)), float(c.get('alpha', 0.0)),
                   float(c.get('out_scale', 1.0)))

    @classmethod
    def guess_fisheye(cls, hfov_deg, size=None, balance=1.0, out_scale=1.0):
        """No calibration: assume an ideal equidistant fisheye with this horizontal FOV."""
        return cls('fisheye', np.eye(3), [0, 0, 0, 0], None, balance=balance,
                   out_scale=out_scale, guess_hfov_deg=hfov_deg)

    def _build(self, w, h):
        K = self.K.copy()
        if self.guess_hfov_deg > 0:
            f = (w / 2.0) / math.radians(self.guess_hfov_deg / 2.0)
            K = np.array([[f, 0, w / 2.0], [0, f, h / 2.0], [0, 0, 1.0]])
        elif self.calib_size and (w, h) != self.calib_size:
            K[0, :] *= w / float(self.calib_size[0])
            K[1, :] *= h / float(self.calib_size[1])
        ow, oh = int(round(w * self.out_scale)), int(round(h * self.out_scale))
        if self.model == 'fisheye':
            Kn = cv2.fisheye.estimateNewCameraMatrixForUndistortRectify(
                K, self.D, (w, h), np.eye(3), balance=self.balance, new_size=(ow, oh),
                fov_scale=self.fov_scale)
            return cv2.fisheye.initUndistortRectifyMap(
                K, self.D, np.eye(3), Kn, (ow, oh), cv2.CV_16SC2)
        Kn, _ = cv2.getOptimalNewCameraMatrix(K, self.D, (w, h), self.alpha, (ow, oh))
        return cv2.initUndistortRectifyMap(K, self.D, None, Kn, (ow, oh), cv2.CV_16SC2)

    def __call__(self, gray):
        h, w = gray.shape[:2]
        maps = self._maps.get((w, h))
        if maps is None:
            maps = self._maps[(w, h)] = self._build(w, h)
        return cv2.remap(gray, maps[0], maps[1], cv2.INTER_LINEAR)


class Preprocessor:
    """Optional per-camera crop (fractions x0,y0,x1,y1), rotation, scale, CLAHE."""

    def __init__(self, crop=(0.0, 0.0, 1.0, 1.0), rotate=0, scale=1.0, clahe=False,
                 undistort=None):
        self.undistort = undistort
        self.crop = tuple(float(v) for v in crop)
        self.rotate = int(rotate) % 360
        self.scale = float(scale)
        self.clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8)) if clahe else None

    def __call__(self, gray):
        if self.undistort is not None:
            gray = self.undistort(gray)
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


class StreamProcessor:
    """JPEG bytes -> (processed gray, accepted detections, rejected). Shared by node and replay."""

    def __init__(self, detector, pre, decode_reduce=1, detector2=None):
        self.detector = detector
        self.pre = pre
        self.decode_reduce = decode_reduce
        self.detector2 = detector2     # optional tolerant second pass, run only if pass 1 is empty

    def process(self, data):
        gray = decode_gray(data, self.decode_reduce)
        if gray is None:
            raise ValueError('imdecode failed')
        gray = self.pre(gray)
        ok, bad = self.detector.detect_ex(gray)
        if not ok and self.detector2 is not None:
            ok, bad2 = self.detector2.detect_ex(gray)
            bad = bad + bad2
        return gray, ok, bad


def build_detector(get):
    """get(name, default) -> parameter value (ROS parameter or plain dict)."""
    return MarkerDetector(
        dictionary=get('dictionary', 'DICT_4X4_50'),
        error_correction_rate=get('error_correction_rate', 0.2),
        min_perimeter_rate=get('min_perimeter_rate', 0.02),
        refine=get('corner_refine', True),
        min_side_px=get('min_side_px', 18.0),
        min_side_ratio=get('min_side_ratio', 0.3),
        border_margin_px=get('border_margin_px', 2.0),
        allowed_ids=list(get('allowed_ids', [-1])))


def build_stream_processor(get, name, detector, default_reduce=1):
    """Per-camera pipeline from parameters named '<camera>.<key>'."""
    und = None
    calib = get(name + '.calibration', '')
    guess = get(name + '.guess_fisheye_hfov_deg', 0.0)
    if calib:
        und = Undistorter.from_file(calib)
        und.balance = get(name + '.undistort_balance', und.balance)
        und.out_scale = get(name + '.undistort_scale', und.out_scale)
    elif guess > 0:
        und = Undistorter.guess_fisheye(guess, None, get(name + '.undistort_balance', 1.0),
                                        get(name + '.undistort_scale', 1.5))
    pre = Preprocessor(crop=list(get(name + '.crop', [0.0, 0.0, 1.0, 1.0])),
                       rotate=get(name + '.rotate', 0), scale=get(name + '.scale', 1.0),
                       clahe=get(name + '.clahe', False), undistort=und)
    return StreamProcessor(detector, pre, get(name + '.decode_reduce', default_reduce))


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
