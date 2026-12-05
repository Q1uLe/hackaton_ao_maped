"""Synthetic test images: markers on a textured wall with warps, blur, noise, JPEG."""
import cv2
import numpy as np

from go1_aruco.core import get_dictionary


def marker_image(dict_name, marker_id, black_px=200):
    """Printed marker: black area + one-cell white margin (0.1875 m black on 0.25 m paper)."""
    d = get_dictionary(dict_name)
    n = {'4X4': 4, '5X5': 5, '6X6': 6, '7X7': 7}.get(dict_name.split('_')[1], 4)
    cells = n + 2
    cell = max(int(round(black_px / cells)), 1)
    side = cell * cells
    if hasattr(cv2.aruco, 'generateImageMarker'):
        m = cv2.aruco.generateImageMarker(d, marker_id, side)
    else:
        m = cv2.aruco.drawMarker(d, marker_id, side)
    return cv2.copyMakeBorder(m, cell, cell, cell, cell, cv2.BORDER_CONSTANT, value=255)


def wall_background(w, h, rng, level=150):
    bg = np.full((h, w), level, np.float32)
    noise = rng.normal(0, 1, (h // 8 + 1, w // 8 + 1)).astype(np.float32)
    bg += cv2.resize(noise, (w, h), interpolation=cv2.INTER_CUBIC) * 12
    grad = np.linspace(-15, 15, w, dtype=np.float32)[None, :]
    return bg + grad


def render(dict_name, marker_id, black_px, size=(464, 400), yaw_deg=0.0, pitch_deg=0.0,
           blur_sigma=0.0, noise_sigma=0.0, gain=1.0, jpeg_q=80, barrel=0.0,
           center=None, rng=None):
    """Return (jpeg_bytes, gray_image, black_quad). black_px = nominal side of the black area;
    black_quad = its 4 projected corners (before barrel distortion)."""
    rng = rng or np.random.default_rng(0)
    w, h = size
    img = wall_background(w, h, rng)
    mk = marker_image(dict_name, marker_id, 200).astype(np.float32)
    mh, mw = mk.shape
    n = int(dict_name.split('_')[1][0])
    cell_px = mw / (n + 4.0)          # template: n bits + 2 black border + 2 white margin cells
    s = black_px / ((n + 2) * cell_px)  # template -> image scale
    cx, cy = center if center else (w / 2.0, h / 2.0)
    src = np.float32([[0, 0], [mw, 0], [mw, mh], [0, mh]])
    half = np.float32([[-mw / 2, -mh / 2], [mw / 2, -mh / 2], [mw / 2, mh / 2], [-mw / 2, mh / 2]]) * s
    ya, pa = np.deg2rad(yaw_deg), np.deg2rad(pitch_deg)
    f = 600.0
    dst = []
    for x, y in half:
        X, Y, Z = x * np.cos(ya), y * np.cos(pa), x * np.sin(ya) + y * np.sin(pa)
        zc = 1.0 + Z / f
        dst.append([cx + X / zc, cy + Y / zc])
    M = cv2.getPerspectiveTransform(src, np.float32(dst))
    m0, m1 = cell_px, mw - cell_px
    quad = cv2.perspectiveTransform(np.float32([[[m0, m0], [m1, m0], [m1, m1], [m0, m1]]]), M)[0]
    warped = cv2.warpPerspective(mk, M, (w, h), flags=cv2.INTER_AREA, borderValue=-1)
    mask = cv2.warpPerspective(np.ones_like(mk), M, (w, h), flags=cv2.INTER_NEAREST) > 0.5
    img = np.where(mask, warped, img)
    if barrel:
        yy, xx = np.mgrid[0:h, 0:w].astype(np.float32)
        nx, ny = (xx - w / 2) / (w / 2), (yy - h / 2) / (h / 2)
        r2 = nx * nx + ny * ny
        mapx = (w / 2 + nx * (1 + barrel * r2) * (w / 2)).astype(np.float32)
        mapy = (h / 2 + ny * (1 + barrel * r2) * (h / 2)).astype(np.float32)
        img = cv2.remap(img, mapx, mapy, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)
    if blur_sigma > 0:
        img = cv2.GaussianBlur(img, (0, 0), blur_sigma)
    img = img * gain
    if noise_sigma > 0:
        img = img + rng.normal(0, noise_sigma, img.shape).astype(np.float32)
    img = np.clip(img, 0, 255).astype(np.uint8)
    ok, buf = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, int(jpeg_q)])
    return buf.tobytes(), img, quad


def negative_image(kind, size, rng):
    """Images without any valid marker: clutter, random bit squares, checkerboards."""
    w, h = size
    img = wall_background(w, h, rng).astype(np.uint8)
    if kind == 'noise':
        img = rng.integers(0, 256, (h, w), dtype=np.uint8)
    elif kind == 'rects':
        for _ in range(40):
            x, y = int(rng.integers(0, w - 40)), int(rng.integers(0, h - 40))
            a, b = int(rng.integers(10, 80)), int(rng.integers(10, 80))
            cv2.rectangle(img, (x, y), (x + a, y + b), int(rng.integers(0, 256)),
                          int(rng.choice([-1, 2, 3])))
    elif kind == 'checker':
        c = int(rng.integers(8, 40))
        yy, xx = np.mgrid[0:h, 0:w]
        img = (((xx // c + yy // c) % 2) * 200 + 20).astype(np.uint8)
    elif kind == 'randbits':
        # marker-like squares with random 4x4 payload (wrong codes), different sizes
        for _ in range(12):
            n = 6
            bits = rng.integers(0, 2, (n, n), dtype=np.uint8) * 255
            bits[0, :] = bits[-1, :] = bits[:, 0] = bits[:, -1] = 0
            side = int(rng.integers(30, 100))
            sq = cv2.resize(bits, (side, side), interpolation=cv2.INTER_NEAREST)
            sq = cv2.copyMakeBorder(sq, 6, 6, 6, 6, cv2.BORDER_CONSTANT, value=255)
            x, y = int(rng.integers(0, w - side - 12)), int(rng.integers(0, h - side - 12))
            img[y:y + side + 12, x:x + side + 12] = sq
    elif kind == 'lines':
        for _ in range(60):
            p = rng.integers(0, [w, h, w, h])
            cv2.line(img, (int(p[0]), int(p[1])), (int(p[2]), int(p[3])),
                     int(rng.integers(0, 256)), int(rng.integers(1, 5)))
    img = cv2.GaussianBlur(img, (0, 0), float(rng.uniform(0, 1.2)))
    ok, buf = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, int(rng.integers(50, 90))])
    return buf.tobytes(), img


_FE_CACHE = {}


def fisheye_distort(pin, Kpin, K, D, out_size):
    """Resample a pinhole image (intrinsics Kpin) into a fisheye image (K, D, out_size)."""
    w, h = out_size
    key = (id(K), id(D), w, h, tuple(np.ravel(Kpin)))
    if key not in _FE_CACHE:
        uu, vv = np.meshgrid(np.arange(w), np.arange(h))
        pts = np.stack([uu, vv], -1).reshape(-1, 1, 2).astype(np.float64)
        und = cv2.fisheye.undistortPoints(pts, K, D, P=Kpin)
        _FE_CACHE[key] = (und[:, 0, 0].reshape(h, w).astype(np.float32),
                          und[:, 0, 1].reshape(h, w).astype(np.float32))
    mx, my = _FE_CACHE[key]
    return cv2.remap(pin, mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)


def fisheye_point(u, v, Kpin, K, D):
    """Distorted pixel (u, v) -> pinhole pixel."""
    p = cv2.fisheye.undistortPoints(np.float64([[[u, v]]]), K, D, P=Kpin)
    return float(p[0, 0, 0]), float(p[0, 0, 1])


def render_fisheye(dict_name, marker_id, black_px, target_uv, K, D, size=(464, 400),
                   noise_sigma=2.0, jpeg_q=80, rng=None, yaw_deg=0.0):
    """Frontal wall marker whose centre lands at pixel target_uv of a fisheye image.

    black_px is the marker side in the equivalent pinhole image with the same focal length
    (= its size at the image centre). Returns (jpeg_bytes, gray_fisheye)."""
    rng = rng or np.random.default_rng(0)
    f = float(K[0, 0])
    Kpin = np.array([[f, 0, 600.0], [0, f, 550.0], [0, 0, 1]])
    cx, cy = fisheye_point(target_uv[0], target_uv[1], Kpin, K, D)
    _, pin, _ = render(dict_name, marker_id, black_px, size=(1200, 1100), center=(600 + (cx - 600), cy),
                       yaw_deg=yaw_deg, rng=rng, jpeg_q=95)
    fe = fisheye_distort(pin, Kpin, K, D, size).astype(np.float32)
    fe += rng.normal(0, noise_sigma, fe.shape).astype(np.float32)
    fe = np.clip(fe, 0, 255).astype(np.uint8)
    ok, buf = cv2.imencode('.jpg', fe, [cv2.IMWRITE_JPEG_QUALITY, int(jpeg_q)])
    return buf.tobytes(), fe
