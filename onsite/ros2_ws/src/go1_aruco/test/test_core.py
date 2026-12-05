import numpy as np

from go1_aruco.core import Confirmer, Detection, MarkerDetector, Preprocessor, decode_gray
from go1_aruco.synth import render


def test_detects_clean_marker():
    data, _, quad = render('DICT_4X4_50', 17, 80, rng=np.random.default_rng(1))
    det = MarkerDetector(min_side_px=20)
    res = det.detect(decode_gray(data))
    assert [d.id for d in res] == [17]
    assert abs(res[0].side_px - 80) < 3


def test_min_side_filter():
    data, _, _ = render('DICT_4X4_50', 17, 22, rng=np.random.default_rng(1))
    assert MarkerDetector(min_side_px=40).detect(decode_gray(data)) == []


def test_allowed_ids():
    data, _, _ = render('DICT_4X4_50', 17, 80, rng=np.random.default_rng(1))
    assert MarkerDetector(allowed_ids=[3]).detect(decode_gray(data)) == []
    assert len(MarkerDetector(allowed_ids=[17]).detect(decode_gray(data))) == 1


def test_wrong_dictionary_does_not_confirm():
    data, _, _ = render('DICT_6X6_250', 17, 90, rng=np.random.default_rng(1))
    assert MarkerDetector('DICT_4X4_50').detect(decode_gray(data)) == []


def test_preprocessor_crop_rotate_scale():
    g = np.zeros((100, 200), np.uint8)
    out = Preprocessor(crop=[0.5, 0, 1, 0.5], rotate=90, scale=0.5)(g)
    assert out.shape == (50, 25)


def test_confirmer_needs_frames_in_window():
    c = Confirmer(frames=3, window_s=2.0)
    d = [Detection(5, np.zeros((4, 2)), 30.0)]
    assert c.update(0.0, 'a', d) == []
    assert c.update(1.0, 'a', d) == []
    assert c.update(1.5, 'b', d)[0][0] == 5     # third hit within 2 s, any camera
    assert c.ids() == [5]
    assert c.update(2.0, 'a', d) == []          # already confirmed


def test_confirmer_old_hits_expire():
    c = Confirmer(frames=3, window_s=2.0)
    d = [Detection(5, np.zeros((4, 2)), 30.0)]
    c.update(0.0, 'a', d)
    c.update(1.0, 'a', d)
    assert c.update(5.0, 'a', d) == []          # first two expired
    assert c.ids() == []


def test_confirmer_reset():
    c = Confirmer(frames=1, window_s=2.0)
    c.update(0.0, 'a', [Detection(5, np.zeros((4, 2)), 30.0)])
    c.reset()
    assert c.ids() == []
