"""Debug: run plain cv2.aruco (DICT_4X4_50) on saved frames, as-is and mirrored."""
import sys

import cv2

d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
p = cv2.aruco.DetectorParameters_create()
for f in sys.argv[1:]:
    im = cv2.imread(f)
    _, ids, rej = cv2.aruco.detectMarkers(im, d, parameters=p)
    _, ids2, _ = cv2.aruco.detectMarkers(cv2.flip(im, 1), d, parameters=p)
    print(f, im.shape, 'ids', None if ids is None else ids.ravel().tolist(), 'rejected', len(rej),
          'mirrored ids', None if ids2 is None else ids2.ravel().tolist())
