#!/usr/bin/env python3
"""Convert an `xwd -root` dump (ZPixmap, 24/32 bpp TrueColor, as Xvfb produces) to PNG with OpenCV.
   xwd -root -display :99 | xwd2png.py out.png"""
import struct
import sys

import cv2
import numpy as np

data = sys.stdin.buffer.read()
hdr = struct.unpack('>25I', data[:100])
header_size, _, _, depth, width, height = hdr[0], hdr[1], hdr[2], hdr[3], hdr[4], hdr[5]
byte_order, bpp, bytes_per_line, ncolors = hdr[7], hdr[11], hdr[12], hdr[19]
off = header_size + ncolors * 12
if bpp != 32:
    sys.exit(f'unsupported bits_per_pixel {bpp}')
img = np.frombuffer(data[off:off + bytes_per_line * height], np.uint8).reshape(height, bytes_per_line)
img = img[:, :width * 4].reshape(height, width, 4)
if byte_order == 1:          # MSBFirst: A R G B
    img = img[:, :, [3, 2, 1]]
else:                        # LSBFirst: B G R A
    img = img[:, :, :3]
cv2.imwrite(sys.argv[1], np.ascontiguousarray(img))
print(f'{sys.argv[1]}: {width}x{height}, mean {img.mean():.1f}')
