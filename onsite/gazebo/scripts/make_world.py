#!/usr/bin/env python3
"""Write a copy of sim_overrides/course_w10.world with the 5 central-room cylinders moved.

  python3 make_world.py <layout> <out.world>      layouts: training (unchanged), scored_g, scored_h
Before every scored attempt the organizers move the obstacles of the central room; the map is built
with the training layout, so the rehearsal runs on a different one.
"""
import re
import sys

LAYOUTS = {
    'training': None,
    # x, y of course_cylinder_0..4 (radius 0.2, room x 3.25..8.85, y -2.25..2.25)
    'scored_g': [(4.6, -0.5), (5.6, -1.4), (6.6, -0.3), (7.6, -1.2), (7.4, 0.9)],
    'scored_h': [(4.5, 0.6), (5.4, -0.8), (6.4, 0.5), (7.3, -1.0), (8.0, 0.8)],
}


def main():
    layout, out = sys.argv[1], sys.argv[2]
    src = __file__.rsplit('/', 2)[0] + '/sim_overrides/course_w10.world'
    text = open(src).read()
    poses = LAYOUTS[layout]
    if poses:
        for i, (x, y) in enumerate(poses):
            pat = re.compile(r'(<model name="course_cylinder_%d">\s*<static>true</static>\s*<pose>)[^<]*(</pose>)' % i)
            text, n = pat.subn(r'\g<1>%.5f %.5f 0.32500 0 0 0\g<2>' % (x, y), text)
            assert n == 1, f'cylinder {i} not found'
    with open(out, 'w') as f:
        f.write(text)
    print(f'{layout} -> {out}')


if __name__ == '__main__':
    main()
