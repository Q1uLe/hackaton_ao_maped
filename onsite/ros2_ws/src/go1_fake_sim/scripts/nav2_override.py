#!/usr/bin/env python3
"""Copy a Nav2 params file with overrides (tests only):
   nav2_override.py SRC DST key.path=value ...   e.g. controller_server.FollowPath.rotate_to_heading_min_angle=0.3
A path is relative to ros__parameters of the first key (node name; nested costmaps as
local_costmap/local_costmap)."""
import sys

import yaml

src, dst, *pairs = sys.argv[1:]
data = yaml.safe_load(open(src))
for pair in pairs:
    path, value = pair.split('=', 1)
    node, *keys = path.split('.')
    d = data
    for part in node.split('/'):
        d = d[part]
    d = d['ros__parameters']
    for k in keys[:-1]:
        d = d.setdefault(k, {})
    d[keys[-1]] = yaml.safe_load(value)
yaml.safe_dump(data, open(dst, 'w'), sort_keys=False)
