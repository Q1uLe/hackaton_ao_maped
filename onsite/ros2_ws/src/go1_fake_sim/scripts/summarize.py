#!/usr/bin/env python3
"""Markdown table + aggregate from nav_rehearsal result_*.json files.
   summarize.py DIR [DIR ...]"""
import glob
import json
import os
import sys

rows = []
for d in sys.argv[1:]:
    for f in sorted(glob.glob(os.path.join(d, 'result_*.json'))):
        r = json.load(open(f))
        rows.append(r)
        legs = r['legs']
        print(f"| {r['label']} | {'OK' if r['success'] else 'FAIL'} | {r['final_err_xy']} | "
              f"{r['final_err_yaw_deg']} | {r['collisions']} | {r['min_clearance']} | "
              f"{r['duration']} | {r['recoveries']} | {r['stalls_over_3s']} | "
              f"{r['loc_err_mean']}/{r['loc_err_max']} | {r['cmd_vel']['below_min']} | "
              f"{'/'.join(l_['result'] for l_ in legs)} |")
if rows:
    ok = sum(r['success'] for r in rows)
    print(f"\nsuccess {ok}/{len(rows)}, collisions total {sum(r['collisions'] or 0 for r in rows)}, "
          f"min clearance {min(r['min_clearance'] for r in rows)}, "
          f"mean duration {sum(r['duration'] for r in rows) / len(rows):.1f} s, "
          f"recoveries total {sum(r['recoveries'] for r in rows)}")
