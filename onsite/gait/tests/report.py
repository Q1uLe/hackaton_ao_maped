"""Markdown table from scenario JSONs: python3 tests/report.py /runs/matrix/*.json"""

import json
import sys


def row(r):
    s, t, a, st = r.get("straight", {}), r.get("turn", {}), r.get("arc", {}), r.get("stability", {})
    tm = (r.get("timing_ms") or {}).get("work_ms") or {}
    pol = (r.get("timing_ms") or {}).get("policy_ms") or {}
    roll, pitch = st.get("roll") or {}, st.get("pitch") or {}
    return (f"| {r['name']} | {'res' if r['residual'] else 'WTW'} | {r['kp']}/{r['kd']} "
            f"| {s.get('distance_m')} | {s.get('max_lateral_m')} | {'yes' if s.get('in_corridor') else 'NO'} "
            f"| {t.get('angle_deg')} | {t.get('final_drift_m')} "
            f"| {a.get('commanded_R_m')} / {a.get('fitted_R_m')} | {'yes' if a.get('reached_start_line') else 'NO'} "
            f"| {roll.get('rms_deg')}/{roll.get('peak_deg')} | {pitch.get('rms_deg')}/{pitch.get('peak_deg')} "
            f"| {r.get('falls')} | {(r.get('runtime') or {}).get('faults')} "
            f"| {tm.get('mean')}/{tm.get('p99_max')} | {pol.get('mean')} | {r.get('error') or ''} |")


def main():
    print("| run | policy | Kp/Kd | straight m | max lat m | corridor | turn deg | turn drift m "
          "| arc R cmd/fit m | start line | roll rms/peak deg | pitch rms/peak deg | falls | faults "
          "| tick ms mean/p99 | policy ms | error |")
    print("|" + "---|" * 17)
    for path in sys.argv[1:]:
        with open(path) as f:
            print(row(json.load(f)))


if __name__ == "__main__":
    main()
