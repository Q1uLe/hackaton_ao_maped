"""Markdown table from scenario JSONs: python3 tests/report.py /runs/matrix/*.json"""

import json
import sys


def yn(value):
    return "-" if value is None else ("yes" if value else "NO")


def row(r):
    s, t, a = r.get("straight", {}), r.get("turn", {}), r.get("arc", {})
    tc = r.get("team_criteria") or {}
    st = r.get("stability", {})
    tm = (r.get("timing_ms") or {}).get("work_ms") or {}
    roll, pitch = st.get("roll") or {}, st.get("pitch") or {}
    policy = r.get("policy") or ("res" if r["residual"] else "WTW")
    heading = next((x.split("=", 1)[1].strip('"') for x in r.get("set", []) if "heading_mode" in x),
                   "off*" if r.get("policy") == "onsite" else "auto")
    return (f"| {r['name']} | {policy} | {heading} | {r['kp']}/{r['kd']} "
            f"| {r.get('v')}/{r.get('w_turn')}/{r.get('v_arc')}+{r.get('w_arc')} "
            f"| {s.get('distance_m')} | {s.get('max_lateral_m')} | {s.get('final_heading_deg')} "
            f"| {t.get('angle_deg')} | {t.get('max_drift_m')} "
            f"| {a.get('commanded_R_m')}/{a.get('fitted_R_m')} | {a.get('mean_radial_error_m')} "
            f"| {yn(a.get('reached_start_line'))} "
            f"| {yn(tc.get('straight'))}/{yn(tc.get('turn'))}/{yn(tc.get('arc'))} "
            f"| {roll.get('peak_deg')}/{pitch.get('peak_deg')} "
            f"| {r.get('falls')} | {(r.get('runtime') or {}).get('faults')} "
            f"| {tm.get('mean')}/{tm.get('p99_max')} | {r.get('error') or ''} |")


def main():
    print("| run | policy | heading | Kp/Kd | v/w_turn/w_arc | straight m | max lat m | exit yaw deg "
          "| turn deg | turn drift max m | arc R cmd/fit m | arc radial err m | start line "
          "| team criteria S/T/A | roll/pitch peak deg | falls | faults | tick ms mean/p99 | error |")
    print("|" + "---|" * 19)
    for path in sys.argv[1:]:
        with open(path) as f:
            print(row(json.load(f)))


if __name__ == "__main__":
    main()
