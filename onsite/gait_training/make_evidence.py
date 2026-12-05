"""Build the judges' evidence pack: training curves, checkpoint selection, comparison tables.

  python3 make_evidence.py --run /runs/train_v1 --report /runs/eval/report.json --out /runs/evidence

Writes PNG plots (if matplotlib is importable), CSV files and RESULTS.md (generated, Russian headers).
README.md in evidence/ is written by hand and links to these files.
"""

import argparse
import csv
import json
import shutil
from pathlib import Path

import numpy as np

from scenario_eval import format_table, summarize

HERE = Path(__file__).resolve().parent
T3_RESULTS = HERE.parents[1] / "participant" / "t3" / "results" / "ppo-finetune-8h"

try:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
except ImportError:  # CSV only
    plt = None

POLICY_LABEL = {"wtw": "WTW (исходная)", "residual_8h": "WTW+residual 8h (заочный этап)",
                "residual_onsite": "WTW+residual onsite (дообучение)"}


def read_jsonl(path):
    return [json.loads(x) for x in Path(path).read_text().splitlines() if x.strip()] if Path(path).exists() else []


def write_csv(path, rows, fields=None):
    if not rows:
        return
    fields = fields or list(dict.fromkeys(k for r in rows for k in r if not isinstance(r[k], (dict, list))))
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fields, extrasaction="ignore")
        w.writeheader()
        w.writerows(rows)


def smooth(y, k=15):
    y = np.asarray([np.nan if v is None else v for v in y], float)
    out = np.copy(y)
    for i in range(len(y)):
        seg = y[max(0, i - k + 1):i + 1]
        seg = seg[np.isfinite(seg)]
        out[i] = seg.mean() if len(seg) else np.nan
    return out


def training_plots(train, out):
    write_csv(out / "training.csv", train)
    if plt is None or not train:
        return
    steps = np.array([r["steps"] for r in train]) / 1e6
    panels = [("step_reward", "Средняя награда за шаг"), ("falls", "Падения за итерацию"),
              ("vx_abs_err", "|ошибка vx|, м/с"), ("wz_abs_err", "|ошибка wz|, рад/с"),
              ("heading", "Штраф за курс (heading)"), ("approx_kl", "approx KL"),
              ("std", "std действия residual"), ("steps_per_s", "шагов/с")]
    fig, axes = plt.subplots(2, 4, figsize=(16, 7))
    for ax, (key, title) in zip(axes.ravel(), panels):
        y = [r.get(key) for r in train]
        ax.plot(steps, [np.nan if v is None else v for v in y], alpha=0.25, color="tab:blue")
        ax.plot(steps, smooth(y), color="tab:blue")
        ax.set_title(title)
        ax.set_xlabel("переходы, млн")
        ax.grid(alpha=0.3)
    fig.suptitle("Дообучение residual под сценарий Задания №1 (PPO, CPU)")
    fig.tight_layout()
    fig.savefig(out / "training_curves.png", dpi=110)
    plt.close(fig)
    comps = ["track_lin", "track_yaw", "heading", "tilt", "rp_rate", "vz", "height", "res_mag", "res_rate",
             "act_rate", "torque", "fall"]
    fig, ax = plt.subplots(figsize=(10, 5))
    for c in comps:
        ax.plot(steps, smooth([r.get(c) for r in train]), label=c)
    ax.set_xlabel("переходы, млн")
    ax.set_title("Компоненты награды (среднее за шаг)")
    ax.legend(ncol=4, fontsize=8)
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(out / "training_reward_components.png", dpi=110)
    plt.close(fig)


def selection_plot(rows, out):
    write_csv(out / "selection.csv", rows)
    if plt is None or not rows:
        return
    ref = next((r for r in rows if r["file"] == "wtw_pretrained"), None)
    rows = sorted((r for r in rows if r["file"] != "wtw_pretrained"), key=lambda r: r["steps"])
    x = [r["steps"] / 1e6 for r in rows]
    fig, axes = plt.subplots(1, 4, figsize=(16, 4))
    for ax, key, title in zip(axes, ["score", "turn_drift_m", "r_err_rel", "lat_max_m"],
                              ["Итоговая оценка отбора", "Смещение при развороте, м", "|ошибка радиуса| (отн.)",
                               "Макс. боковое отклонение, м"]):
        ax.plot(x, [r[key] for r in rows], "o-", label="residual (чекпойнты)")
        if ref is not None:
            ax.axhline(ref[key], color="tab:red", ls="--", label="WTW исходная")
            ax.legend(fontsize=7)
        ax.set_title(title)
        ax.set_xlabel("переходы, млн")
        ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(out / "checkpoint_selection.png", dpi=110)
    plt.close(fig)


AGG = [("falls", "падения", lambda e: float(e["fallen"])),
       ("pts", "баллы-прокси /15", lambda e: e["points_proxy"]),
       ("corridor", "коридор 3 м пройден", lambda e: float(bool(g(e, "straight.reached_3m", False))
                                                        and g(e, "straight.first_exit_at_m", None) is None)),
       ("lat_max_m", "макс. боковое, м", lambda e: g(e, "straight.max_abs_lateral_m")),
       ("vx_err", "ошибка vx, м/с", lambda e: g(e, "straight.vx_err")),
       ("turn_err_deg", "|ошибка разворота|, °", lambda e: abs(g(e, "turn.angle_error_deg"))),
       ("turn_drift_m", "смещение при развороте, м", lambda e: g(e, "turn.drift_m")),
       ("turn_time_s", "время разворота, с", lambda e: g(e, "turn.time_s")),
       ("arc_ok", "дуга до линии старта", lambda e: float(bool(g(e, "arc.reached_start_line", False)))),
       ("r_err_pct", "|ошибка R|, % (огр. 300)", lambda e: 100 * min(3.0, abs(g(e, "arc.r_err_rel")))),
       ("stance", "устойчивая стойка", lambda e: float(bool(g(e, "final_stop.stable", False)))),
       ("rp_rms_deg", "крен+тангаж RMS, °", lambda e: g(e, "straight.roll_rms_deg") + g(e, "straight.pitch_rms_deg")),
       ("rp_peak_deg", "пик крен/тангаж, °", lambda e: max(g(e, "straight.roll_peak_deg", 0), g(e, "straight.pitch_peak_deg", 0),
                                                         g(e, "turn.roll_peak_deg", 0), g(e, "turn.pitch_peak_deg", 0),
                                                         g(e, "arc.roll_peak_deg", 0), g(e, "arc.pitch_peak_deg", 0))),
       ("z_std_cm", "колебание высоты, см", lambda e: 100 * g(e, "straight.height_std_m")),
       ("act_rate", "скорость изменения действия", lambda e: g(e, "smooth.action_rate_rms"))]


def g(e, path, default=np.nan):
    cur = e
    for k in path.split("."):
        cur = cur.get(k) if isinstance(cur, dict) else None
        if cur is None:
            return default
    return cur


def aggregate(episodes, key):
    groups = {}
    for e in episodes:
        groups.setdefault((key(e), e["policy"]), []).append(e)
    rows = []
    for (k, pol), eps in sorted(groups.items()):
        row = {"group": k, "policy": pol, "n": len(eps)}
        for name, _, fn in AGG:
            vals = np.array([fn(e) for e in eps], float)
            row[name] = float(np.nanmean(vals)) if np.isfinite(vals).any() else None
        rows.append(row)
    return rows


def md_table(rows, group_title):
    cols = ["group", "policy", "n"] + [n for n, _, _ in AGG]
    head = [group_title, "политика", "n"] + [t for _, t, _ in AGG]
    lines = ["| " + " | ".join(head) + " |", "|" + "---|" * len(cols)]
    for r in rows:
        cells = []
        for c in cols:
            v = r.get(c)
            if v is None:
                cells.append("-")
            elif c in ("falls", "corridor", "arc_ok", "stance"):
                cells.append(f"{100 * v:.0f}%")
            elif isinstance(v, float):
                cells.append(f"{v:.3f}" if abs(v) < 1 else f"{v:.1f}")
            else:
                cells.append(str(POLICY_LABEL.get(v, v)) if c == "policy" else str(v))
        lines.append("| " + " | ".join(cells) + " |")
    return "\n".join(lines)


def comparison_plot(rows, out):
    if plt is None or not rows:
        return
    pols = list(dict.fromkeys(r["policy"] for r in rows))
    groups = list(dict.fromkeys(r["group"] for r in rows))
    metrics = [("pts", "баллы-прокси /15"), ("turn_drift_m", "смещение при развороте, м"),
               ("r_err_pct", "|ошибка R|, %"), ("lat_max_m", "макс. боковое, м")]
    fig, axes = plt.subplots(len(metrics), 1, figsize=(max(10, len(groups) * 1.1), 3.2 * len(metrics)))
    width = 0.8 / len(pols)
    for ax, (m, title) in zip(axes, metrics):
        for i, p in enumerate(pols):
            vals = [next((r[m] for r in rows if r["group"] == gname and r["policy"] == p), np.nan) or np.nan
                    for gname in groups]
            ax.bar(np.arange(len(groups)) + i * width, vals, width, label=POLICY_LABEL.get(p, p))
        ax.set_xticks(np.arange(len(groups)) + width * (len(pols) - 1) / 2)
        ax.set_xticklabels(groups, rotation=30, ha="right", fontsize=8)
        ax.set_title(title)
        ax.grid(axis="y", alpha=0.3)
    axes[0].legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(out / "comparison_by_condition.png", dpi=110)
    plt.close(fig)


def remote_stage_summary(out):
    """Short summary of the earlier 8 h remote-stage fine-tune (participant/t3/results/ppo-finetune-8h)."""
    final = json.loads((T3_RESULTS / "final.json").read_text())
    cfg = json.loads((T3_RESULTS / "config.json").read_text())
    train = read_jsonl(T3_RESULTS / "train.jsonl")
    val = read_jsonl(T3_RESULTS / "validation.jsonl")
    b, c = final["baseline"], final["candidate"]
    lines = ["| Показатель (holdout, 20 штатных + 12 с возмущениями) | Первая версия residual | После 8 ч дообучения |",
             "|---|---:|---:|",
             f"| Успешные штатные эпизоды | {b['nominal_successes']}/{b['nominal_total']} | "
             f"{c['nominal_successes']}/{c['nominal_total']} |",
             f"| Медианное время на 3 м, с | {b['median_nominal_seconds']:.2f} | {c['median_nominal_seconds']:.2f} |",
             f"| Среднее |боковое| штатно, м | {b['mean_abs_nominal_lateral_m']:.3f} | {c['mean_abs_nominal_lateral_m']:.3f} |",
             f"| Успешные эпизоды с возмущениями | {b['perturbed_successes']}/{b['perturbed_total']} | "
             f"{c['perturbed_successes']}/{c['perturbed_total']} |",
             f"| Среднее |боковое| с возмущениями, м | {b['mean_abs_perturbed_lateral_m']:.3f} | "
             f"{c['mean_abs_perturbed_lateral_m']:.3f} |"]
    info = {"total_steps": final["total_steps"], "best_steps": final["best_steps"],
            "elapsed_h": round(final["elapsed_seconds"] / 3600, 2), "config": cfg,
            "train_rows": len(train), "validations": len(val)}
    (out / "remote_8h_summary.md").write_text("\n".join(lines) + "\n\n```json\n" + json.dumps(info, indent=1)
                                               + "\n```\n")
    if plt is not None and val:
        x = [v["steps"] / 1e6 for v in val]
        fig, axes = plt.subplots(1, 3, figsize=(15, 4))
        axes[0].plot(x, [v["metrics"]["median_nominal_seconds"] for v in val], "o-")
        axes[0].set_title("Медианное время на 3 м, с (валидация)")
        axes[1].plot(x, [v["metrics"]["mean_abs_nominal_lateral_m"] for v in val], "o-", label="штатно")
        axes[1].plot(x, [v["metrics"]["mean_abs_perturbed_lateral_m"] for v in val], "o-", label="возмущения")
        axes[1].legend()
        axes[1].set_title("Среднее |боковое отклонение|, м")
        ts = np.array([r["steps"] for r in train]) / 1e6
        axes[2].plot(ts, smooth([r.get("mean_reward") for r in train], 50))
        axes[2].set_title("Средняя награда эпизода (train.jsonl)")
        for ax in axes:
            ax.set_xlabel("переходы, млн")
            ax.grid(alpha=0.3)
        fig.suptitle("Заочный этап: 8-часовое дообучение residual (участник T3)")
        fig.tight_layout()
        fig.savefig(out / "remote_8h_curves.png", dpi=110)
        plt.close(fig)
    return lines


FC_COLS = [("straight.max_lateral_m", "макс. боковое, м"), ("straight.in_corridor", "коридор"),
           ("turn.angle_deg", "разворот, °"), ("turn.final_drift_m", "смещение при развороте, м"),
           ("arc.commanded_R_m", "R задан, м"), ("arc.fitted_R_m", "R факт, м"), ("arc.R_in_3_4", "R в 3..4"),
           ("arc.reached_start_line", "до линии старта"), ("stability.roll.rms_deg", "крен RMS, °"),
           ("stability.pitch.rms_deg", "тангаж RMS, °"), ("falls", "падения"), ("error", "ошибка")]


def fullchain_table(fc_dir, out):
    rows = []
    for path in sorted(Path(fc_dir).glob("*.json")):
        try:
            d = json.loads(path.read_text())
        except ValueError:
            continue
        row = {"run": d.get("name", path.stem), "kp": d.get("kp"), "kd": d.get("kd"), "residual": d.get("residual"),
               "set": " ".join(d.get("set", []))}
        for key, _ in FC_COLS:
            row[key] = g(d, key, None)
        rows.append(row)
    write_csv(out / "fullchain.csv", rows)
    head = ["прогон", "Kp", "Kd"] + [t for _, t in FC_COLS]
    lines = ["| " + " | ".join(head) + " |", "|" + "---|" * len(head)]
    for r in rows:
        cells = [r["run"], f"{r['kp']:g}", f"{r['kd']:g}"]
        for key, _ in FC_COLS:
            v = r[key]
            cells.append("-" if v is None else (f"{v:.3f}" if isinstance(v, float) else str(v)))
        lines.append("| " + " | ".join(cells) + " |")
    return "\n".join(lines)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--run", type=Path, required=True)
    ap.add_argument("--report", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--fullchain", type=Path, help="dir with onsite/gait tests/scenario.py JSON results")
    args = ap.parse_args()
    out = args.out
    out.mkdir(parents=True, exist_ok=True)
    for name in ("config.json", "run.json", "selection.json"):
        if (args.run / name).exists():
            shutil.copyfile(args.run / name, out / f"train_{name}")
    for name in ("train.jsonl", "events.jsonl", "selection.jsonl"):
        if (args.run / name).exists():
            shutil.copyfile(args.run / name, out / name)
    training_plots(read_jsonl(args.run / "train.jsonl"), out)
    selection_plot(read_jsonl(args.run / "selection.jsonl"), out)
    rep = json.loads(args.report.read_text())
    eps = rep["episodes"]
    by_cond = aggregate(eps, lambda e: e["condition"])
    by_prof = aggregate(eps, lambda e: e["profile"])
    overall = aggregate(eps, lambda e: "все")
    write_csv(out / "comparison_by_condition.csv", by_cond)
    write_csv(out / "comparison_by_profile.csv", by_prof)
    full = summarize(eps)
    write_csv(out / "comparison_full.csv", full)
    comparison_plot(by_cond, out)
    remote = remote_stage_summary(out)
    conds = rep.get("conditions", {})
    text = ["# Результаты (сгенерировано make_evidence.py)", "",
            f"Сиды: {rep['seeds']}; профили: {json.dumps(rep['profiles'])}", "",
            "## Итог по всем условиям", "", md_table(overall, "группа"), "",
            "## По условиям (среднее по профилям и сидам)", "", md_table(by_cond, "условие"), "",
            "## По профилям команд", "", md_table(by_prof, "профиль"), "",
            "## Полная таблица (условие × профиль × политика)", "", format_table(full), "",
            "## Полная цепочка: runtime -> SDK send_safe -> UDP-эмулятор MuJoCo (onsite/gait/tests/scenario.py)", "",
            "v = 0,4 м/с, разворот ω = 0,5 рад/с (оператор отпускает по времени с упреждением 0,3 с), дуга ω = 0,105 "
            "(R = 3,81 м); heading_mode = track.", "",
            fullchain_table(args.fullchain, out) if args.fullchain and args.fullchain.exists() else "(нет данных)", "",
            "## Условия", "", "```json", json.dumps(conds, indent=1), "```", "",
            "## Заочный этап: 8-часовое дообучение", "", *remote, ""]
    (out / "RESULTS.md").write_text("\n".join(text))
    print("\n".join(text[:12]))


if __name__ == "__main__":
    main()
