"""Plot PPO progress and the paired Go1 holdout measurements."""

import argparse
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt
import numpy as np


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--comparison", required=True, type=Path)
    parser.add_argument("--progress", required=True, type=Path, nargs="+")
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    data = json.loads(args.comparison.read_text(encoding="utf-8"))
    colors = ("#64748b", "#a16207", "#0f766e", "#2563eb")
    models = ("walk_these_ways", "walk_these_ways_same_trim", "t3_onsite", "candidate")
    names = ("WTW", "WTW с компенсацией", "T3 с компенсацией", "Новые веса")
    figure, axes = plt.subplots(2, 2, figsize=(11, 6), layout="constrained")
    reward, checkpoints, completed, drift = axes.flat
    offset = 0
    for i, log in enumerate(args.progress):
        events = [json.loads(line) for line in log.read_text(encoding="utf-8").splitlines()]
        updates = [row for row in events if row["event"] == "update" and row["reward"] is not None]
        checks = [row for row in events if row["event"] == "validation"]
        win = min(45, len(updates))
        color = colors[(3 + i) % len(colors)]
        label = f"Этап {i + 1}"
        if win:
            moving = np.convolve([r["reward"] for r in updates], np.full(win, 1 / win), mode="valid")
            reward.plot([(offset + r["steps"]) / 1e6 for r in updates[win - 1:]], moving,
                        color=color, linewidth=1.6, label=label)
        if checks:
            checkpoints.plot([(offset + r["steps"]) / 1e6 for r in checks],
                             [100 * r["score"][2] / r.get("stress_episodes", 4) for r in checks],
                             "o-", color=color, markersize=3)
        offset += max((row.get("steps", 0) for row in events), default=0)
    if len(args.progress) > 1:
        reward.legend(frameon=False)
    reward.set(title="Награда PPO", xlabel="Переходы, млн", ylabel="Средняя награда за эпизод")
    checkpoints.set(title="Проверка чекпойнтов с возмущениями", xlabel="Переходы, млн",
                    ylabel="Полные проходы, %", yticks=range(0, 101, 25), ylim=(-5, 105))
    for i, (model, label, color) in enumerate(zip(models, names, colors)):
        stressed = data["policies"][model]["stress"]
        completed.barh(i, stressed["full_successes"], color=color)
        completed.text(stressed["full_successes"] + 0.18, i, str(stressed["full_successes"]), va="center")
        values = [row["turn"]["max_drift_m"] for row in stressed["trials"] if row["turn"] is not None]
        if values:
            drift.barh(i, np.mean(values), color=color, alpha=0.82)
            drift.scatter(values, [i] * len(values), color="#0f172a", s=9, zorder=3)
    completed.set(xlim=(0, len(data["stress_seeds"]) + 1.5),
                  xlabel="Полные проходы", title=f"Устойчивость на {len(data['stress_seeds'])} эпизодах")
    drift.axvline(0.25, color="#475569", linestyle="--", linewidth=1, label="Локальный допуск")
    drift.legend(loc="lower right", frameon=False)
    drift.set(xlabel="Максимальное смещение корпуса, м", title="Разворот при тех же возмущениях")
    for ax in (completed, drift):
        ax.set(yticks=range(4), yticklabels=names)
        ax.invert_yaxis()
    for ax in axes.flat:
        ax.spines[["top", "right"]].set_visible(False)
        ax.grid(axis="x", alpha=0.2)
    args.output.parent.mkdir(exist_ok=True, parents=True)
    figure.savefig(args.output, dpi=175)


if __name__ == "__main__":
    main()
