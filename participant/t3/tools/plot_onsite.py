"""Plot the onsite PPO logs and paired holdout measurements."""

import argparse
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt
import numpy as np


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--raw", type=Path, required=True)
    parser.add_argument("--trim", type=Path, required=True)
    parser.add_argument("--t3-trim", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    raw = json.loads((args.raw / "final.json").read_text(encoding="utf-8"))
    trim = json.loads((args.trim / "final.json").read_text(encoding="utf-8"))
    t3_trim = json.loads(args.t3_trim.read_text(encoding="utf-8"))
    colors = ("#64748b", "#d97706", "#0f766e", "#2563eb")
    group = (("T3", raw["baseline"]), ("PPO", raw["candidate"]),
             ("T3 + поправка", t3_trim), ("PPO + поправка", trim["candidate"]))
    figure, (training, drift) = plt.subplots(1, 2, figsize=(11, 4), layout="constrained")
    for folder, name, color in zip((args.raw, args.trim), ("PPO", "PPO + поправка"), colors[1::2]):
        events = [json.loads(row) for row in (folder / "progress.jsonl").read_text(encoding="utf-8").splitlines()]
        updates = [row for row in events if row["event"] == "update" and row["reward"] is not None]
        steps = np.array([row["steps"] for row in updates])
        rewards = np.array([row["reward"] for row in updates])
        window = min(9, len(rewards))
        if window:
            smoothed = np.convolve(rewards, np.full(window, 1 / window), mode="valid")
            training.plot(steps[window - 1:] / 1000, smoothed, label=name, color=color, linewidth=1.8)
    training.set(title="Дообучение в MuJoCo", xlabel="Переходы, тыс.", ylabel="Средняя награда за эпизод")
    training.legend(frameon=False)
    for i, ((label, report), color) in enumerate(zip(group, colors)):
        values = [x["turn"]["max_drift_m"] for x in report["trials"] if x["turn"] is not None]
        drift.barh(i, np.mean(values), color=color, alpha=0.82, label=label)
        drift.scatter(values, [i] * len(values), color="#0f172a", s=9, zorder=3)
    drift.axvline(0.25, color="#475569", linestyle="--", linewidth=1, label="Локальный допуск")
    drift.set(yticks=range(len(group)), yticklabels=[name for name, _ in group], xlim=(0, None),
              title="Разворот на 180°, 8 прогонов", xlabel="Максимальное смещение корпуса, м")
    drift.invert_yaxis()
    drift.legend(handles=[drift.lines[0]], loc="lower right", frameon=False)
    for ax in (training, drift):
        ax.spines[["top", "right"]].set_visible(False)
        ax.grid(axis="x", alpha=0.2)
    args.output.parent.mkdir(exist_ok=True, parents=True)
    figure.savefig(args.output, dpi=175)


if __name__ == "__main__":
    main()
