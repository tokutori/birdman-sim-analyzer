#!/usr/bin/env python3
"""距離とエレベータ移動量のパレート散布図を生成する。

入力 CSV は次の列を持つ集計表である（1行が1制御器・1条件）。

    label,condition,distance_m,travel_deg

``condition`` ごとにパネルを分け、横軸を舵角総移動量
（対数軸）、縦軸を距離とする。左上ほど距離が長く舵が静かである。

使い方:
    python3 tools/plot/activity.py summary.csv --output out.png
"""

from __future__ import annotations

import argparse
import csv
import sys
from collections import defaultdict
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from common import setup_japanese_font

import matplotlib.pyplot as plt


def load_summary(path: Path) -> dict[str, list[tuple[str, float, float]]]:
    by_condition: dict[str, list[tuple[str, float, float]]] = defaultdict(list)
    with path.open(newline="") as handle:
        for row in csv.DictReader(handle):
            by_condition[row["condition"]].append(
                (row["label"], float(row["distance_m"]), float(row["travel_deg"]))
            )
    if not by_condition:
        raise ValueError(f"empty summary: {path}")
    return by_condition


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("summary", help="label,condition,distance_m,travel_deg の集計 CSV")
    parser.add_argument("--output", required=True, help="出力 PNG パス")
    parser.add_argument("--title", default="距離 vs エレベータ総移動量")
    args = parser.parse_args()

    by_condition = load_summary(Path(args.summary))
    setup_japanese_font()
    conditions = sorted(by_condition)
    fig, axes = plt.subplots(1, len(conditions), figsize=(7 * len(conditions), 6),
                             sharey=True, squeeze=False)
    for axis, condition in zip(axes[0], conditions):
        for label, distance, travel in by_condition[condition]:
            x = max(travel, 0.05)
            axis.scatter(x, distance, s=45)
            axis.annotate(label, (x, distance), fontsize=7,
                          xytext=(3, 3), textcoords="offset points")
        axis.set_xscale("log")
        axis.set_xlabel("エレベータ総移動量 [deg]")
        axis.set_title(condition)
        axis.grid(alpha=0.3)
    axes[0][0].set_ylabel("距離 [m]")
    fig.suptitle(args.title)
    fig.tight_layout()

    output = Path(args.output)
    output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output, dpi=130)
    plt.close(fig)
    print(f"wrote {output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
