#!/usr/bin/env python3
"""耐性カーブ（摂動水準に対する MC 平均・p10・失速超過）を生成する。

入力 CSV は次の列を持つ集計表である（1行が1制御器・1軸・1水準）。
基準行は ``axis=baseline`` とし、各軸パネルへ水準 0 相当として
ではなく水平破線（基準 p10）で示す。

    controller,axis,level,mean,p10,stall,travel,qhf

軸ごとにパネルを分け、横軸を摂動水準、縦軸を距離（平均と p10）
とする。失速超過件数は p10 の点へ注記する。

使い方:
    python3 tools/plot/robustness.py summary.csv --output out.png
"""

from __future__ import annotations

import argparse
import csv
import math
import sys
from collections import defaultdict
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from common import setup_japanese_font

import matplotlib.pyplot as plt

Row = dict[str, str]


def load_summary(path: Path) -> list[Row]:
    with path.open(newline="") as handle:
        rows = list(csv.DictReader(handle))
    if not rows:
        raise ValueError(f"empty summary: {path}")
    return rows


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("summary", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--title", default="耐性カーブ（MC60 平均・p10）")
    args = parser.parse_args()

    setup_japanese_font()
    rows = load_summary(args.summary)
    baseline = {
        row["controller"]: float(row["p10"])
        for row in rows
        if row["axis"] == "baseline"
    }
    by_axis: dict[str, list[Row]] = defaultdict(list)
    for row in rows:
        if row["axis"] != "baseline":
            by_axis[row["axis"]].append(row)

    axes = sorted(by_axis)
    cols = 3
    panel_rows = math.ceil(len(axes) / cols)
    fig, panels = plt.subplots(
        panel_rows, cols, figsize=(4.2 * cols, 3.0 * panel_rows), squeeze=False
    )
    for panel, axis in zip(panels.flat, axes):
        by_controller: dict[str, list[Row]] = defaultdict(list)
        for row in by_axis[axis]:
            by_controller[row["controller"]].append(row)
        for controller, entries in sorted(by_controller.items()):
            entries.sort(key=lambda r: float(r["level"]))
            levels = [float(r["level"]) for r in entries]
            panel.plot(
                levels,
                [float(r["mean"]) for r in entries],
                marker="o",
                label=f"{controller} 平均",
            )
            panel.plot(
                levels,
                [float(r["p10"]) for r in entries],
                marker="s",
                linestyle="--",
                label=f"{controller} p10",
            )
            for entry in entries:
                panel.annotate(
                    entry["stall"],
                    (float(entry["level"]), float(entry["p10"])),
                    textcoords="offset points",
                    xytext=(0, -11),
                    ha="center",
                    fontsize=7,
                )
            if controller in baseline:
                panel.axhline(baseline[controller], linewidth=0.7, alpha=0.5)
        panel.set_title(axis, fontsize=10)
        panel.grid(alpha=0.3)
        panel.tick_params(labelsize=8)
    for panel in panels.flat[len(axes) :]:
        panel.set_visible(False)
    handles, labels = panels.flat[0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="lower center", ncol=3, fontsize=8)
    fig.suptitle(f"{args.title}（注記は失速超過件数、破線は基準 p10）")
    fig.tight_layout(rect=(0, 0.04, 1, 0.97))
    args.output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(args.output, dpi=110)
    print(f"wrote {args.output}")


if __name__ == "__main__":
    main()
