#!/usr/bin/env python3
"""「何が何でも250m飛ばす部門」のヒートマップと耐性カーブを生成する。

入力は ``--survival250`` が出力する集計 CSV である。

    survival-summary.csv: controller,axis,level,level_label,n,k,pass_rate,mean_m,p10_m,min_m
    survival-kpi.csv:     controller,axis,l90,l50,l90_interp,l50_interp,baseline_pass_rate

出力は3ビューである。

1. 全体サマリー: 制御器 × 異常軸の L90 ヒートマップ
   （90%以上 250m 飛べた最大レベル。0 は基準条件のみ）。
2. 軸別詳細: 異常軸ごとに 制御器 × レベル の到達率
   ヒートマップを並べた小多重図。耐性の崖が見える。
3. 耐性カーブ: 異常軸ごとに 横軸レベル・縦軸到達率の
   折れ線。50% と 90% の閾値線付き。

使い方:
    python3 tools/plot/survival.py results-survival --output-prefix survival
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
import numpy as np

Row = dict[str, str]


def load_csv(path: Path) -> list[Row]:
    with path.open(newline="") as handle:
        rows = list(csv.DictReader(handle))
    if not rows:
        raise ValueError(f"empty csv: {path}")
    return rows


def ordered(values: list[str]) -> list[str]:
    """First-appearance order, so the suite's axis/controller
    order survives into the figures."""
    seen: list[str] = []
    for value in values:
        if value not in seen:
            seen.append(value)
    return seen


def heatmap(ax, matrix, row_labels, col_labels, title, vmin, vmax, fmt="{:.0f}"):
    image = ax.imshow(matrix, vmin=vmin, vmax=vmax, cmap="RdYlGn", aspect="auto")
    ax.set_xticks(range(len(col_labels)), col_labels, rotation=45, ha="left", fontsize=11)
    ax.set_yticks(range(len(row_labels)), row_labels, fontsize=11)
    ax.set_title(title, fontsize=14)
    for i, row in enumerate(matrix):
        for j, value in enumerate(row):
            if math.isnan(value):
                text = "-"
            else:
                text = fmt.format(value)
            ax.text(j, i, text, ha="center", va="center", fontsize=11)
    return image


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("results_dir", type=Path)
    parser.add_argument("--output-prefix", default="survival")
    parser.add_argument("--out-dir", type=Path, default=Path("."))
    args = parser.parse_args()

    setup_japanese_font()
    summary = load_csv(args.results_dir / "survival-summary.csv")
    kpi = load_csv(args.results_dir / "survival-kpi.csv")
    controllers = ordered([row["controller"] for row in summary])
    axes = ordered([row["axis"] for row in kpi])
    args.out_dir.mkdir(parents=True, exist_ok=True)

    # 1. Overall summary: L90 matrix.
    l90 = {
        (row["controller"], row["axis"]): float(row["l90"]) for row in kpi
    }
    matrix = np.array(
        [[l90.get((c, a), np.nan) for a in axes] for c in controllers], dtype=float
    )
    fig, ax = plt.subplots(figsize=(1.5 * len(axes) + 5, 0.75 * len(controllers) + 3.5))
    image = heatmap(
        ax, matrix, controllers, axes,
        "何が何でも250m部門: L90（90%以上250m到達の最大レベル）",
        vmin=0, vmax=max(1.0, np.nanmax(matrix)),
    )
    fig.colorbar(image, ax=ax, shrink=0.8, label="L90")
    fig.tight_layout()
    path = args.out_dir / f"{args.output_prefix}-l90-heatmap.png"
    fig.savefig(path, dpi=130)
    plt.close(fig)
    print(f"wrote {path}")

    # 2. Per-axis detail: pass-rate heatmaps.
    by_axis: dict[str, list[Row]] = defaultdict(list)
    for row in summary:
        if row["axis"] != "none":
            by_axis[row["axis"]].append(row)
    cols = 4
    panel_rows = math.ceil(len(axes) / cols)
    fig, panels = plt.subplots(
        panel_rows, cols,
        figsize=(5.2 * cols, 0.6 * len(controllers) * panel_rows + 3),
        squeeze=False,
    )
    for panel, axis in zip(panels.flat, axes):
        rows = by_axis[axis]
        levels = sorted({int(row["level"]) for row in rows})
        rates = {
            (row["controller"], int(row["level"])): float(row["pass_rate"]) * 100
            for row in rows
        }
        matrix = np.array(
            [[rates.get((c, level), np.nan) for level in levels] for c in controllers],
            dtype=float,
        )
        heatmap(
            panel, matrix, controllers, [f"L{level}" for level in levels],
            axis, vmin=0, vmax=100, fmt="{:.0f}",
        )
    for panel in panels.flat[len(axes):]:
        panel.axis("off")
    fig.suptitle("軸別詳細: 250m到達率 [%]（制御器 × レベル）")
    fig.tight_layout()
    path = args.out_dir / f"{args.output_prefix}-axis-heatmaps.png"
    fig.savefig(path, dpi=130)
    plt.close(fig)
    print(f"wrote {path}")

    # 3. Tolerance curves per axis.
    baseline = {
        row["controller"]: float(row["pass_rate"]) * 100
        for row in summary
        if row["axis"] == "none"
    }
    fig, panels = plt.subplots(
        panel_rows, cols, figsize=(5.2 * cols, 4.0 * panel_rows), squeeze=False
    )
    for panel, axis in zip(panels.flat, axes):
        by_controller: dict[str, list[Row]] = defaultdict(list)
        for row in by_axis[axis]:
            by_controller[row["controller"]].append(row)
        for controller in controllers:
            entries = sorted(
                by_controller.get(controller, []), key=lambda r: int(r["level"])
            )
            levels = [0] + [int(row["level"]) for row in entries]
            rates = [baseline.get(controller, np.nan)] + [
                float(row["pass_rate"]) * 100 for row in entries
            ]
            panel.plot(levels, rates, marker="o", ms=3, label=controller)
        panel.axhline(90, color="gray", ls="--", lw=0.8)
        panel.axhline(50, color="gray", ls=":", lw=0.8)
        panel.set_ylim(-5, 105)
        panel.set_xlabel("レベル")
        panel.set_ylabel("250m到達率 [%]")
        panel.set_title(axis, fontsize=14)
        panel.grid(alpha=0.3)
    for panel in panels.flat[len(axes):]:
        panel.axis("off")
    handles, labels = panels.flat[0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="lower center", ncol=4, fontsize=11)
    fig.suptitle("耐性カーブ（破線90%・点線50%）")
    fig.tight_layout(rect=(0, 0.04, 1, 0.97))
    path = args.out_dir / f"{args.output_prefix}-curves.png"
    fig.savefig(path, dpi=130)
    plt.close(fig)
    print(f"wrote {path}")


if __name__ == "__main__":
    main()
