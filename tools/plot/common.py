"""グラフ生成の共通部品。

analyzer が出力する飛行 CSV（``sim-*.csv``）の読み込み、派生量
（エネルギー高度など）の計算、日本語フォント設定、距離軸多段
パネルの標準形をここへ集約する。用途別エントリ
（``compare.py``、``activity.py``）はこのモジュールだけを使う。

標準形のパネルは次の12段である。抗力内訳と力学的エネルギー
内訳は積み上げではなく重ね描きとし、実線が合計、破線と点線が
内訳である。

1. 高度、2. 対気速度、3. ピッチ角 θ、4. ピッチレート q、
5. ピッチ角加速度 dq/dt、6. 抗力内訳、7. 迎角、
8. エネルギー高度、9. 力学的エネルギー内訳、10. 沈下率、
11. パイロット重心位置、12. エレベータ舵角
"""

from __future__ import annotations

import csv
import glob
from dataclasses import dataclass, field
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager

GRAVITY_MPS2 = 9.80665

# 色・線種・線幅の既定循環。強調したい系列は呼び出し側で上書きする。
STYLE_CYCLE: tuple[tuple[str, str, float], ...] = (
    ("tab:blue", "-", 1.4),
    ("tab:orange", "-", 1.4),
    ("tab:green", "-", 1.4),
    ("tab:red", "-", 1.4),
    ("tab:purple", "--", 1.6),
    ("tab:brown", "-", 1.4),
    ("tab:pink", "-", 1.4),
    ("tab:gray", "-", 1.2),
    ("tab:olive", "-", 1.4),
    ("tab:cyan", "-", 1.4),
)


def setup_japanese_font() -> None:
    """Noto Sans CJK があれば登録し、日本語ラベルを使えるようにする。"""
    candidates = glob.glob("/usr/share/fonts/**/NotoSansCJK-Regular.ttc", recursive=True)
    for path in candidates:
        font_manager.fontManager.addfont(path)
    if candidates:
        plt.rcParams["font.family"] = ["Noto Sans CJK JP", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False


@dataclass
class Flight:
    """1飛行分の時系列。列名から数値列への対応と表示属性を持つ。"""

    label: str
    columns: dict[str, list[float]]
    color: str = "tab:blue"
    linestyle: str = "-"
    linewidth: float = 1.4
    _derived: dict[str, list[float]] = field(default_factory=dict, repr=False)

    @property
    def distance_m(self) -> list[float]:
        return self.columns["distance_m"]

    @property
    def final_distance_m(self) -> float:
        return self.distance_m[-1]

    def series(self, name: str) -> list[float]:
        """列または派生量を返す。派生量は初回に計算して保持する。"""
        if name in self.columns:
            return self.columns[name]
        if name not in self._derived:
            self._derived[name] = self._compute(name)
        return self._derived[name]

    def _compute(self, name: str) -> list[float]:
        if name == "kinetic_height_m":
            return [v * v / (2.0 * GRAVITY_MPS2) for v in self.columns["airspeed_mps"]]
        if name == "energy_height_m":
            return [
                h + k
                for h, k in zip(self.columns["altitude_m"], self.series("kinetic_height_m"))
            ]
        if name == "pitch_accel_deg_s2":
            t = self.columns["t_s"]
            q = self.columns["pitch_rate_deg_s"]
            out = []
            for i in range(len(q)):
                if i == 0:
                    dt = t[1] - t[0]
                    out.append((q[1] - q[0]) / dt if dt > 0 else 0.0)
                elif i == len(q) - 1:
                    dt = t[-1] - t[-2]
                    out.append((q[-1] - q[-2]) / dt if dt > 0 else 0.0)
                else:
                    dt = t[i + 1] - t[i - 1]
                    out.append((q[i + 1] - q[i - 1]) / dt if dt > 0 else 0.0)
            return out
        raise KeyError(f"unknown series: {name}")


def load_flight(path: str | Path, label: str, index: int = 0) -> Flight:
    """飛行 CSV を読み、既定スタイルを割り当てて返す。

    ``path`` がディレクトリの場合は中の ``sim-*.csv`` の先頭を使う。
    """
    path = Path(path)
    if path.is_dir():
        csvs = sorted(path.glob("sim-*.csv")) or sorted(path.glob("*.csv"))
        if not csvs:
            raise FileNotFoundError(f"no CSV under {path}")
        path = csvs[0]
    with path.open(newline="") as handle:
        rows = list(csv.DictReader(handle))
    if not rows:
        raise ValueError(f"empty CSV: {path}")
    columns = {key: [float(row[key]) for row in rows] for key in rows[0]}
    color, linestyle, linewidth = STYLE_CYCLE[index % len(STYLE_CYCLE)]
    return Flight(label, columns, color, linestyle, linewidth)


# (列名, 軸ラベル) の単一系列パネル。添字は12段中の位置である。
_SIMPLE_PANELS: tuple[tuple[int, str, str], ...] = (
    (0, "altitude_m", "高度 [m]"),
    (1, "airspeed_mps", "対気速度 [m/s]"),
    (2, "pitch_deg", "ピッチ角 θ [deg]"),
    (3, "pitch_rate_deg_s", "ピッチレート q [deg/s]"),
    (4, "pitch_accel_deg_s2", "ピッチ角加速度 dq/dt [deg/s²]"),
    (6, "alpha_deg", "迎角 [deg]"),
    (7, "energy_height_m", "エネルギー高度 He [m]"),
    (9, "sink_mps", "沈下率 [m/s]"),
    (10, "pilot_position_m", "パイロット重心位置 [m]"),
    (11, "elevator_deg", "エレベータ舵角 [deg]"),
)

# 内訳パネル。(位置, 軸ラベル, 合計列, [(内訳列, 線種), ...])
_BREAKDOWN_PANELS: tuple[tuple[int, str, str, tuple[tuple[str, str], ...]], ...] = (
    (
        5,
        "抗力内訳 [N]\n(実線=合計, 破線=誘導, 点線=形状)",
        "drag_n",
        (("induced_drag_n", "--"), ("profile_drag_n", ":")),
    ),
    (
        8,
        "力学的エネルギー高度 [m]\n(実線=KE+PE, 破線=KE, 点線=PE)",
        "energy_height_m",
        (("kinetic_height_m", "--"), ("altitude_m", ":")),
    ),
)


def plot_standard_figure(flights: list[Flight], title: str, output: str | Path) -> Path:
    """距離軸12段パネルの標準形を描き、``output`` へ保存する。"""
    setup_japanese_font()
    fig, axes = plt.subplots(12, 1, sharex=True, figsize=(14, 28))
    fig.suptitle(title, fontsize=15)

    for position, column, ylabel in _SIMPLE_PANELS:
        axis = axes[position]
        for flight in flights:
            axis.plot(
                flight.distance_m,
                flight.series(column),
                color=flight.color,
                linestyle=flight.linestyle,
                linewidth=flight.linewidth,
                label=f"{flight.label} ({flight.final_distance_m:.1f} m)",
            )
        axis.set_ylabel(ylabel)
        axis.grid(alpha=0.3)

    for position, ylabel, total, parts in _BREAKDOWN_PANELS:
        axis = axes[position]
        for flight in flights:
            axis.plot(
                flight.distance_m,
                flight.series(total),
                color=flight.color,
                linestyle=flight.linestyle,
                linewidth=flight.linewidth,
            )
            for column, style in parts:
                axis.plot(
                    flight.distance_m,
                    flight.series(column),
                    color=flight.color,
                    linestyle=style,
                    linewidth=0.9,
                    alpha=0.7,
                )
        axis.set_ylabel(ylabel)
        axis.grid(alpha=0.3)

    axes[-1].set_xlabel("地上距離 [m]")
    handles, labels = axes[0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="lower center", ncol=2, fontsize=11,
               bbox_to_anchor=(0.5, 0.0))
    fig.tight_layout(rect=(0, 0.045, 1, 0.985))

    output = Path(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output, dpi=130)
    plt.close(fig)
    return output
