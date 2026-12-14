#!/usr/bin/env python3
"""飛行 CSV の比較グラフ（距離軸12段パネル標準形）を生成する。

使い方:
    python3 tools/plot/compare.py --title "題名" --output out.png \
        ラベル=path/to/sim-xxx.csv [ラベル=path ...]

入力は CSV ファイル、または ``sim-*.csv`` を含むディレクトリである。
ラベルを省略した場合はファイル名を使う。強調系列は
``--emphasize ラベル`` で太線・マゼンタにする。

生成のたびに新しい出力ファイル名を使うこと。同名上書きは
キャッシュされた旧画像が表示される原因になる。
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from common import load_flight, plot_standard_figure


def parse_series(spec: str) -> tuple[str, str]:
    label, sep, path = spec.partition("=")
    if not sep:
        return Path(spec).stem, spec
    return label, path


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("series", nargs="+", metavar="ラベル=CSV",
                        help="比較する飛行。CSV ファイルまたはその格納ディレクトリ")
    parser.add_argument("--title", required=True, help="図の題名")
    parser.add_argument("--output", required=True, help="出力 PNG パス")
    parser.add_argument("--emphasize", metavar="ラベル",
                        help="太線・マゼンタで強調する系列のラベル")
    args = parser.parse_args()

    flights = []
    for index, spec in enumerate(args.series):
        label, path = parse_series(spec)
        flight = load_flight(path, label, index)
        if label == args.emphasize:
            flight.color, flight.linestyle, flight.linewidth = "magenta", "-", 2.4
        flights.append(flight)

    output = plot_standard_figure(flights, args.title, args.output)
    print(f"wrote {output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
