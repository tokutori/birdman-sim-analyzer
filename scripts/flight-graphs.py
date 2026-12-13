#!/usr/bin/env python3
"""Superseded by tools/plot/compare.py for general comparisons;
kept for the fixed revision/damper figure set below.

Distance-axis flight graphs: all state-feedback revisions,
the latest revision alone, and the human-CG + elevator damper
comparison.

Each figure is a multi-panel plot against horizontal distance
(displacement): altitude, airspeed, alpha (with alpha_hat
dashed where it differs), sink rate, drag breakdown (induced /
profile / total, overlaid lines, not stacked) and mechanical
energy breakdown (kinetic / potential / total, overlaid).

Usage: scripts/flight-graphs.py [suffix]
Writes ~/workspace/flight-graphs/<name>-<suffix>.png with a
fresh suffix per regeneration (same-name overwrite serves
stale cached images). Default suffix is today's date.
"""

import csv
import datetime
import pathlib
import subprocess
import sys
import tempfile

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

REPO = pathlib.Path(__file__).resolve().parent.parent
BINARY = REPO / "target" / "release" / "birdman-sim-analyzer"
OUT_DIR = pathlib.Path.home() / "workspace" / "flight-graphs"
MASS_KG = 104.0
GRAVITY = 9.80665

CUSTOM_EXIT = [
    "--custom-exit",
    "--exit-speed", "8.0",
    "--exit-altitude", "11.0",
    "--exit-pitch-deg", "-5",
    "--headwind", "2",
]


def run_flight(label, args, work_dir):
    out_dir = work_dir / label.replace("/", "_")
    out_dir.mkdir(parents=True, exist_ok=True)
    result = subprocess.run(
        [str(BINARY), *CUSTOM_EXIT, *args, "--out-dir", str(out_dir)],
        capture_output=True, text=True, check=True,
    )
    csvs = sorted(out_dir.glob("sim-*.csv"))
    if not csvs:
        raise RuntimeError(f"no CSV for {label}: {result.stdout}")
    with open(csvs[0]) as handle:
        rows = list(csv.DictReader(handle))
    series = {key: [float(row[key]) for row in rows] for key in rows[0]}
    distance = series["distance_m"][-1]
    return label, series, distance


def plot_figure(path, title, flights):
    fig, axes = plt.subplots(3, 2, figsize=(15, 11), sharex=True)
    panels = [
        ("Altitude (m)", [("altitude_m", "-", None)]),
        ("Airspeed (m/s)", [("airspeed_mps", "-", None)]),
        ("Alpha / alpha_hat (deg)", [("alpha_deg", "-", None), ("alpha_hat_deg", "--", None)]),
        ("Sink rate (m/s)", [("sink_mps", "-", None)]),
        (
            "Drag breakdown (N, overlaid)",
            [("induced_drag_n", "-", "induced"), ("profile_drag_n", "-", "profile"),
             ("drag_n", "-", "total")],
        ),
        ("Mechanical energy (kJ, overlaid)", []),  # filled below
    ]
    colors = plt.rcParams["axes.prop_cycle"].by_key()["color"]
    for axis, (ylabel, columns) in zip(axes.flat, panels):
        for index, (label, series, distance) in enumerate(flights):
            color = colors[index % len(colors)]
            x = series["distance_m"]
            if ylabel.startswith("Mechanical"):
                ke = [0.5 * MASS_KG * v * v / 1000.0 for v in series["airspeed_mps"]]
                pe = [MASS_KG * GRAVITY * h / 1000.0 for h in series["altitude_m"]]
                total = [a + b for a, b in zip(ke, pe)]
                for values, style, name in [(ke, "-", "KE"), (pe, "-", "PE"), (total, "-", "KE+PE")]:
                    axis.plot(x, values, style, color=color, alpha=0.55, linewidth=1.1,
                              label=f"{label} {name}" if len(flights) == 1 else (name if index == 0 else None))
            else:
                for column, style, name in columns:
                    axis.plot(
                        x, series[column], style, color=color,
                        alpha=0.85 if name is None else 0.55,
                        linewidth=1.2,
                        label=(f"{label} ({distance:.0f} m)" if name is None and style == "-"
                               else (f"{label} {name}" if len(flights) == 1 and name else (name if index == 0 else None))),
                    )
        axis.set_ylabel(ylabel)
        axis.grid(True, alpha=0.3)
        axis.legend(fontsize=7, loc="best")
    for axis in axes[-1]:
        axis.set_xlabel("Horizontal distance / displacement (m)")
    fig.suptitle(title)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)
    print(f"wrote {path}")


def main():
    suffix = sys.argv[1] if len(sys.argv) > 1 else datetime.date.today().strftime("%Y%m%d")
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    revisions = [
        "sf-v1-initial", "sf-v2-ease-out-flare", "sf-v3-wind-schedule",
        "sf-v4-exponential-flare", "sf-v5-transient-smoothing",
        "sf-rejected-smoothstep", "sf-rejected-pre-deceleration",
        "sf-rejected-tailwind-correction",
    ]
    with tempfile.TemporaryDirectory() as tmp:
        work = pathlib.Path(tmp)
        all_revisions = [
            run_flight(rev, ["--controller", rev], work) for rev in revisions
        ]
        plot_figure(
            OUT_DIR / f"all-revisions-review-fixes-{suffix}.png",
            "All state-feedback revisions, ideal observation, custom exit "
            "(8.0 m/s, 11.0 m, -5 deg, headwind 2 m/s)",
            all_revisions,
        )
        latest = [run_flight("sf-v5", ["--controller", "sf-v5-transient-smoothing"], work)]
        plot_figure(
            OUT_DIR / f"latest-sf-v5-review-fixes-{suffix}.png",
            "Latest revision sf-v5 only, ideal observation, custom exit",
            latest,
        )
        damper = [
            run_flight("A human CG only", ["--controller", "cg-human-tuned",
                                            "--realworld", "stage2"], work),
            run_flight("B Kq=0.1", ["--controller", "cg-human-damper",
                                     "--tune", "damper-kq=0.1",
                                     "--realworld", "stage2"], work),
            run_flight("B Kq=0.2", ["--controller", "cg-human-damper",
                                     "--tune", "damper-kq=0.2",
                                     "--realworld", "stage2"], work),
            run_flight("C Kq=0.1 hp1s", ["--controller", "cg-human-damper",
                                          "--tune", "damper-kq=0.1",
                                          "--tune", "damper-hp-tau=1.0",
                                          "--realworld", "stage2"], work),
            run_flight("C Kq=0.2 hp1s", ["--controller", "cg-human-damper",
                                          "--tune", "damper-kq=0.2",
                                          "--tune", "damper-hp-tau=1.0",
                                          "--realworld", "stage2"], work),
            run_flight("B Kq=0.2 no-play", ["--controller", "cg-human-damper",
                                             "--tune", "damper-kq=0.2",
                                             "--realworld", "stage2",
                                             "--backlash-scale", "0"], work),
        ]
        plot_figure(
            OUT_DIR / f"human-damper-stage2-{suffix}.png",
            "Human CG + elevator pitch-rate damper, stage2 "
            "(backlash 0.5 deg half-width unless no-play)",
            damper,
        )


if __name__ == "__main__":
    main()
