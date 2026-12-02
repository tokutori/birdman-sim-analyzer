#!/usr/bin/env python3
"""Extracts the 24th-generation "Ray" flight (TORICA 25th_Analysis,
FlightLogs/2024_Ray.xlsx) into the analyzer's generic aligned-log CSV.

Data policy: the xlsx stays in TORICA's repository cache (see
scripts/fetch-torica-data.sh); this script only reads it there and writes
the aligned CSV to the path given as argument (outside this repository).

Method (same definitions as the 25th Ryukai analysis):
- Altitude: Sheet1's lake-relative pressure altitude plus the team's own
  +2.107 m offset (Sheet2's fused pressure+ultrasonic estimate, offset
  variant, equals the Sheet1 column plus this constant and reads ~0 at
  water contact). The pressure column is noisy (+-1 m at 18 Hz), so the
  altitude and the airspeed are centred-moving-averaged over 0.5 s.
- Platform exit: the underside ultrasonic range sits at deck distance
  (0.8 m falling to 0.28 m along the sloped deck) and jumps to its 10 m
  saturation when the deck disappears; the exit time is the midpoint of
  the last deck reading and the first saturated reading. Cross-checks
  (printed, not used): GPS track distance reaching the 10 m deck length,
  and the airspeed integral reaching 10 m.
- The series starts at the exit with the on-deck mean altitude (the
  smoothed value at the exit instant is contaminated by the post-exit
  pressure plunge) and is truncated at water contact, identified by
  the ultrasonic range reaching 0.00 m and staying there (file
  t = 40.63 s; the team's Sheet2 window ends at 40.97 s). Sheet1's
  pressure plunge after file t = 41.0 s is a post-contact sensor
  artifact and is excluded.

Usage:
    scripts/extract-ray-log.py [cache-dir] [out-csv]
cache-dir defaults to $TORICA_DATA_DIR, then to ~/workspace/torica-logs.
Requires python3 with openpyxl.
"""

import bisect
import csv
import json
import math
import os
import sys

import openpyxl

TEAM_ALTITUDE_OFFSET_M = 2.107
DECK_LENGTH_M = 10.0
SMOOTH_SECONDS = 0.5


def moving_average(times, values, width_s):
    out = []
    for i, t in enumerate(times):
        lo = bisect.bisect_left(times, t - width_s / 2.0)
        hi = bisect.bisect_right(times, t + width_s / 2.0)
        seg = [v for v in values[lo:hi] if v is not None]
        out.append(sum(seg) / len(seg) if seg else None)
    return out


def main():
    cache = sys.argv[1] if len(sys.argv) > 1 else os.environ.get(
        "TORICA_DATA_DIR", os.path.expanduser("~/workspace/torica-logs")
    )
    out_csv = sys.argv[2] if len(sys.argv) > 2 else "/tmp/ray_aligned.csv"
    path = os.path.join(cache, "25th_Analysis", "FlightLogs", "2024_Ray.xlsx")
    wb = openpyxl.load_workbook(path, data_only=True, read_only=True)
    rows = [r for r in wb["Sheet1"].iter_rows(values_only=True)][1:]
    rows = [r for r in rows if r[2] is not None]
    t = [r[2] for r in rows]
    accx = [r[3] for r in rows]
    pitch = [r[7] for r in rows]
    lake = [r[12] for r in rows]
    urm = [r[13] for r in rows]
    spd = [r[14] for r in rows]
    lat = [r[16] for r in rows]
    lon = [r[17] for r in rows]

    # --- platform exit from the ultrasonic deck jump ---
    exit_idx = None
    for i in range(1, len(rows)):
        if t[i] > 2.0 and urm[i] is not None and urm[i] >= 9.9:
            if all(u is not None and u >= 9.9 for u in urm[i : i + 5]):
                exit_idx = i
                break
    if exit_idx is None:
        raise SystemExit("ultrasonic deck jump not found")
    exit_t = 0.5 * (t[exit_idx - 1] + t[exit_idx])

    # Cross-check 1: GPS track distance from the Go point reaching 10 m.
    i_go = bisect.bisect_left(t, 0.0)
    gps_cross = None
    cum = 0.0
    for i in range(i_go + 1, len(rows)):
        north = math.radians(lat[i] - lat[i - 1]) * 6_371_000.0
        east = math.radians(lon[i] - lon[i - 1]) * 6_371_000.0 * math.cos(
            math.radians(lat[i_go])
        )
        cum += math.hypot(north, east)
        if cum >= DECK_LENGTH_M:
            gps_cross = t[i]
            break
    # Cross-check 2: airspeed integral from Go (raw, and with the
    # stationary SDP reading 1.20 m/s removed as the ground-speed form).
    spd_cross = {}
    for name, offset in (("raw", 0.0), ("stationary-removed", 1.20)):
        dist = 0.0
        cross = None
        for i in range(i_go, len(rows) - 1):
            dist += max(0.0, spd[i] - offset) * (t[i + 1] - t[i])
            if dist >= DECK_LENGTH_M:
                cross = t[i]
                break
        spd_cross[name] = cross
    # Cross-check 3: longitudinal-accel signature. Mean accx in the
    # running second before the jump vs the second after (the deck
    # constraint disappears); reported for the record.
    before = [a for tt, a in zip(t, accx) if exit_t - 1.0 <= tt < exit_t]
    after = [a for tt, a in zip(t, accx) if exit_t <= tt < exit_t + 1.0]
    accx_before = sum(before) / len(before)
    accx_after = sum(after) / len(after)

    alt = [v + TEAM_ALTITUDE_OFFSET_M if v is not None else None for v in lake]
    alt_s = moving_average(t, alt, SMOOTH_SECONDS)
    spd_s = moving_average(t, spd, SMOOTH_SECONDS)
    pitch_s = moving_average(t, pitch, SMOOTH_SECONDS)

    deck_alt = [
        a for tt, a in zip(t, alt) if exit_t - 1.5 <= tt <= exit_t - 0.5
    ]
    exit_altitude = sum(deck_alt) / len(deck_alt)
    exit_speed = spd_s[exit_idx]
    exit_pitch_deg = pitch_s[exit_idx]

    # --- water contact: ultrasonic range reaches zero and stays ---
    contact_idx = None
    for i in range(exit_idx, len(rows) - 3):
        if t[i] > exit_t + 20.0 and urm[i] is not None and urm[i] <= 0.01:
            if all(u is not None and u <= 0.01 for u in urm[i : i + 3]):
                contact_idx = i
                break
    if contact_idx is None:
        raise SystemExit("water contact (ultrasonic zero) not found")
    contact_t = t[contact_idx]

    # --- aligned series ---
    series = [(0.0, exit_altitude, exit_speed, 0.0)]
    distance = 0.0
    for i in range(exit_idx, len(rows)):
        if t[i] > contact_t:
            break
        if i > exit_idx:
            north = math.radians(lat[i] - lat[i - 1]) * 6_371_000.0
            east = (
                math.radians(lon[i] - lon[i - 1])
                * 6_371_000.0
                * math.cos(math.radians(lat[exit_idx]))
            )
            distance += math.hypot(north, east)
        if alt_s[i] is None or spd_s[i] is None:
            continue
        series.append((t[i] - exit_t, alt_s[i], spd_s[i], distance))

    with open(out_csv, "w", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(["t_s", "altitude_m", "airspeed_mps", "distance_m"])
        for row in series:
            writer.writerow([f"{row[0]:.3f}", f"{row[1]:.3f}", f"{row[2]:.3f}", f"{row[3]:.1f}"])

    pitch_after = [
        (tt - exit_t, p) for tt, p in zip(t, pitch_s) if exit_t <= tt <= exit_t + 6.0
    ]
    pitch_max_t, pitch_max = max(pitch_after, key=lambda p: p[1])
    summary = {
        "exit_file_t_s": round(exit_t, 3),
        "exit_bracket_file_t_s": [t[exit_idx - 1], t[exit_idx]],
        "gps_10m_crossing_file_t_s": gps_cross,
        "airspeed_integral_10m_file_t_s": spd_cross,
        "accx_mean_1s_before_exit": round(accx_before, 2),
        "accx_mean_1s_after_exit": round(accx_after, 2),
        "exit_airspeed_mps": round(exit_speed, 2),
        "exit_altitude_m": round(exit_altitude, 2),
        "exit_pitch_deg": round(exit_pitch_deg, 1),
        "pullup_pitch_max_deg": round(pitch_max, 1),
        "pullup_pitch_max_at_aligned_s": round(pitch_max_t, 2),
        "series_samples": len(series),
        "series_end_aligned_s": round(series[-1][0], 2),
        "final_distance_m": round(series[-1][3], 1),
        "water_contact_file_t_s": round(contact_t, 3),
    }
    print(json.dumps(summary, indent=2))
    print(f"wrote {out_csv}", file=sys.stderr)


if __name__ == "__main__":
    main()
