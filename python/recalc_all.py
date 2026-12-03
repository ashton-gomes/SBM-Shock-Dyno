#!/usr/bin/env python3
"""Re-run the analysis on every raw dyno capture with the current settings.

python recalc_all.py                       # default folders, output analysis/recalc_<date>/
python recalc_all.py --output-dir out  some/folder other.csv

Writes the usual per-test files plus summary.csv (one row per test: speed,
peak-speed forces, fitted low/high-speed c and knee, warnings). Raw CSVs are
only read, never changed. Duplicate file names (e.g. copies in
"offline plotter") are processed once. Captures with no recorded crank zero
(April-May 2026 firmware) get an estimated zero, flagged in each report.
"""
import argparse
from datetime import date
from pathlib import Path
import sys

import pandas as pd
from dyno_analysis import add_analysis_arguments, process_file

HERE = Path(__file__).resolve().parent
DEFAULT_SOURCES = [HERE, HERE / "Old_tests", HERE / "offline plotter", HERE.parent / "Senior Design"]
DERIVED = ("_filtered", "_fv_", "_analysis", "_curve", "_quality")


def raw_captures(sources):
    found = {}
    for source in (Path(p).resolve() for p in sources):
        paths = [source] if source.is_file() else sorted(source.glob("dyno_test_*.csv"))
        for path in paths:
            if not any(tag in path.stem for tag in DERIVED):
                found.setdefault(path.name, path)
    return sorted(found.values(), key=lambda p: p.name)


def summary_row(path, report):
    row = dict(test=path.stem, folder=str(path.parent.relative_to(HERE.parent)),
               duration_s=report["duration_s"], crank_hz=report["crank_frequency_hz"],
               fv_samples=report["valid_fv_samples"], fv_half=report.get("fv_half"),
               gas_offset=report["settings"]["gas_offset"],
               stiffness_lbf_per_in=(report.get("force_velocity_lag") or {}).get("position_stiffness_lbf_per_in"),
               static_force_lbf=(report.get("reversal_offset") or {}).get("offset_lbf"),
               missing_adc=report["missing_adc_conversions_between_rows"],
               rebound_force_positive=(report.get("force_velocity_lag") or {}).get(
                   "force_increases_with_extension_velocity"),
               zero_estimated="ESTIMATED" in report["motion_source"])
    for branch, point in (report.get("peak_velocity_points") or {}).items():
        row[f"{branch}_peak_speed_in_s"] = point["peak_speed_in_s"]
        row[f"{branch}_force_at_peak_lbf"] = point["force_lbf"]
        row[f"{branch}_fade_pct"] = (100*(point["last_stroke_force_lbf"]-point["first_stroke_force_lbf"])
                                     / abs(point["first_stroke_force_lbf"])
                                     if point["first_stroke_force_lbf"] else None)
    for branch, fit in report["fv_models"].items():
        row[f"{branch}_model"] = fit["model"]
        row[f"{branch}_c_low"] = fit.get("low_speed_c_lbf_s_per_in", fit.get("c_lbf_s_per_in"))
        row[f"{branch}_c_high"] = fit.get("high_speed_c_lbf_s_per_in")
        row[f"{branch}_knee_in_s"] = fit.get("knee_speed_in_s")
        row[f"{branch}_r2"] = fit["r_squared_medians"]
    validation = report.get("validation", [])
    row["check_warnings"] = "; ".join(v["check"] for v in validation if v["status"] == "warn")
    return row


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("sources", nargs="*", help="CSV files or folders (default: project test folders)")
    add_analysis_arguments(parser)
    parser.set_defaults(estimate_phase=True)   # old captures have no recorded crank zero
    args = parser.parse_args()
    args.output_dir = args.output_dir or HERE / "analysis" / f"recalc_{date.today():%Y-%m-%d}"
    rows = []
    for path in raw_captures(args.sources or DEFAULT_SOURCES):
        print(f"\n=== {path.name}", flush=True)
        try:
            report = process_file(str(path), args)
            rows.append(summary_row(path, report))
        except (ValueError, KeyError, OSError) as exc:
            print(f"SKIPPED: {exc}")
            rows.append(dict(test=path.stem, folder=str(path.parent.relative_to(HERE.parent)),
                             error=str(exc)))
    summary = pd.DataFrame(rows)
    summary.to_csv(Path(args.output_dir) / "summary.csv", index=False)
    print(f"\n{len(rows)} tests; summary: {Path(args.output_dir) / 'summary.csv'}")


if __name__ == "__main__":
    sys.exit(main())
