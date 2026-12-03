"""Offline force-cycle/count diagnostic. Never chooses hardware calibration.

Run with one or more recorded CSV paths. Saves a JSON and a comparison figure
beside this script; the original captures and firmware are never modified.
"""
import argparse
import json
from pathlib import Path
import sys

import matplotlib.pyplot as plt
import numpy as np
from scipy.signal import savgol_filter

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from dyno_analysis import Settings, analyze, load_data, sample_times


def force_events(t, force, counts, threshold, skip_s=3., trim_s=1.):
    # Smooth only the event locator (~0.15 s); never the force used in F-V.
    smoothed = savgol_filter(force, 51, 3)
    idx = np.flatnonzero((smoothed[:-1] < threshold) & (smoothed[1:] >= threshold))
    alpha = (threshold-smoothed[idx])/(smoothed[idx+1]-smoothed[idx])
    event_t = t[idx]+alpha*(t[idx+1]-t[idx])
    event_counts = counts[idx]+alpha*(counts[idx+1]-counts[idx])
    use = (event_t >= skip_s) & (event_t <= t[-1]-trim_s)
    return event_t[use], event_counts[use]


def inspect_capture(path):
    df = load_data(path)
    t, _ = sample_times(df)
    force, counts = df.Force_lbf.to_numpy(float), df.Enc_Raw.to_numpy(float)
    original, _, report = analyze(df)
    alternative, _, alternative_report = analyze(df, Settings(
        recompute_motion=True, encoder_cpr=8000, upper_height=28,
        upper_offset=0, gear_ratio=20, phase_offset_deg=0))
    window = (t >= 3) & (t <= t[-1]-1)
    low, high = np.percentile(force[window], [5, 95])
    events = []
    for fraction in (.3, .5, .7):
        threshold = low+fraction*(high-low)
        event_t, event_counts = force_events(t, force, counts, threshold)
        if len(event_t) < 3:
            continue
        signed_intervals = np.diff(event_counts)
        intervals = abs(signed_intervals)
        phases = {}
        for cpr in (8192, 8000):
            phase = event_counts/(cpr*20)*360
            # The same event one force cycle later should recur one crank turn
            # later. Subtract complete turns to expose cumulative phase drift.
            drift = phase-phase[0]-np.sign(np.median(signed_intervals))*360*np.arange(len(phase))
            phases[str(cpr)] = dict(phase_deg=(phase % 360).tolist(),
                drift_from_first_event_deg=drift.tolist(),
                total_drift_deg=float(drift[-1]),
                mean_drift_per_force_cycle_deg=float(drift[-1]/(len(drift)-1)))
        events.append(dict(threshold_lbf=float(threshold), threshold_fraction=float(fraction),
            event_time_s=event_t.tolist(), event_counts=event_counts.tolist(),
            counts_per_force_cycle=intervals.tolist(),
            median_counts_per_force_cycle=float(np.median(intervals)),
            implied_motor_counts_per_rev_if_one_force_cycle_per_crank_turn=float(np.median(intervals)/20),
            candidate_phases=phases))
    if not events:
        raise ValueError(f"Not enough repeated force crossings in {path}")
    result = dict(file=str(path),
        method="Interpolated rising force crossings at 30/50/70% of trimmed 5th-95th percentile force span; Savitzky-Golay smoothing only for event detection; initial 3 s and final 1 s excluded.",
        limitation="Indirect force-repetition diagnostic, not a physical encoder calibration. Assumes 20:1 gearbox and one repeating force cycle per crank turn. Cannot distinguish programmed resolution, lost counts or ratio error without physical reference.",
        force_range_lbf=[float(force.min()), float(force.max())],
        original_columns_preserved=bool(original[df.columns].equals(df)),
        force_samples_identical_both_candidates=bool(np.array_equal(force, original.Analysis_Force_lbf) and
                                                     np.array_equal(force, alternative.Analysis_Force_lbf)),
        quality={k: report[k] for k in ("valid_fv_samples", "missing_adc_conversions_between_rows", "large_gaps", "invalid_force_rows", "duplicate_timestamps")},
        crossings=events, original_fv_models=report["fv_models"], candidate_8000_fv_models=alternative_report["fv_models"])
    return result, original, alternative


def plot_comparison(result, original, alternative, output):
    fig, axes = plt.subplots(2, 2, figsize=(12, 8), constrained_layout=True)
    event = min(result["crossings"], key=lambda e: abs(e["threshold_fraction"]-.5))
    for cpr, color in ((8192, "#dc2626"), (8000, "#059669")):
        phases = event["candidate_phases"][str(cpr)]
        axes[0, 0].plot(event["event_time_s"], phases["drift_from_first_event_deg"], "o-",
                       color=color, label=f"{cpr} counts/motor rev")
    axes[0, 0].set(xlabel="Time (s)", ylabel="Drift from first event (degrees)",
                  title="Force event vs calculated crank phase")
    axes[0, 0].legend(fontsize=9)
    axes[0, 1].plot(original.Analysis_Time_s, original.Analysis_Force_lbf, lw=.8)
    axes[0, 1].axhline(event["threshold_lbf"], color="0.5", ls="--", label="Repeated force crossing")
    axes[0, 1].plot(event["event_time_s"], np.full(len(event["event_time_s"]), event["threshold_lbf"]), "o", ms=4)
    axes[0, 1].set(xlabel="Time (s)", ylabel="Recorded axial force (lbf)",
                  title="Identical force data for both motion scales")
    axes[0, 1].legend(fontsize=9)
    for ax, data, title in zip(axes[1], (original, alternative),
                              ("Recorded firmware motion: 8192 counts", "Candidate motion: 8000 counts; verify physically")):
        used = data.Analysis_Used_FV.to_numpy() == 1
        v, f = data.Analysis_Velocity_in_s.to_numpy()[used], data.Analysis_Force_lbf.to_numpy()[used]
        time = data.Analysis_Time_s.to_numpy()[used]
        dots = ax.scatter(v, f, c=time, cmap="viridis", s=3, alpha=.45, rasterized=True)
        ax.set(xlabel="Signed axial velocity (in/s)", ylabel="Recorded axial force (lbf)", title=title)
    fig.colorbar(dots, ax=list(axes[1]), label="Time within capture (s)", shrink=.85)
    for ax in axes.flat:
        ax.grid(alpha=.2)
        ax.axhline(0, color="0.4", lw=.5)
    fig.suptitle(Path(result["file"]).stem+" | Offline phase/count comparison", fontsize=12)
    fig.supxlabel("No force offsets, clipping, sign changes or phase optimization. 8000-count result is a calibration candidate.", fontsize=9)
    fig.savefig(output, dpi=150)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("captures", type=Path, nargs="+")
    args = parser.parse_args()
    results = []
    for path in args.captures:
        result, original, alternative = inspect_capture(path)
        results.append(result)
        event = min(result["crossings"], key=lambda e: abs(e["threshold_fraction"]-.5))
        print(f"{path.name}: median {event['median_counts_per_force_cycle']:.1f} counts/force cycle; "
              f"implied motor counts {event['implied_motor_counts_per_rev_if_one_force_cycle_per_crank_turn']:.1f}")
        for cpr in (8192, 8000):
            phases = event['candidate_phases'][str(cpr)]
            print(f"  {cpr}: drift {phases['total_drift_deg']:.2f} degrees in {len(event['event_time_s'])-1} cycles")
        plot_comparison(result, original, alternative, Path(__file__).parent/(path.stem+"_phase_comparison.png"))
    (Path(__file__).parent/"oct06_phase_diagnosis.json").write_text(
        json.dumps(results, indent=2, allow_nan=False), encoding="utf-8")


if __name__ == "__main__":
    main()
