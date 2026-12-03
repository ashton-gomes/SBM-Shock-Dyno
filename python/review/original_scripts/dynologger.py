#!/usr/bin/env python3
"""
Shock Dynamometer - Serial Logger & Plotter (Digressive Fit Revision)
=============================================
Stony Brook Motorsports | Teensy 4.1 + ADS1220 + AMT133Q-V

Usage:
    python dyno_logger.py                        # auto-detect COM port
    python dyno_logger.py --port COM5            # specify port
    python dyno_logger.py --plot data.csv        # plot existing CSV
    python dyno_logger.py --plot data.csv --raw  # raw plots only

Dependencies:
    pip install pyserial matplotlib pandas numpy scipy
"""

import argparse
import sys
import os
import time
from datetime import datetime
import threading
import warnings
warnings.filterwarnings("ignore", category=RuntimeWarning)

import serial
import serial.tools.list_ports
import pandas as pd
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.gridspec import GridSpec

try:
    from scipy.signal import butter, filtfilt, savgol_filter
    HAS_SCIPY = True
except ImportError:
    HAS_SCIPY = False

# =================================================================
#  MACHINE GEOMETRY
# =================================================================
CRANK_RADIUS_IN    = 2.0    
L_CRANK_TO_TOP_IN  = 22.0   
GEAR_RATIO         = 20     
ENC_CPR            = 8192   

ENC_COUNTS_PER_CRANK_REV = ENC_CPR * GEAR_RATIO   
SHOCK_LEN_MAX_IN  = L_CRANK_TO_TOP_IN + CRANK_RADIUS_IN  
SHOCK_LEN_MIN_IN  = L_CRANK_TO_TOP_IN - CRANK_RADIUS_IN  
SHOCK_TRAVEL_IN   = SHOCK_LEN_MAX_IN - SHOCK_LEN_MIN_IN  

# =================================================================
#  FILTER DEFAULTS
# =================================================================
FORCE_LP_CUTOFF_HZ    = 20.0
VELOCITY_LP_CUTOFF_HZ = 10.0
STEADY_STATE_SKIP_S   = 3.0
STEADY_STATE_END_S    = 1.0

COLUMN_NAMES = [
    "Time_ms", "Elapsed_ms", "Enc_Raw", "Enc_Deg", "Enc_Rad",
    "Revolutions", "RPM", "ADC_Raw", "Force_lbf",
    "Force_Corrected_lbf", "VFD_Freq_Setting",
]

# =================================================================
#  GEOMETRY FUNCTIONS
# =================================================================

def crank_angle_from_encoder(enc_counts, enc_counts_per_crank_rev=ENC_COUNTS_PER_CRANK_REV):
    return (enc_counts / enc_counts_per_crank_rev) * 2.0 * np.pi

def shock_length(theta, R=CRANK_RADIUS_IN, L=L_CRANK_TO_TOP_IN):
    return np.sqrt(R**2 + L**2 + 2.0 * L * R * np.cos(theta))

def shock_displacement(theta, R=CRANK_RADIUS_IN, L=L_CRANK_TO_TOP_IN):
    return (L + R) - shock_length(theta, R, L)

def shock_velocity_analytical(theta, omega_crank, R=CRANK_RADIUS_IN, L=L_CRANK_TO_TOP_IN):
    d = shock_length(theta, R, L)
    return (L * R * np.sin(theta) * omega_crank) / d

def shock_angle_from_vertical(theta, R=CRANK_RADIUS_IN, L=L_CRANK_TO_TOP_IN):
    d = shock_length(theta, R, L)
    return np.arcsin(np.clip(R * np.sin(theta) / d, -1.0, 1.0))

def cosine_correction(theta, R=CRANK_RADIUS_IN, L=L_CRANK_TO_TOP_IN):
    d = shock_length(theta, R, L)
    return (L + R * np.cos(theta)) / d

# =================================================================
#  SERIAL & CAPTURE
# =================================================================

def find_teensy_port():
    ports = serial.tools.list_ports.comports()
    for p in ports:
        desc = (p.description or "").lower()
        mfr  = (p.manufacturer or "").lower()
        if "teensy" in desc or "pjrc" in mfr or "usb serial" in desc:
            return p.device
    if ports: return ports[0].device
    return None

def capture_test(port, baud=115200):
    print(f"Opening {port} at {baud} baud...")
    ser = serial.Serial(port, baud, timeout=1)
    time.sleep(2)

    def read_keyboard_and_send():
        while True:
            cmd = sys.stdin.readline()
            if cmd: ser.write(cmd.encode("utf-8"))

    threading.Thread(target=read_keyboard_and_send, daemon=True).start()
    capturing, csv_lines, header, filename = False, [], None, None

    print("Connected. Waiting for test data...\nPress Ctrl+C to quit.\n" + "="*60)
    try:
        while True:
            raw = ser.readline()
            if not raw: continue
            line = raw.decode("utf-8", errors="replace").rstrip("\r\n")
            print(line)

            if "CSV DATA START" in line:
                capturing, csv_lines, header = True, [], None
                filename = f"dyno_test_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv"
                print(f"\n>>> Capturing to {filename}...\n")
                continue

            if "CSV DATA END" in line:
                capturing = False
                if csv_lines and filename:
                    with open(filename, "w") as f:
                        if header: f.write(header + "\n")
                        f.write("\n".join(csv_lines) + "\n")
                    print(f"\n>>> Saved {len(csv_lines)} samples to {filename}")
                    return csv_lines, header, filename
                continue

            if capturing:
                if header is None and line.startswith("Time_ms"): header = line
                elif line and (line[0].isdigit() or line[0] == "-"): csv_lines.append(line)
    except KeyboardInterrupt:
        print("\n\nInterrupted.")
        sys.exit(0)
    finally:
        ser.close()
    return [], None, None

def load_data(filepath):
    df = pd.read_csv(filepath)
    if list(df.columns)[0] != "Time_ms" and df.shape[1] == len(COLUMN_NAMES):
        df = pd.read_csv(filepath, header=None, names=COLUMN_NAMES)
    df["Elapsed_s"] = df["Elapsed_ms"] / 1000.0
    return df

# =================================================================
#  SIGNAL PROCESSING, PHASE ALIGNMENT & BI-LINEAR FIT
# =================================================================

def _infer_fs(df):
    dt_ms = np.median(np.diff(df["Elapsed_ms"].values))
    return 1000.0 / max(dt_ms, 0.1)

def _lowpass(signal, cutoff_hz, fs, order=2):
    nyq  = fs / 2.0
    norm = min(cutoff_hz / nyq, 0.90)
    if norm <= 0 or len(signal) < 10: return signal.copy()
    for o in range(order, 0, -1):
        try:
            b, a = butter(o, norm, btype="low")
            if len(signal) > 3 * o: return filtfilt(b, a, signal)
        except: continue
    return signal.copy()

def _savgol(signal, fs, window_s=0.3, polyorder=3):
    if not HAS_SCIPY: return signal.copy()
    window_samples = max(int(fs * window_s) | 1, polyorder + 2)
    if window_samples % 2 == 0: window_samples += 1
    if len(signal) < window_samples: return signal.copy()
    try: return savgol_filter(signal, window_samples, polyorder)
    except: return signal.copy()

def _interpolate_stale(force):
    force = np.asarray(force, dtype=float).copy()
    stale = force == 0.0
    if stale.sum() == 0: return force, 0
    vi, si = np.where(~stale)[0], np.where(stale)[0]
    if len(vi) >= 2: force[si] = np.interp(si, vi, force[vi])
    return force, int(stale.sum())

def _apply_phase_shift(signal_array, fs, shift_ms):
    """Pulls the signal backward in time to correct hardware lag."""
    shift_samples = int(round(shift_ms * (fs / 1000.0)))
    if shift_samples == 0: return signal_array.copy()
    if shift_samples > 0:
        return np.pad(signal_array[shift_samples:], (0, shift_samples), mode='edge')
    return np.pad(signal_array[:-abs(shift_samples)], (abs(shift_samples), 0), mode='edge')

def _auto_phase_align(velocity, force, fs, max_shift_ms=200.0):
    """Finds exact phase shift by minimizing the hysteresis loop area. Capped at 200ms to allow for large gear backlash."""
    best_shift, min_area = 0.0, float('inf')
    for shift in np.arange(0.0, max_shift_ms, 0.5):
        f_shift = _apply_phase_shift(force, fs, shift)
        area = 0.5 * np.abs(np.dot(velocity, np.roll(f_shift, 1)) - np.dot(f_shift, np.roll(velocity, 1)))
        if area < min_area:
            min_area, best_shift = area, shift
    return best_shift

def _remove_drift(force, theta_crank):
    theta_mod  = np.mod(theta_crank, 2 * np.pi)
    wrap_idx   = np.where(np.diff(theta_mod) < -np.pi)[0] + 1
    boundaries = np.concatenate([[0], wrap_idx, [len(force)]])
    out = force.copy()
    for i in range(len(boundaries) - 1):
        s, e = boundaries[i], boundaries[i + 1]
        if e - s > 2: out[s:e] -= np.mean(force[s:e])
    return out

def _reject_outliers(v, f, sigma=2.5):
    if len(v) < 20: return v, f
    trend = pd.Series(f).rolling(15, center=True, min_periods=1).median().values
    residual, std = f - trend, np.std(f - trend)
    if std < 1e-6: return v, f
    mask = np.abs(residual) < sigma * std
    return v[mask], f[mask]

def _bin_fv_afco(velocity, force, num_bins=35, min_count=3):
    """AFCO-style Binning: Absolute Velocity on X, Split Force on Y"""
    v_lim = np.percentile(np.abs(velocity), 98)
    if v_lim <= 0: return pd.DataFrame(), pd.DataFrame()
    
    edges = np.linspace(0, v_lim, num_bins + 1)
    centers = 0.5 * (edges[:-1] + edges[1:])
    
    def process_half(v_mask, is_rebound):
        v_sub, f_sub = np.abs(velocity[v_mask]), force[v_mask]
        idx = np.clip(np.digitize(v_sub, edges) - 1, 0, num_bins - 1)
        records = []
        for i in range(num_bins):
            m = idx == i
            if m.sum() >= min_count:
                med_f = np.median(f_sub[m])
                # AFCO Style: Rebound is Positive Y, Compression is Negative Y
                val = np.abs(med_f) if is_rebound else -np.abs(med_f)
                records.append({"Abs_Velocity": centers[i], "Force_lbf": val})
        df = pd.DataFrame(records)
        if len(df) > 5:
            df["Force_Smooth"] = _savgol(df["Force_lbf"].values, fs=1.0, window_s=4, polyorder=2)
        elif not df.empty:
            df["Force_Smooth"] = df["Force_lbf"]
        return df

    comp_df = process_half(velocity > 0, is_rebound=False)
    reb_df = process_half(velocity < 0, is_rebound=True)
    return comp_df, reb_df

def _fit_digressive(v, f):
    """
    Dynamically finds the optimal knee point and fits a continuous piecewise 
    bi-linear function (Low-Speed and High-Speed Damping).
    """
    if len(v) < 5: return None
    
    best_err = float('inf')
    best_params = None
    
    # Restrict knee search to ignore jagged noise near 0 (must be >= 0.8 in/s)
    valid_indices = [i for i, vel in enumerate(v) if 0.8 <= vel <= v[-3]]
    if not valid_indices:
        valid_indices = range(2, len(v) - 2)
        if not valid_indices: return None

    for i in valid_indices:
        vk = v[i]
        # Construct Continuous Piecewise matrix: 
        x1 = np.where(v < vk, v, vk)
        x2 = np.where(v < vk, 0, v - vk)
        
        A = np.vstack([x1, x2, np.ones(len(v))]).T
        try:
            c_low, c_high, b = np.linalg.lstsq(A, f, rcond=None)[0]
            f_pred = c_low * x1 + c_high * x2 + b
            err = np.sum((f - f_pred)**2)
            
            if err < best_err:
                best_err = err
                best_params = (vk, c_low, c_high, b)
        except:
            continue
            
    if best_params is None: return None
    vk, c_low, c_high, b = best_params
    return {'vk': vk, 'c_low': c_low, 'c_high': c_high, 'b': b, 'v_max': v[-1]}

def _add_digressive_plot(ax, fit, color, label_prefix):
    """Draws the dynamic bi-linear fit onto the AFCO curve."""
    if not fit: return
    vk, c_low, c_high, b, vmax = fit['vk'], fit['c_low'], fit['c_high'], fit['b'], fit['v_max']
    
    v_line = np.array([0, vk, vmax])
    f_line = np.array([b, c_low * vk + b, c_low * vk + c_high * (vmax - vk) + b])
    
    ax.plot(v_line, f_line, color=color, ls="--", lw=1.5, zorder=5,
            label=f"{label_prefix}: LSD={abs(c_low):.1f}, HSD={abs(c_high):.1f} (Knee @ {vk:.1f} in/s)")

# =================================================================
#  RAW PLOTS
# =================================================================

def plot_raw(df, filename):
    enc     = df["Enc_Raw"].values
    theta   = crank_angle_from_encoder(enc)
    disp    = shock_displacement(theta)
    cf      = cosine_correction(theta)

    fig = plt.figure(figsize=(14, 10))
    fig.suptitle(f"Shock Dynamometer (RAW) -- {os.path.basename(filename)}", fontsize=11, fontweight="bold")
    gs = GridSpec(2, 3, figure=fig, hspace=0.40, wspace=0.32)

    ax1 = fig.add_subplot(gs[0, 0])
    ax1.plot(df["Elapsed_s"], df["Force_lbf"] * cf, color="#2563EB", lw=0.8)
    ax1.set_title("Corrected Force vs Time"); ax1.grid(True, alpha=0.3)

    ax2 = fig.add_subplot(gs[0, 1])
    ax2.plot(df["Elapsed_s"], disp, color="#059669", lw=0.6)
    ax2.set_title("Shock Displacement"); ax2.grid(True, alpha=0.3)

    ax3 = fig.add_subplot(gs[0, 2])
    ax3.plot(df["Elapsed_s"], df["RPM"].values / GEAR_RATIO, color="#7C3AED", lw=0.8)
    ax3.set_title("Crank RPM"); ax3.grid(True, alpha=0.3)

    ax4 = fig.add_subplot(gs[1, 0])
    ax4.scatter(np.degrees(np.mod(theta, 2 * np.pi)), df["Force_lbf"] * cf, s=2, alpha=0.3, color="#2563EB")
    ax4.set_title("Force vs Crank Angle"); ax4.grid(True, alpha=0.3)

    ax5 = fig.add_subplot(gs[1, 1])
    ax5.scatter(disp, df["Force_lbf"] * cf, s=2, alpha=0.3, color="#2563EB")
    ax5.set_title("Force vs Displacement"); ax5.grid(True, alpha=0.3)

    plot_path = filename.replace(".csv", "_raw_plots.png")
    fig.savefig(plot_path, dpi=180, bbox_inches="tight")
    print(f"Raw plots saved to: {plot_path}")
    plt.close(fig)

# =================================================================
#  FILTER + PLOT
# =================================================================

def filter_and_plot(df, filename, force_cutoff, vel_cutoff, skip_s, trim_s, show=False):
    fs = _infer_fs(df)
    n, t = len(df), df["Elapsed_s"].values

    print(f"\n-- Filtered Analysis --\n Samples: {n:,} | fs={fs:.0f}Hz")

    enc   = df["Enc_Raw"].values
    theta = crank_angle_from_encoder(enc)
    disp  = shock_displacement(theta)
    cf    = cosine_correction(theta)

    crank_rpm = df["RPM"].values / GEAR_RATIO
    omega_crank = crank_rpm * (2.0 * np.pi / 60.0)
    omega_smooth = _savgol(omega_crank, fs, window_s=0.1, polyorder=2)
    shock_vel = shock_velocity_analytical(theta, omega_smooth)

    force_raw, n_stale = _interpolate_stale(df["Force_lbf"].values)
    
    # --- AUTO PHASE ALIGNMENT ---
    optimal_shift_ms = _auto_phase_align(shock_vel, force_raw, fs)
    print(f" Phase Compensation: Auto-shifted force by {optimal_shift_ms:.1f} ms")
    force_shifted = _apply_phase_shift(force_raw, fs, optimal_shift_ms)

    force_detrended = _remove_drift(force_shifted, theta)
    force_sg        = _savgol(force_detrended, fs, window_s=0.3, polyorder=3)
    force_filt      = _lowpass(force_sg, force_cutoff, fs)
    force_vertical  = force_filt * cf

    t_max = t[-1]
    ss = (t >= skip_s) & (t <= t_max - trim_s)
    if ss.sum() < 10: ss = (t >= max(0.5, t_max * 0.1)) & (t <= t_max - trim_s)

    v_ss, f_ss = shock_vel[ss], force_vertical[ss]
    v_clean, f_clean = _reject_outliers(v_ss, f_ss, sigma=2.5)

    comp_df, reb_df = _bin_fv_afco(v_clean, f_clean, num_bins=35)
    if comp_df.empty and reb_df.empty:
        print(" Not enough F-V data."); return None

    # Calculate dynamic bi-linear digressive fits
    comp_fit = _fit_digressive(comp_df["Abs_Velocity"].values, comp_df["Force_Smooth"].values) if not comp_df.empty else None
    reb_fit = _fit_digressive(reb_df["Abs_Velocity"].values, reb_df["Force_Smooth"].values) if not reb_df.empty else None

    # Save Output
    df_out = df.copy()
    df_out["Shock_Disp_in"], df_out["Shock_Velocity_in_s"] = disp, shock_vel
    df_out["Force_Vertical_lbf"], df_out["_SteadyState"] = force_vertical, ss.astype(int)
    df_out.to_csv(filename.replace(".csv", "_filtered.csv"), index=False, float_format="%.4f")

    # --- PLOTS ---
    fig = plt.figure(figsize=(16, 20))
    fig.suptitle(f"Shock Dynamometer -- Digressive Valving Analysis\n{os.path.basename(filename)}", fontsize=11, fontweight="bold")
    gs = GridSpec(4, 2, figure=fig, hspace=0.45, wspace=0.30, height_ratios=[1, 1, 1, 1.8])

    c_filt, c_comp, c_reb, c_disp = "#2563EB", "#DC2626", "#059669", "#7C3AED"

    ax1 = fig.add_subplot(gs[0, 0])
    ax1.plot(t, force_vertical, color=c_filt, lw=0.9)
    ax1.set_title("Force (Vertical Corrected) vs Time"); ax1.grid(True, alpha=0.3)

    ax2 = fig.add_subplot(gs[0, 1])
    ax2.plot(t, disp, color=c_disp, lw=0.7)
    ax2.set_title("Shock Displacement"); ax2.grid(True, alpha=0.3)

    ax3 = fig.add_subplot(gs[1, 0])
    ax3.plot(t, shock_vel, color=c_filt, lw=0.7)
    ax3.set_title("Shock Velocity"); ax3.grid(True, alpha=0.3)

    ax4 = fig.add_subplot(gs[1, 1])
    ax4.scatter(np.degrees(np.mod(theta[ss], 2 * np.pi)), force_vertical[ss], s=2, alpha=0.15, color=c_filt)
    ax4.set_title("Force vs Crank Angle (steady-state)"); ax4.grid(True, alpha=0.3)

    ax5 = fig.add_subplot(gs[2, 0])
    ax5.scatter(disp[ss], force_vertical[ss], s=2, alpha=0.15, color=c_filt)
    ax5.set_title("Force vs Displacement (Lissajous loop)"); ax5.grid(True, alpha=0.3)

    ax6 = fig.add_subplot(gs[2, 1])
    comp_m, reb_m = v_clean > 0, v_clean < 0
    ax6.scatter(v_clean[comp_m], f_clean[comp_m], s=2, alpha=0.12, color=c_comp, label="Compression")
    ax6.scatter(v_clean[reb_m],  f_clean[reb_m],  s=2, alpha=0.12, color=c_reb, label="Rebound")
    ax6.set_title("F-V Scatter"); ax6.grid(True, alpha=0.3)

    # --- PANEL 7: AFCO STYLE DIGRESSIVE F-V CURVE ---
    ax7 = fig.add_subplot(gs[3, :])
    if not comp_df.empty:
        ax7.plot(comp_df["Abs_Velocity"], comp_df["Force_Smooth"], color=c_comp, lw=3.0, label="Compression (Smoothed)")
        _add_digressive_plot(ax7, comp_fit, color="#7F1D1D", label_prefix="Comp Fit")
        
    if not reb_df.empty:
        ax7.plot(reb_df["Abs_Velocity"], reb_df["Force_Smooth"], color=c_reb, lw=3.0, label="Rebound (Smoothed)")
        _add_digressive_plot(ax7, reb_fit, color="#064E3B", label_prefix="Reb Fit")

    ax7.axhline(0, color="gray", lw=1.0)
    ax7.axvline(0, color="gray", lw=1.0)
    ax7.set_xlabel("Absolute Velocity (in/s)", fontsize=11)
    ax7.set_ylabel("Force (lbf) [Rebound (+), Compression (-)]", fontsize=11)
    ax7.set_title("Force vs Absolute Velocity (Digressive Valving Fit)", fontsize=13, fontweight="bold")
    ax7.set_xlim(left=0)
    ax7.legend(fontsize=11, loc="best")
    ax7.grid(True, alpha=0.4)

    # Summary box
    crank_rpm_ss = crank_rpm[ss]
    rpm_mean  = float(np.mean(crank_rpm_ss)) if len(crank_rpm_ss) else 0.0
    v_peak    = float(np.max(np.abs(v_ss))) if len(v_ss) else 0.0
    f_peak    = float(np.max(np.abs(f_ss))) if len(f_ss) else 0.0
    summary   = (
        f"n={n:,}  fs={fs:.0f}Hz  dur={t[-1]:.0f}s  ss={ss.sum():,}\n"
        f"Crank RPM={rpm_mean:.1f}  Peak vel={v_peak:.2f} in/s  "
        f"Peak F={f_peak:.2f} lbf"
    )
    ax7.text(0.01, 0.97, summary, transform=ax7.transAxes,
             fontsize=9, family="monospace", va="top",
             bbox=dict(boxstyle="round,pad=0.4", fc="white", alpha=0.85, ec="#CBD5E1"))

    plot_path = filename.replace(".csv", "_filtered_plots.png")
    fig.savefig(plot_path, dpi=200, bbox_inches="tight")
    print(f"Filtered plots saved to: {plot_path}")
    
    if show: plt.show()
    plt.close(fig)

def main():
    global CRANK_RADIUS_IN, L_CRANK_TO_TOP_IN, GEAR_RATIO, ENC_CPR
    global ENC_COUNTS_PER_CRANK_REV, SHOCK_LEN_MAX_IN, SHOCK_LEN_MIN_IN, SHOCK_TRAVEL_IN

    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=str, default=None)
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--plot", type=str, default=None)
    parser.add_argument("--raw", action="store_true")
    parser.add_argument("--show", action="store_true")
    args = parser.parse_args()

    if args.plot:
        df = load_data(args.plot)
        plot_raw(df, args.plot)
        if not args.raw:
            filter_and_plot(df, args.plot, FORCE_LP_CUTOFF_HZ, VELOCITY_LP_CUTOFF_HZ, STEADY_STATE_SKIP_S, STEADY_STATE_END_S, args.show)
        return

    port = args.port or find_teensy_port()
    csv_lines, header, filename = capture_test(port, args.baud)
    if filename:
        df = load_data(filename)
        plot_raw(df, filename)
        if not args.raw:
            filter_and_plot(df, filename, FORCE_LP_CUTOFF_HZ, VELOCITY_LP_CUTOFF_HZ, STEADY_STATE_SKIP_S, STEADY_STATE_END_S, args.show)

if __name__ == "__main__":
    main()