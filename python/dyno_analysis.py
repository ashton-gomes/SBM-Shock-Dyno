"""Shock dyno force-velocity analysis.

Conventions (same as the firmware CSV, see python-processing-guide.md):
- Crank angle theta = 0 at FULL COMPRESSION (crank pin at the top).
- Velocity is extension (rebound) positive, compression negative.
- Extension is measured from full compression (0 .. 2r).
- Force keeps its measured sign (times force_sign). No automatic tare, drift
  removal, phase optimization, rectification, outlier rejection, or assumed
  digressive fit. Diagnostics are reported; corrections are only applied when
  explicitly requested.

Mechanism: the shock itself is the link of a pivoting-link (inverted
slider-crank) mechanism. Top eye pinned at U=(a, h) above the crank centre,
bottom eye on the crank pin P=(r sin theta, r cos theta). Motion is computed
with the exact formula in pin_kinematics(), never a sinusoid or slider-crank.
"""
from dataclasses import asdict, dataclass
import json
from pathlib import Path
import re
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
from numpy.lib.stride_tricks import sliding_window_view
from scipy.signal import butter, sosfiltfilt
from scipy.optimize import minimize_scalar

GAS_OFFSET_MODES = ("gas", "none", "reversal", "stiffness")
FV_HALVES = ("decel", "accel", "both")
LEGACY_COLUMNS = ["Time_ms", "Elapsed_ms", "Enc_Raw", "Enc_Deg", "Enc_Rad",
                  "Revolutions", "RPM", "ADC_Raw", "Force_lbf",
                  "Force_Corrected_lbf", "VFD_Freq_Setting"]

# ---------------------------------------------------------------------------
# As-built rig. Re-measure UPPER_HEIGHT whenever the upper mount is moved.
# ---------------------------------------------------------------------------
RIG_CRANK_RADIUS_IN = 2.0
# Crank centre to the shock's TOP EYE bolt (not the top heim or top brace).
# Video: d/r = 9.78 (9.7-9.8) -> 19.5 in for r = 2.0 in.
RIG_UPPER_HEIGHT_IN = 19.5
RIG_UPPER_OFFSET_IN = 0.0
# Motor revolutions per crank revolution. The gearbox is labelled 20:1, but
# every log (27 in May, 9 in October) repeats its force cycle every
# 159,745 +/- 15 motor-encoder counts = 8192 x 19.50. The motor speed it
# implies is just below synchronous, so the 8192 CPR encoder is right and the
# effective ratio is 19.5. The video agrees: 15.23 crank rpm at 10 Hz is
# impossible with 20:1 (max 15.0 rpm) and matches 19.5:1 (15.3 rpm).
RIG_GEAR_RATIO = 19.5
RIG_ENCODER_CPR = 8192
MOTOR_SYNC_RPM_PER_HZ = 30.0   # 4-pole induction motor: 1800 rpm at 60 Hz
# Load cell: Omega LCM103B-1K, OIML R60 class C3. The "M" series is metric:
# 1K = 1000 kgf = 2204.6 lbf, rated output 3.0 +/- 0.008 mV/V. The firmware's
# LOAD_SCALE (0.0004657) assumed 1000 lbf at 2.0 mV/V, so logged forces are
# 1.4696x too low. Replace the sensitivity with the value on the cell's
# calibration certificate when available.
CELL_CAPACITY_LBF = 1000*2.20462262
CELL_SENSITIVITY_MV_V = 3.0
ADC_PGA_GAIN = 128              # ADS1220, ratiometric (reference = excitation)
ADC_HALF_SCALE_COUNTS = 2**23   # signed 24-bit


def load_scale_lbf_per_count(capacity_lbf, sensitivity_mv_v):
    return capacity_lbf/(sensitivity_mv_v*1e-3*ADC_PGA_GAIN*ADC_HALF_SCALE_COUNTS)


def logged_load_scale(adc, force):
    """Firmware lbf/count from the logged ADC/force pairs (Force = (ADC-tare)*scale).

    Returns None when the data cannot show a clean linear relation (no ADC
    variation, or rows that do not follow one line).
    """
    ok = np.isfinite(adc) & np.isfinite(force) & (adc > -8388608) & (adc < 8388607)
    if ok.sum() < 10 or np.ptp(adc[ok]) < 100:
        return None
    slope, intercept = np.polyfit(adc[ok], force[ok], 1)
    residual = force[ok]-(slope*adc[ok]+intercept)
    if slope == 0 or np.max(np.abs(residual)) > 1e-3*max(np.ptp(force[ok]), 1e-9)+1e-3:
        return None
    return float(slope)
ADC_GROUP_DELAY_MS_ESTIMATE = 4.5  # ADS1220 sinc3 at 330 SPS: ~1.5 periods
CELL_AXES = ("vertical", "inline")


@dataclass
class Settings:
    crank_radius: float = RIG_CRANK_RADIUS_IN
    upper_height: float = RIG_UPPER_HEIGHT_IN
    upper_offset: float = RIG_UPPER_OFFSET_IN
    gear_ratio: float = RIG_GEAR_RATIO
    encoder_cpr: int = RIG_ENCODER_CPR
    encoder_direction: int | None = None   # None: from file (modern) or +1 (legacy)
    phase_offset_deg: float | None = None  # theta at Enc_Raw=0; None: firmware zero
    phase_correction_deg: float = 0.0      # explicit correction added to theta
    estimate_phase: bool = False           # no recorded zero: estimate it from the force pattern
    lever_ratio: float = 1.0
    cell_capacity_lbf: float = CELL_CAPACITY_LBF
    cell_sensitivity_mv_v: float = CELL_SENSITIVITY_MV_V
    cell_axis: str = "vertical"            # vertical (fixed S-cell) or inline
    force_sign: int = 1
    force_zero_lbf: float = 0.0
    gas_offset: str = "gas"                # gas (stiffness + static), none, reversal or stiffness
    fv_half: str = "decel"                 # stroke half used for the F-V curve: decel, accel or both
    force_delay_ms: float = 0.0
    force_cutoff: float = 0.0
    vel_cutoff: float = 0.0
    skip_s: float = 3.0
    trim_s: float = 1.0
    gap_factor: float = 5.0
    num_bins: int = 35
    min_count: int = 3
    motion: str = "auto"                   # auto, firmware or recompute
    allow_model_mismatch: bool = False
    fit_mode: str = "auto"

    def validate(self):
        for name, value in asdict(self).items():
            if isinstance(value, (str, bool)) or value is None:
                continue
            if not np.isfinite(value):
                raise ValueError(f"{name} must be finite")
        if self.fit_mode not in ("auto", "linear"):
            raise ValueError("fit_mode must be auto or linear")
        if self.motion not in ("auto", "firmware", "recompute"):
            raise ValueError("motion must be auto, firmware or recompute")
        if self.gas_offset not in GAS_OFFSET_MODES:
            raise ValueError(f"gas_offset must be one of {GAS_OFFSET_MODES}")
        if self.fv_half not in FV_HALVES:
            raise ValueError(f"fv_half must be one of {FV_HALVES}")
        if self.cell_axis not in CELL_AXES:
            raise ValueError(f"cell_axis must be one of {CELL_AXES}")
        for name in ("crank_radius", "encoder_cpr", "gap_factor", "num_bins", "min_count",
                     "gear_ratio", "lever_ratio", "cell_capacity_lbf", "cell_sensitivity_mv_v"):
            if getattr(self, name) <= 0:
                raise ValueError(f"{name} must be positive")
        for name in ("force_cutoff", "vel_cutoff", "skip_s", "trim_s", "force_delay_ms"):
            if getattr(self, name) < 0:
                raise ValueError(f"{name} must be nonnegative")
        if self.upper_height <= self.crank_radius:
            raise ValueError("upper_height must exceed crank_radius")
        if self.encoder_direction not in (None, -1, 1) or self.force_sign not in (-1, 1):
            raise ValueError("Directions must be +1 or -1")

    @property
    def counts_per_crank_rev(self):
        return self.encoder_cpr*self.gear_ratio


# ---------------------------------------------------------------------------
# Loading
# ---------------------------------------------------------------------------
def load_data(filepath):
    df = pd.read_csv(filepath)
    if "Elapsed_ms" not in df and len(df.columns) == len(LEGACY_COLUMNS):
        try:
            [float(c) for c in df.columns]
        except ValueError:
            raise ValueError("Unrecognized CSV header") from None
        df = pd.read_csv(filepath, header=None, names=LEGACY_COLUMNS)
    missing = {"Elapsed_ms", "Force_lbf", "ADC_Raw"} - set(df.columns)
    if missing:
        raise ValueError(f"Missing CSV columns: {sorted(missing)}")
    if len(df) < 2:
        raise ValueError("Need at least two samples")
    return df.apply(pd.to_numeric, errors="raise")


def sidecar_path(filepath):
    filepath = Path(filepath)
    return filepath.with_name(filepath.stem + ".firmware.json")


def parse_firmware_lines(lines):
    """Read the geometry the firmware declared in its [MODEL] lines."""
    model = {}
    number = r"([-+]?\d+(?:\.\d+)?)"
    for line in lines:
        if not line.startswith("[MODEL]"):
            continue
        for key, pattern in (("crank_radius", rf"\br={number}\s*in"),
                             ("upper_height", rf"\bh={number}\s*in"),
                             ("upper_offset", rf"\boffset={number}\s*in"),
                             ("lever_ratio", rf"\blever={number}")):
            match = re.search(pattern, line)
            if match:
                model[key] = float(match.group(1))
        match = re.search(rf"(\d+)\s*CPR;\s*{number}:1", line)
        if match:
            model["encoder_cpr"] = int(match.group(1))
            model["gear_ratio"] = float(match.group(2))
        if re.search(r"vertical cell", line, re.I):
            model["cell_axis"] = "vertical"
        elif re.search(r"inline", line, re.I):
            model["cell_axis"] = "inline"
    return model


def load_sidecar(filepath):
    path = sidecar_path(filepath)
    if not path.exists():
        return None
    data = json.loads(path.read_text(encoding="utf-8"))
    lines = data.get("firmware_lines_before_start", []) + data.get("firmware_lines_in_block", [])
    return dict(path=str(path), lines=lines, model=parse_firmware_lines(lines))


def sample_times(df):
    if "Sample_Time_us" in df:
        delta = np.diff(df.Sample_Time_us.to_numpy(dtype=float))
        delta = np.where(delta < -(2**31), delta + 2**32, delta)
        if np.any(delta < 0):
            raise ValueError("Sample_Time_us goes backwards; separate test sessions")
        t = np.r_[0.0, np.cumsum(delta)] * 1e-6
        source = "Sample_Time_us"
    else:
        t = df.Elapsed_ms.to_numpy(dtype=float) * 1e-3
        t -= t[0]
        source = "Elapsed_ms (millisecond precision)"
    if not np.all(np.isfinite(t)) or np.any(np.diff(t) < 0):
        raise ValueError("Timestamps must be finite and chronological")
    if not np.any(np.diff(t) > 0):
        raise ValueError("No positive sample intervals")
    return t, source


def segments(t, valid, gap_factor=5.0):
    """Never interpolate or filter across acquisition gaps or invalid rows."""
    dt = np.diff(t)
    breaks = np.r_[True, (dt <= 0) | (dt > gap_factor*np.median(dt[dt > 0]))]
    result, active = [], []
    for i in range(len(t)):
        if breaks[i] or not valid[i]:
            if active:
                result.append(np.array(active))
                active = []
        if valid[i]:
            active.append(i)
    if active:
        result.append(np.array(active))
    return result


def lowpass_at_times(t, signal, cutoff, gap_factor):
    result = np.asarray(signal, dtype=float).copy()
    if cutoff == 0:
        return result
    for idx in segments(t, np.isfinite(result), gap_factor):
        if len(idx) < 16:
            result[idx] = np.nan
            continue
        ts, ys = t[idx], result[idx]
        step = np.median(np.diff(ts))
        grid = np.linspace(ts[0], ts[-1], max(16, int(round((ts[-1]-ts[0])/step))+1))
        fs = 1/(grid[1]-grid[0])
        if cutoff >= fs/2:
            raise ValueError(f"Cutoff {cutoff} Hz must be below local Nyquist {fs/2:.2f} Hz")
        sos = butter(2, cutoff, fs=fs, output="sos")
        filtered = sosfiltfilt(sos, np.interp(grid, ts, ys))
        result[idx] = np.interp(ts, grid, filtered)
        edge = (ts-ts[0] < 3/cutoff) | (ts[-1]-ts < 3/cutoff)
        result[idx[edge]] = np.nan
    return result


def local_slope(t, y, half_window, gap_factor=5.0):
    """Centred least-squares slope dy/dt over 2*half_window+1 samples.

    Centred, so it adds no time lag (the firmware RPM looks backwards over
    ~6 ms). Ends of each gap-free segment are left NaN.
    """
    result = np.full(len(t), np.nan)
    width = 2*half_window+1
    for idx in segments(t, np.isfinite(y), gap_factor):
        if len(idx) < width:
            continue
        ts = sliding_window_view(t[idx]-t[idx[0]], width)
        ys = sliding_window_view(y[idx]-y[idx[0]], width)
        tc = ts-ts.mean(axis=1, keepdims=True)
        slope = (tc*(ys-ys.mean(axis=1, keepdims=True))).sum(axis=1)/(tc*tc).sum(axis=1)
        result[idx[half_window:len(idx)-half_window]] = slope
    return result


def shift_force(t, force, delay_ms, valid, gap_factor):
    """Assign the value logged at t+delay to time t (ADC filter delay)."""
    shifted = np.full(len(t), np.nan)
    for idx in segments(t, np.isfinite(force) & valid, gap_factor):
        if len(idx) >= 2:
            shifted[idx] = np.interp(t[idx]+delay_ms/1000, t[idx], force[idx], left=np.nan, right=np.nan)
    return shifted


# ---------------------------------------------------------------------------
# Kinematics
# ---------------------------------------------------------------------------
def pin_kinematics(theta, omega, radius, height, offset):
    """Exact pivoting-link model, identical to firmware DynoModel.hpp."""
    sine, cosine = np.sin(theta), np.cos(theta)
    dx = offset-radius*sine
    dy = height-radius*cosine
    length = np.hypot(dx, dy)
    return dict(eye_distance=length,
                extension=length-np.hypot(offset, height-radius),
                velocity=radius*omega*(height*sine-offset*cosine)/length,
                shock_angle=np.arctan2(dx, dy),
                projection_cosine=dy/length)   # vertical sensing axis


def pin_geometry(theta, omega, radius, height, offset):
    k = pin_kinematics(theta, omega, radius, height, offset)
    return k["extension"], k["velocity"]


def unwrap_counts(raw):
    counts = np.asarray(raw, dtype=float)
    delta = np.diff(counts)
    delta = np.where(delta >= 2**31, delta-2**32, delta)
    delta = np.where(delta < -(2**31), delta+2**32, delta)
    return np.r_[counts[0], counts[0]+np.cumsum(delta)]


def _wrap(angle):
    return (angle+np.pi) % (2*np.pi)-np.pi


def logged_model(df):
    """Recover the geometry and angle scale the firmware used for this file.

    Needs the modern motion columns and some crank motion. Returns None when
    it cannot be determined.
    """
    need = {"Crank_Phase_rad", "Eye_Distance_in", "Enc_Raw", "Motion_Valid"}
    if not need.issubset(df):
        return None
    theta = df.Crank_Phase_rad.to_numpy(float)
    distance = df.Eye_Distance_in.to_numpy(float)
    counts = unwrap_counts(df.Enc_Raw.to_numpy(float))
    ok = (df.Motion_Valid.to_numpy() == 1) & np.isfinite(theta) & np.isfinite(distance) & np.isfinite(counts)
    if ok.sum() < 20:
        return None
    theta, distance, counts = theta[ok], distance[ok], counts[ok]
    model = {}
    # Angle scale: theta = direction*2*pi*counts/N + phase0 (mod 2*pi).
    dtheta, dcount = _wrap(np.diff(theta)), np.diff(counts)
    use = (np.abs(dtheta) < 1) & (dcount != 0)
    if use.sum() >= 10 and np.ptp(counts) > 0:
        slope = float(dtheta[use]@dcount[use]/(dcount[use]@dcount[use]))
        phase0 = float(np.angle(np.mean(np.exp(1j*(theta-slope*counts)))))
        residual = _wrap(theta-slope*counts-phase0)
        refine = np.polyfit(counts-counts.mean(), residual, 1)
        slope += refine[0]
        phase0 = float(np.angle(np.mean(np.exp(1j*(theta-slope*counts)))))
        if np.max(np.abs(_wrap(theta-slope*counts-phase0))) < 5e-3:
            model.update(counts_per_crank_rev=float(2*np.pi/abs(slope)),
                         encoder_direction=int(np.sign(slope)), phase_offset_rad=phase0 % (2*np.pi))
    # Geometry: D^2 = (a^2+h^2+r^2) - 2ra sin(theta) - 2rh cos(theta).
    if np.ptp(np.unwrap(theta)) > 1:
        design = np.column_stack((np.ones(len(theta)), np.sin(theta), np.cos(theta)))
        A, B, C = np.linalg.lstsq(design, distance**2, rcond=None)[0]
        p, q = -B/2, -C/2
        disc = A*A-4*(p*p+q*q)
        if disc >= 0 and A > 0:
            r2 = (A-np.sqrt(disc))/2
            if r2 > 0:
                r = np.sqrt(r2)
                model.update(crank_radius=float(r), upper_height=float(q/r), upper_offset=float(p/r))
    # Force path: ShockAligned firmware logs cosine 1 and no correction.
    if {"Projection_Cosine", "Force_Corrected_lbf"}.issubset(df) and "crank_radius" in model:
        cosine = df.Projection_Cosine.to_numpy(float)[ok]
        model["cell_axis"] = "inline" if np.nanmax(np.abs(cosine-1)) < 1e-6 else "vertical"
        raw = df.Force_lbf.to_numpy(float)[ok]
        corrected = df.Force_Corrected_lbf.to_numpy(float)[ok]
        big = np.isfinite(raw) & np.isfinite(corrected) & np.isfinite(cosine) & (np.abs(raw) > 0.5)
        if big.sum() >= 10:
            model["lever_ratio"] = float(np.median(corrected[big]*cosine[big]/raw[big]))
    return model or None


def model_differences(model, s, keys=("crank_radius", "upper_height", "upper_offset",
                                       "counts_per_crank_rev", "cell_axis", "lever_ratio")):
    """List of (name, file value, analysis value) that disagree."""
    target = dict(crank_radius=s.crank_radius, upper_height=s.upper_height,
                  upper_offset=s.upper_offset, counts_per_crank_rev=s.counts_per_crank_rev,
                  cell_axis=s.cell_axis, lever_ratio=s.lever_ratio,
                  gear_ratio=s.gear_ratio, encoder_cpr=s.encoder_cpr)
    tolerance = dict(crank_radius=2e-3, upper_height=2e-3, upper_offset=2e-3,
                     counts_per_crank_rev=1.0, lever_ratio=2e-3, gear_ratio=1e-6, encoder_cpr=0)
    result = []
    for key in keys:
        if key not in model:
            continue
        a, b = model[key], target[key]
        if isinstance(b, str) or isinstance(a, str):
            if a != b:
                result.append((key, a, b))
        elif abs(a-b) > tolerance[key]:
            result.append((key, a, b))
    return result


def motion_from_counts(df, t, s, phase0_rad, direction, time_source):
    """Exact motion from unwrapped encoder counts and the measured ratio."""
    counts = unwrap_counts(df.Enc_Raw.to_numpy(float))
    scale = direction*2*np.pi/s.counts_per_crank_rev
    theta = counts*scale+phase0_rad+np.deg2rad(s.phase_correction_deg)
    dt = np.diff(t)
    nominal = np.median(dt[dt > 0])
    # Microsecond timestamps: +/-2 samples (~12 ms). Millisecond timestamps
    # need a longer fit (~40 ms) so 1 ms rounding does not dominate.
    half = 2 if time_source == "Sample_Time_us" else max(2, int(round(0.02/nominal)))
    omega = local_slope(t, counts, half, s.gap_factor)*scale
    kin = pin_kinematics(theta, omega, s.crank_radius, s.upper_height, s.upper_offset)
    kin.update(theta=theta, omega=omega, counts=counts)
    return kin


def estimate_phase_offset(df, t, s, direction, time_source, force, use):
    """Crank angle at Enc_Raw=0 for captures with no recorded zero.

    For each trial zero, fit F = g(v) + k*x (+ lag term) as in
    force_velocity_lag and keep the zero with the smallest residual whose gas
    stiffness k is physically plausible (-2..30 lbf/in). A wrong zero puts
    position force into the velocity term (or the reverse) and fits worse.
    The fitted lag is then added, as the validation check would suggest.
    Returns (phase_rad, details) or (None, details).
    """
    base = motion_from_counts(df, t, Settings(**{**asdict(s), "phase_correction_deg": 0.0}),
                              0.0, direction, time_source)
    theta0, omega = base["theta"], base["omega"]
    ok = use & np.isfinite(force) & np.isfinite(omega) & np.isfinite(theta0)
    idx = np.flatnonzero(ok)
    if len(idx) < 400:
        return None, dict(reason="too few samples")
    idx = idx[::max(1, len(idx)//5000)]

    def cost(deg):
        lag = force_velocity_lag(theta0[idx]+np.radians(deg), omega[idx], force[idx], s)
        if lag is None or not -2 <= lag["position_stiffness_lbf_per_in"] <= 30:
            return np.inf, lag
        return lag["residual_rms_lbf"], lag

    coarse = sorted((cost(d)[0], d) for d in range(0, 360, 10))
    if not np.isfinite(coarse[0][0]):
        return None, dict(reason="no trial zero gave a plausible gas stiffness")
    best = coarse[0][1]
    fine = minimize_scalar(lambda d: cost(d)[0], bounds=(best-10, best+10), method="bounded",
                           options={"xatol": .2})
    best = float(fine.x) if fine.success and np.isfinite(fine.fun) else float(best)
    rms, lag = cost(best)
    phase = float(np.mod(best+lag["suggested_phase_correction_deg"], 360))
    # Next-best zero more than 60 deg away: how clearly the data picks this one.
    rival = min((c for c, d in coarse if _angle_distance(d, best) > 60), default=np.inf)
    return np.radians(phase), dict(phase_offset_deg=phase, residual_rms_lbf=float(rms),
                                   next_best_residual_rms_lbf=float(rival) if np.isfinite(rival) else None,
                                   stiffness_lbf_per_in=lag["position_stiffness_lbf_per_in"])


# ---------------------------------------------------------------------------
# Diagnostics (reported, never applied silently)
# ---------------------------------------------------------------------------
def _fold_cost(counts, force, period, nbins=90):
    phase = np.mod(counts, period)/period
    b = np.minimum((phase*nbins).astype(int), nbins-1)
    n = np.bincount(b, minlength=nbins)
    s1 = np.bincount(b, force, nbins)
    s2 = np.bincount(b, force*force, nbins)
    return float((s2-s1*s1/np.maximum(n, 1)).sum()/len(force))


def estimate_counts_per_rev(counts, force, nominal, span=0.04):
    """Counts per crank revolution from how often the force pattern repeats.

    Folds the force at candidate periods and keeps the one with the least
    cycle-to-cycle scatter. Needs at least 3 revolutions.
    """
    ok = np.isfinite(counts) & np.isfinite(force)
    counts, force = counts[ok], force[ok]
    if len(counts) < 500 or np.ptp(counts) < 3*nominal or np.var(force) == 0:
        return None
    coarse = nominal*(1+np.arange(-span, span, 1e-4))
    costs = np.array([_fold_cost(counts, force, p) for p in coarse])
    best = coarse[np.argmin(costs)]
    fine = best*(1+np.arange(-2e-4, 2e-4, 2e-6))
    fine_costs = np.array([_fold_cost(counts, force, p) for p in fine])
    estimate = float(fine[np.argmin(fine_costs)])
    return dict(counts_per_crank_rev=estimate, revolutions=float(np.ptp(counts)/estimate),
                scatter_at_estimate=float(fine_costs.min()),
                scatter_at_configured=_fold_cost(counts, force, nominal),
                relative_difference=estimate/nominal-1)


def force_velocity_lag(theta, omega, force, s, knots=np.linspace(-.9, .9, 13)):
    """Crank-angle lag of force behind the computed velocity, and gas stiffness.

    Fits F = g(v) + k*x - d*g'(v)*dv/dpsi, where g is a free piecewise-linear
    function of normalized velocity v/(r|omega|) (any valving shape,
    asymmetry, friction step), x is extension and k a position stiffness
    (gas spring). A lag d makes F(psi) = g(v(psi-d)), which opens an F-V
    loop. Without the k*x term, gas force is mistaken for lag (several
    degrees on real runs), so both are fitted together. d still mixes
    encoder zero error, ADC delay and compliance. For a nearly linear damper
    d and k cannot be separated (see lag_stiffness_correlation).
    """
    ok = np.isfinite(theta) & np.isfinite(omega) & np.isfinite(force) & (np.abs(omega) > 1e-3)
    if ok.sum() < 200 or np.ptp(np.mod(theta[ok], 2*np.pi)) < 6:
        return None
    th, sign, f = theta[ok], np.sign(omega[ok]), force[ok]
    r, h, a = s.crank_radius, s.upper_height, s.upper_offset
    sine, cosine = np.sin(th), np.cos(th)
    length = np.hypot(a-r*sine, h-r*cosine)
    u = (h*sine-a*cosine)/length
    dvhat = (h*cosine+a*sine)/length-r*(h*sine-a*cosine)**2/length**3   # d vhat / d psi
    vhat = u*sign                                                        # v/(r|omega|)
    extension = length-np.hypot(a, h-r)
    nb = 2+len(knots)

    def solve(with_position):
        basis = np.column_stack([np.ones(len(f)), vhat] + [np.maximum(0, vhat-k) for k in knots]
                                + ([extension] if with_position else []))
        coeff = np.linalg.lstsq(basis, f, rcond=None)[0]
        for _ in range(5):
            slope = coeff[1]+sum(c*(vhat > k) for c, k in zip(coeff[2:nb], knots))   # g'(vhat)
            design = np.column_stack((basis, slope*dvhat))
            full = np.linalg.lstsq(design, f, rcond=None)[0]
            coeff = full[:-1]
        residual = f-design@full
        lag_term = design[:, -1]
        return float(np.degrees(-full[-1])), (float(coeff[-1]) if with_position else None), \
            float(residual.std()), basis, lag_term

    lag_only, _, rms_lag_only, _, _ = solve(False)
    lag_deg, stiffness, rms, basis, lag_term = solve(True)
    # Correlation of lag and position regressors after removing g(v): near 1
    # means the two explanations cannot be told apart in this run.
    g_basis = basis[:, :nb]
    project = lambda y: y-g_basis@np.linalg.lstsq(g_basis, y, rcond=None)[0]
    p_lag, p_x = project(lag_term), project(extension)
    denominator = np.sqrt((p_lag@p_lag)*(p_x@p_x))
    correlation = float(abs(p_lag@p_x)/denominator) if denominator > 0 else 1.0
    linear = np.polyfit(vhat, f, 1)[0]
    direction = float(np.sign(np.median(sign)))
    speed = float(np.median(np.abs(omega[ok])))
    return dict(force_lag_deg=lag_deg, position_stiffness_lbf_per_in=stiffness,
                lag_stiffness_correlation=correlation, residual_rms_lbf=rms,
                force_lag_without_stiffness_deg=lag_only, residual_rms_without_stiffness_lbf=rms_lag_only,
                suggested_phase_correction_deg=-direction*lag_deg,
                adc_delay_share_deg=float(np.degrees(speed*ADC_GROUP_DELAY_MS_ESTIMATE/1000)),
                force_increases_with_extension_velocity=bool(linear > 0))


def stroke_half(theta, omega, velocity, t, s):
    """+1 while |v| rises (after a reversal), -1 while it falls, 0 unknown.

    Uses the crank angle when available (exact, noise-free), else the slope of
    |v| over time. The rising half starts at a reversal, where free play,
    cavitation or air show up as a flat force dead zone; the falling half is
    the repeatable characteristic curve.
    """
    half = np.zeros(len(t), dtype=int)
    theta, omega = np.asarray(theta, float), np.asarray(omega, float)
    ok = np.isfinite(theta) & np.isfinite(omega)
    if ok.any():
        r, h, a = s.crank_radius, s.upper_height, s.upper_offset
        th = theta[ok]
        sine, cosine = np.sin(th), np.cos(th)
        length = np.hypot(a-r*sine, h-r*cosine)
        u = (h*sine-a*cosine)/length
        du = (h*cosine+a*sine)/length-r*(h*sine-a*cosine)**2/length**3
        half[ok] = np.sign(np.sign(u)*du*omega[ok]).astype(int)
    rest = ~ok & np.isfinite(velocity)
    if rest.sum() > 2:
        speed = np.abs(np.asarray(velocity, float))
        slope = np.gradient(speed[rest], t[rest])
        half[rest] = np.sign(slope).astype(int)
    return half


def peak_velocity_points(t, velocity, force, mask, gap_factor=5.0, near_peak=.97):
    """Force at peak shaft speed for each stroke, like a peak-velocity dyno plot.

    A stroke is a contiguous run of one velocity sign without acquisition gaps.
    Samples within 3% of that stroke's peak speed are averaged.
    """
    t, v, f = (np.asarray(x, float) for x in (t, velocity, force))
    ok = np.asarray(mask, bool) & np.isfinite(v) & np.isfinite(f)
    rows = {"Compression": [], "Rebound": []}
    for seg in segments(t, ok, gap_factor):
        sv, sf = v[seg], f[seg]
        sign = np.sign(sv)
        cuts = np.flatnonzero(np.diff(sign) != 0)+1
        for part_v, part_f in zip(np.split(sv, cuts), np.split(sf, cuts)):
            if len(part_v) < 20 or part_v[0] == 0:
                continue
            speed = np.abs(part_v)
            # Whole strokes only: speed must rise and fall within this part.
            if speed[0] > .5*speed.max() or speed[-1] > .5*speed.max():
                continue
            near = speed >= near_peak*speed.max()
            branch = "Rebound" if part_v[0] > 0 else "Compression"
            rows[branch].append((float(speed.max()), float(np.mean(part_f[near]))))
    result = {}
    for branch, values in rows.items():
        if values:
            speeds, forces = np.array(values).T
            result[branch] = dict(peak_speed_in_s=float(np.median(speeds)), force_lbf=float(np.median(forces)),
                                  force_p10_lbf=float(np.percentile(forces, 10)),
                                  force_p90_lbf=float(np.percentile(forces, 90)), strokes=len(values),
                                  first_stroke_force_lbf=float(forces[0]), last_stroke_force_lbf=float(forces[-1]))
    return result


def reversal_offset(theta, force, mask, window_deg=2.0):
    """Gas force + tare estimate from the two zero-velocity points.

    Damping is zero at full compression (theta=0) and full extension
    (theta=180). For each pass through a reversal, force is extrapolated to
    the reversal with a line from each side (within +/-window_deg) and the two
    limits are averaged. That cancels the seal-friction step and asymmetric
    valving, which would bias a plain window average.
    """
    result = {}
    angle = np.mod(theta, 2*np.pi)
    for name, target in (("full_compression_lbf", 0.0), ("full_extension_lbf", np.pi)):
        offset = _wrap(angle-target)
        inside = mask & np.isfinite(force) & np.isfinite(offset) & (np.abs(offset) <= np.radians(window_deg))
        idx = np.flatnonzero(inside)
        if not len(idx):
            continue
        passes = [g for g in np.split(idx, np.flatnonzero(np.diff(idx) > 1)+1)
                  if np.sum(offset[g] < 0) >= 2 and np.sum(offset[g] > 0) >= 2]
        if not passes:
            continue

        def limit(g, side):
            x, y = offset[g][side], force[g][side]
            return np.polyval(np.polyfit(x, y, 1), 0.0) if np.ptp(x) > 0 else y.mean()

        means = np.array([(limit(g, offset[g] < 0)+limit(g, offset[g] > 0))/2 for g in passes])
        result[name] = float(np.median(means))
        result[name.replace("_lbf", "_passes")] = len(passes)
        result[name.replace("_lbf", "_spread_lbf")] = float(np.std(means))
    if "full_compression_lbf" in result and "full_extension_lbf" in result:
        result["offset_lbf"] = (result["full_compression_lbf"]+result["full_extension_lbf"])/2
        result["compression_minus_extension_lbf"] = result["full_compression_lbf"]-result["full_extension_lbf"]
    result["window_deg"] = window_deg
    return result


def low_speed_loop_width(t, velocity, force, mask, gap_factor=5.0):
    """Mean force gap between accelerating and decelerating samples at
    5-40% of peak speed. Used by the delay scan."""
    accel = local_slope(t, velocity, 2, gap_factor)
    ok = mask & np.isfinite(velocity) & np.isfinite(force) & np.isfinite(accel)
    if ok.sum() < 100:
        return np.nan
    peak = np.percentile(np.abs(velocity[ok]), 99)
    speeding_up = np.sign(velocity)*accel > 0
    edges = np.linspace(.05, .40, 8)*peak
    widths = []
    for branch in (velocity < 0, velocity > 0):
        for lo, hi in zip(edges[:-1], edges[1:]):
            sel = ok & branch & (np.abs(velocity) >= lo) & (np.abs(velocity) < hi)
            up, down = force[sel & speeding_up], force[sel & ~speeding_up]
            if len(up) >= 3 and len(down) >= 3:
                widths.append(abs(np.median(up)-np.median(down)))
    return float(np.mean(widths)) if widths else np.nan


def _binned_by_angle(theta, values, mask, bin_deg):
    nbins = int(round(360/bin_deg))
    ok = mask & np.isfinite(theta) & np.isfinite(values)
    if ok.sum() < nbins:
        return None, None
    b = np.minimum((np.mod(np.degrees(theta[ok]), 360)/bin_deg).astype(int), nbins-1)
    medians = np.full(nbins, np.nan)
    for k in range(nbins):
        if np.any(b == k):
            medians[k] = np.median(values[ok][b == k])
    return (np.arange(nbins)+.5)*bin_deg, medians


def _angle_distance(a, b):
    return abs((a-b+180) % 360-180)


def validation_checks(ctx, s):
    """Section 6 checks of the processing guide. Each row: pass, warn or info."""
    rows = []

    def add(check, value, expected, status, note=""):
        rows.append(dict(check=check, value=value, expected=expected, status=status, note=note))

    sel, window = ctx["selected"], ctx["window"]
    theta, omega, velocity = ctx["theta"], ctx["omega"], ctx["velocity"]
    r, h, a = s.crank_radius, s.upper_height, s.upper_offset
    if window.any():
        for name, frac in (("motion valid fraction", ctx["motion_valid"][window].mean()),
                           ("force valid fraction", ctx["force_valid"][window].mean())):
            add(name, float(frac), ">= 0.99", "pass" if frac >= .99 else "warn",
                "" if frac >= .99 else "Crank not zeroed, model invalid, or ADC clipping")
    # Extension span per full revolution.
    if np.isfinite(theta[sel]).any():
        unwrapped = np.full(len(theta), np.nan)
        idx = np.flatnonzero(sel & np.isfinite(theta))
        unwrapped[idx] = np.unwrap(theta[idx])
        cycle = np.floor((unwrapped-np.nanmin(unwrapped))/(2*np.pi))
        spans = []
        for k in np.unique(cycle[idx]):
            m = idx[cycle[idx] == k]
            if np.ptp(unwrapped[m]) > 2*np.pi*.98:
                spans.append(np.ptp(ctx["extension"][m]))
        if spans:
            span = float(np.median(spans))
            add("extension span per revolution (in)", span, f"2r = {2*r:.3f}",
                "pass" if abs(span-2*r) < .005*2*r else "warn", "Wrong r or unzeroed rows mixed in")
    # Normalized velocity u = v/(r omega) depends only on crank angle.
    ok = sel & np.isfinite(omega) & (np.abs(omega) > 1e-3) & np.isfinite(velocity)
    if ok.sum() > 200:
        with np.errstate(divide="ignore", invalid="ignore"):
            u = velocity/(r*omega)
        add("peak |v| / (r|omega|)", float(np.nanmax(np.abs(u[ok]))), "1.000",
            "pass" if abs(np.nanmax(np.abs(u[ok]))-1) < .02 else "warn", "Formula or unit error")
        centers, med = _binned_by_angle(theta, u, ok, 0.5)
        if med is not None and np.isfinite(med).sum() > 600:
            # Peak shaft speed at cos(theta) = r/h (offset a = 0 only).
            expect_max = np.degrees(np.arccos(r/h)) if a == 0 else None
            peak_angle = float(centers[np.nanargmax(med)])
            trough_angle = float(centers[np.nanargmin(med)])
            if expect_max is not None:
                for label, value, expected in (("theta at max v/(r omega) (deg)", peak_angle, expect_max),
                                               ("theta at min v/(r omega) (deg)", trough_angle, 360-expect_max)):
                    add(label, value, f"{expected:.1f}",
                        "pass" if _angle_distance(value, expected) <= 1.0 else "warn", "Wrong h")
    cosine = ctx["projection_cosine"]
    if np.isfinite(cosine[sel]).any() and s.cell_axis == "vertical" and a == 0:
        expected = np.sqrt(1-(r/h)**2)
        value = float(np.nanmin(cosine[sel]))
        add("projection cosine min", value, f"{expected:.5f}",
            "pass" if abs(value-expected) < 5e-4 else "warn", "Wrong h or axis mode")
        beta = float(np.nanmax(np.abs(ctx["shock_angle_deg"][sel])))
        add("|shock angle| max (deg)", beta, f"{np.degrees(np.arcsin(r/h)):.2f}",
            "pass" if abs(beta-np.degrees(np.arcsin(r/h))) < .1 else "warn", "Wrong h")
    # Speed: the motor cannot run faster than synchronous speed.
    if ctx["vfd_hz"] is not None and ok.any():
        running = ok & (ctx["vfd_hz"] > 0)
        if running.sum() > 100:
            hz = float(np.median(ctx["vfd_hz"][running]))
            motor_rpm = float(np.median(np.abs(omega[running])))*60/(2*np.pi)*s.gear_ratio
            per_hz = motor_rpm/hz
            status = "pass" if 27.0 <= per_hz <= MOTOR_SYNC_RPM_PER_HZ*1.003 else "warn"
            note = ("Faster than synchronous: encoder CPR or gear ratio wrong" if per_hz > MOTOR_SYNC_RPM_PER_HZ*1.003
                    else "Very high slip, VFD/encoder fault" if per_hz < 27 else "")
            add("motor rpm per VFD Hz", per_hz, f"27.0-{MOTOR_SYNC_RPM_PER_HZ:.1f}", status, note)
            add("crank rpm", motor_rpm/s.gear_ratio, f"{hz:.1f} Hz VFD", "info")
    scale = ctx.get("load_scale")
    if scale:
        if scale["firmware_lbf_per_count"] is None:
            add("load cell scale", None, f"{scale['true_lbf_per_count']:.7f} lbf/count", "warn",
                "Firmware scale not readable from ADC_Raw/Force_lbf; force not rescaled")
        else:
            add("firmware load scale (lbf/count)", scale["firmware_lbf_per_count"],
                f"{scale['true_lbf_per_count']:.7f}", "pass" if abs(scale["gain"]-1) < 1e-3 else "info",
                f"Rescaled x{scale['gain']:.4f} for {scale['cell_capacity_lbf']:.0f} lbf, "
                f"{scale['cell_sensitivity_mv_v']:g} mV/V cell")
        peak = ctx.get("peak_force_lbf")
        if peak is not None:
            fraction = peak/scale["cell_capacity_lbf"]
            add("peak |force| / cell capacity", fraction, "< 1.0 (safe overload 1.5)",
                "pass" if fraction < 1 else "warn", f"{peak:.1f} lbf")
    cpr = ctx.get("counts_check")
    if cpr:
        rel = cpr["relative_difference"]
        add("counts per crank rev from force period", cpr["counts_per_crank_rev"],
            f"{s.counts_per_crank_rev:.0f} (cpr {s.encoder_cpr} x ratio {s.gear_ratio})",
            "pass" if abs(rel) < 2e-3 else "warn",
            f"{100*rel:+.3f}%; implied ratio {cpr['counts_per_crank_rev']/s.encoder_cpr:.4f}; "
            f"{cpr['revolutions']:.1f} rev")
    if ctx["dropped"] is not None:
        rows_total = max(1, len(ctx["t"]))
        add("missing ADC conversions", ctx["dropped"], "0",
            "pass" if ctx["dropped"] == 0 else "warn",
            f"{100*ctx['dropped']/rows_total:.2f}% of rows; never interpolated")
    offset = ctx["offset"]
    if "offset_lbf" in offset:
        add("force at full compression / full extension (lbf)",
            [offset["full_compression_lbf"], offset["full_extension_lbf"]], "close",
            "info", "Difference = gas-force change with rod insertion + friction")
    force = ctx["force"]
    centers, med = _binned_by_angle(theta, force, sel, 5)
    if med is not None and np.isfinite(med).sum() > 50:
        peak_v = np.degrees(np.arccos(r/h))
        hi, lo = float(centers[np.nanargmax(med)]), float(centers[np.nanargmin(med)])
        worst = max(min(_angle_distance(x, peak_v), _angle_distance(x, 360-peak_v)) for x in (hi, lo))
        add("theta of force max / min (deg)", [hi, lo], f"near {peak_v:.0f} / {360-peak_v:.0f}",
            "pass" if worst <= 30 else "warn",
            "" if worst <= 30 else "Zero error, wrong force sign, or a spring is installed")
    lag = ctx["lag"]
    if lag:
        separable = lag["lag_stiffness_correlation"] < .95
        add("force lag behind velocity (crank deg)", lag["force_lag_deg"], "~0 (ADC alone: "
            f"{lag['adc_delay_share_deg']:.2f})",
            ("pass" if abs(lag["force_lag_deg"]) <= 3 else "warn") if separable else "info",
            ("Encoder zero error, ADC delay or compliance (gas stiffness fitted separately: "
             f"{lag['position_stiffness_lbf_per_in']:.2f} lbf/in). If the zero was set by eye, re-zero at "
             "minimum exposed shaft, or try --phase-correction-deg "
             f"{lag['suggested_phase_correction_deg']:.1f}. 1 deg = ~1.7% velocity error near reversals")
            if separable else "Lag and gas stiffness cannot be separated in this run (nearly linear damper)")
    near = sel & np.isfinite(velocity) & np.isfinite(force)
    if near.sum() > 200:
        peak = np.percentile(np.abs(velocity[near]), 99)
        comp = near & (velocity < 0) & (velocity > -.05*peak)
        reb = near & (velocity > 0) & (velocity < .05*peak)
        if comp.sum() >= 5 and reb.sum() >= 5:
            add("force step across v=0 (rebound - compression, lbf)",
                float(np.median(force[reb])-np.median(force[comp])), "small (2x friction)", "info",
                "Large values: zero error or delay")
    if s.force_cutoff > 0 and ctx["crank_hz"]:
        good = s.force_cutoff >= 10*ctx["crank_hz"]
        add("force cutoff vs 10x crank frequency (Hz)", s.force_cutoff, f">= {10*ctx['crank_hz']:.2f}",
            "pass" if good else "warn", "" if good else "Cutoff reshapes the real force signal")
    if s.vel_cutoff > 0:
        add("velocity cutoff", s.vel_cutoff, f"0 or = force cutoff ({s.force_cutoff})",
            "pass" if s.vel_cutoff == s.force_cutoff else "warn",
            "Velocity is analytic and needs no filtering; mismatched cutoffs misalign F and v")
    return rows


# ---------------------------------------------------------------------------
# F-V binning and fits
# ---------------------------------------------------------------------------
def bin_fv(velocity, force, num_bins=35, min_count=3, stroke=None):
    """Preserve measured signs, full speed range, counts and force spread.

    With stroke ids, each stroke is reduced to its median within a bin first and the median
    is taken across strokes, so every stroke counts once. Without this, a run
    whose force drifts (shock heating) gives medians that jump between strokes.
    The 10-90% band is then the stroke-to-stroke spread.
    """
    valid = np.isfinite(velocity) & np.isfinite(force)
    stroke = np.zeros(len(valid), int) if stroke is None else np.asarray(stroke)
    velocity, force, stroke = np.asarray(velocity)[valid], np.asarray(force)[valid], stroke[valid]
    columns = ["Branch", "Speed_in_s", "Force_median_lbf", "Force_p10_lbf", "Force_p90_lbf", "Count"]
    if not len(velocity) or np.max(np.abs(velocity)) == 0:
        return pd.DataFrame(columns=columns)
    edges = np.linspace(0, np.max(np.abs(velocity)), num_bins+1)
    records = []
    for branch, direction in (("Compression", velocity < 0), ("Rebound", velocity > 0)):
        speed, f, ids = np.abs(velocity[direction]), force[direction], stroke[direction]
        bins = np.searchsorted(edges, speed, side="right")-1
        bins[bins == num_bins] = num_bins-1
        for b in range(num_bins):
            m = bins == b
            if np.count_nonzero(m) >= min_count:
                groups = pd.DataFrame(dict(id=ids[m], v=speed[m], f=f[m])).groupby("id").median()
                if len(groups) > 1:
                    p10, median, p90 = np.percentile(groups.f, [10, 50, 90])
                    centre = float(np.median(groups.v))
                else:
                    p10, median, p90 = np.percentile(f[m], [10, 50, 90])
                    centre = float(np.median(speed[m]))
                records.append([branch, centre, median, p10, p90, int(m.sum())])
    return pd.DataFrame(records, columns=columns)


def fit_fv_lines(bins):
    """OLS of direction medians, equal weight per occupied speed bin.

    F = intercept + slope_speed * |v|. Signed-velocity slope c is
    -slope_speed for compression, +slope_speed for rebound. Do not take abs:
    opposite sensor polarity must remain visible. c summarizes this measured
    speed range; it does not isolate hydraulic damping or assume zero preload.
    """
    fits = {}
    for branch, direction in (("Compression", -1), ("Rebound", 1)):
        half = bins[bins.Branch == branch]
        x = half.Speed_in_s.to_numpy(dtype=float)
        y = half.Force_median_lbf.to_numpy(dtype=float)
        valid = np.isfinite(x) & np.isfinite(y)
        x, y = x[valid], y[valid]
        if len(x) < 3 or np.ptp(x) <= np.finfo(float).eps * max(1, np.max(np.abs(x))):
            continue
        # Center the independent variable for a stable free-intercept fit.
        xc, yc = x-x.mean(), y-y.mean()
        slope = float(np.dot(xc, yc)/np.dot(xc, xc))
        intercept = float(y.mean()-slope*x.mean())
        residual = y-(intercept+slope*x)
        sse, sst = float(np.dot(residual, residual)), float(np.dot(yc, yc))
        fits[branch] = dict(
            slope_force_vs_speed_lbf_s_per_in=slope,
            c_lbf_s_per_in=direction*slope,
            intercept_lbf=intercept,
            r_squared_medians=(1-sse/sst) if sst > 0 else None,
            median_rmse_lbf=float(np.sqrt(sse/len(x))),
            speed_min_in_s=float(x.min()), speed_max_in_s=float(x.max()),
            speed_bins=len(x),
            method="OLS of direction medians; equal weight per occupied speed bin; free intercept",
        )
    return fits


def _two_stage_candidate(x, y, min_side=6):
    """Fit a continuous hinge; each side must cover >=20% of measured speed.

    Normalize speed and center force for numerical stability. Search each
    admissible interval to avoid selecting just one local minimum for the knee.
    This helper proposes a model; it does not decide whether to use it.
    """
    order = np.argsort(x)
    x, y = np.asarray(x)[order], np.asarray(y)[order]
    n, span = len(x), float(np.ptp(x))
    if n < 2*min_side or span <= 0:
        return None
    u = (x-x[0])/span
    centered = y-y.mean()
    lower, upper = max(.2, u[min_side-1]), min(.8, u[-min_side-1])
    if lower > upper:
        return None

    def solve(knee):
        design = np.column_stack((np.ones(n), u, np.maximum(0, u-knee)))
        coeff, _, rank, _ = np.linalg.lstsq(design, centered, rcond=None)
        if rank < 3:
            return float("inf"), coeff
        residual = centered-design@coeff
        return float(residual@residual), coeff

    boundaries = np.unique(np.r_[lower, u[(u > lower) & (u < upper)], upper])
    candidates = [(float(k), *solve(k)) for k in boundaries]
    for left, right in zip(boundaries[:-1], boundaries[1:]):
        optimum = minimize_scalar(lambda k: solve(k)[0], bounds=(left, right),
                                  method="bounded", options={"xatol": 1e-8})
        if optimum.success:
            candidates.append((float(optimum.x), *solve(optimum.x)))
    knee, sse, coeff = min(candidates, key=lambda item: item[1])
    if not np.isfinite(sse):
        return None
    slope_low, slope_high = float(coeff[1]/span), float((coeff[1]+coeff[2])/span)
    return dict(knee_speed_in_s=float(x[0]+knee*span),
                low_speed_slope_force_vs_speed_lbf_s_per_in=slope_low,
                high_speed_slope_force_vs_speed_lbf_s_per_in=slope_high,
                intercept_lbf=float(y.mean()+coeff[0]-slope_low*x[0]), sse=sse)


def fitted_force(fit, speed):
    """Evaluate only the model; never modify the measured force samples."""
    speed = np.asarray(speed, dtype=float)
    if fit.get("model") == "two_stage":
        low = fit["low_speed_slope_force_vs_speed_lbf_s_per_in"]
        high = fit["high_speed_slope_force_vs_speed_lbf_s_per_in"]
        return fit["intercept_lbf"] + low*speed + (high-low)*np.maximum(0, speed-fit["knee_speed_in_s"])
    return fit["intercept_lbf"] + fit["slope_force_vs_speed_lbf_s_per_in"]*speed


def fit_fv_models(bins, mode="auto"):
    """Select a line or supported continuous two-stage fit per direction.

    Conservative descriptive gates, not a test of shock valving: >=6 median
    points and >=20% speed span on each side; >=30% residual reduction;
    BIC improvement >=10 (counting the searched knee as a fourth parameter);
    >=20% prediction-error reduction in five interleaved held-out folds with
    the knee re-estimated in each fold; knees agree within 20% of speed span.
    Free intercept, signed c and equal weights preserve the existing convention.
    """
    if mode not in ("auto", "linear"):
        raise ValueError("fit mode must be auto or linear")
    models = {}
    for branch, line in fit_fv_lines(bins).items():
        diagnostics = dict(selected_reason="Single line requested" if mode == "linear" else
                           "Insufficient speed support for two stages")
        models[branch] = dict(line, model="linear", selection=diagnostics)
        if mode == "linear":
            continue
        half = bins[bins.Branch == branch].sort_values("Speed_in_s")
        x, y = half.Speed_in_s.to_numpy(float), half.Force_median_lbf.to_numpy(float)
        valid = np.isfinite(x) & np.isfinite(y)
        x, y = x[valid], y[valid]
        n = len(x)
        candidate = _two_stage_candidate(x, y)
        if candidate is None:
            continue
        line_sse = float(np.sum((y-fitted_force(line, x))**2))
        # Avoid inventing a knee from roundoff in exact straight/constant data.
        floor = np.finfo(float).eps*max(float(np.sum((y-y.mean())**2)), 1.)
        if line_sse <= floor:
            diagnostics["selected_reason"] = "Single line already fits within numerical precision"
            continue
        reduction = 1-candidate["sse"]/line_sse
        bic_gain = n*np.log(line_sse/max(candidate["sse"], floor))-2*np.log(n)
        diagnostics.update(residual_reduction_fraction=float(reduction), bic_improvement=float(bic_gain))
        if reduction < .30 or bic_gain < 10:
            diagnostics["selected_reason"] = "Two stages do not improve fit enough after complexity penalty"
            continue
        line_cv, hinge_cv, knees = 0., 0., []
        for fold in range(5):
            held_out = np.arange(n) % 5 == fold
            train_x, train_y = x[~held_out], y[~held_out]
            trial = _two_stage_candidate(train_x, train_y, min_side=4)
            if trial is None:
                break
            centered_x = train_x-train_x.mean()
            slope = float(centered_x@(train_y-train_y.mean())/(centered_x@centered_x))
            predicted_line = train_y.mean()+slope*(x[held_out]-train_x.mean())
            line_cv += float(np.sum((y[held_out]-predicted_line)**2))
            hinge_cv += float(np.sum((y[held_out]-fitted_force(dict(trial, model="two_stage"), x[held_out]))**2))
            knees.append(trial["knee_speed_in_s"])
        cv_reduction = 1-hinge_cv/line_cv if line_cv > floor else 0.
        knee_spread = float(np.ptp(knees)/np.ptp(x)) if knees else 1.
        diagnostics.update(held_out_error_reduction_fraction=float(cv_reduction),
                           held_out_knee_spread_fraction=knee_spread, held_out_folds=len(knees))
        if len(knees) != 5 or cv_reduction < .20 or knee_spread > .20:
            diagnostics["selected_reason"] = "Two-stage prediction or knee location is not stable in held-out checks"
            continue
        direction = -1 if branch == "Compression" else 1
        sse = candidate.pop("sse")
        sst = float(np.sum((y-y.mean())**2))
        diagnostics["selected_reason"] = "Supported two-stage fit; all selection checks passed"
        models[branch] = dict(candidate, model="two_stage", selection=diagnostics,
            low_speed_c_lbf_s_per_in=direction*candidate["low_speed_slope_force_vs_speed_lbf_s_per_in"],
            high_speed_c_lbf_s_per_in=direction*candidate["high_speed_slope_force_vs_speed_lbf_s_per_in"],
            r_squared_medians=1-sse/sst if sst > 0 else None,
            median_rmse_lbf=float(np.sqrt(sse/n)), speed_bins=n,
            speed_min_in_s=float(x.min()), speed_max_in_s=float(x.max()),
            method="Continuous two-stage OLS of direction medians; equal bin weights; free intercept; searched knee")
    return models


# ---------------------------------------------------------------------------
# Main analysis
# ---------------------------------------------------------------------------
def _json_safe(value):
    if isinstance(value, dict):
        return {str(k): _json_safe(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_json_safe(v) for v in value]
    if isinstance(value, (np.integer,)):
        return int(value)
    if isinstance(value, (np.bool_,)):
        return bool(value)
    if isinstance(value, (float, np.floating)):
        return float(value) if np.isfinite(value) else None
    return value


def analyze(df, settings=None, file_model=None):
    """Analyze one capture.

    file_model: geometry the firmware declared in its [MODEL] lines (from the
    sidecar written by dynologger.py), or None.
    """
    s = settings or Settings()
    s.validate()
    out = df.copy()
    t, time_source = sample_times(df)
    dt = np.diff(t)
    nominal = np.median(dt[dt > 0])
    unique = np.r_[True, dt > 0]
    n = len(df)
    messages = []
    raw = df.Force_lbf.to_numpy(dtype=float)
    adc = df.ADC_Raw.to_numpy(dtype=float)
    adc_ok = np.isfinite(raw) & np.isfinite(adc) & (adc > -8388608) & (adc < 8388607)
    modern = "Axial_Velocity_in_s" in df
    # Load-cell scale: rescale the firmware's lbf/count to the real cell.
    true_scale = load_scale_lbf_per_count(s.cell_capacity_lbf, s.cell_sensitivity_mv_v)
    firmware_scale = logged_load_scale(adc, raw)
    if firmware_scale is None:
        force_gain = 1.0
        messages.append("Could not read the firmware load scale from ADC_Raw/Force_lbf; force not rescaled.")
    else:
        force_gain = true_scale/firmware_scale
        raw = raw*force_gain
        if abs(force_gain-1) > 1e-3:
            messages.append(f"Force rescaled x{force_gain:.4f}: firmware {firmware_scale:.7f} lbf/count, "
                            f"cell {true_scale:.7f} lbf/count ({s.cell_capacity_lbf:.1f} lbf at "
                            f"{s.cell_sensitivity_mv_v:g} mV/V).")
    load_scale = dict(cell_capacity_lbf=s.cell_capacity_lbf, cell_sensitivity_mv_v=s.cell_sensitivity_mv_v,
                      true_lbf_per_count=true_scale, firmware_lbf_per_count=firmware_scale, gain=force_gain)

    # Geometry declared by the firmware must agree with the analysis settings.
    declared = (file_model or {}).get("model", file_model) or {}
    declared_diff = model_differences(declared, s, ("crank_radius", "upper_height", "upper_offset",
                                                    "lever_ratio", "cell_axis"))
    if declared_diff:
        text = "; ".join(f"{k}: file {a}, analysis {b}" for k, a, b in declared_diff)
        if not s.allow_model_mismatch:
            raise ValueError(f"Firmware-declared geometry differs from analysis settings ({text}). "
                             "Pass the measured values explicitly, or --allow-model-mismatch.")
        messages.append(f"Firmware-declared geometry overridden by analysis settings: {text}.")
    if "gear_ratio" in declared and abs(declared["gear_ratio"]-s.gear_ratio) > 1e-6:
        messages.append(f"Firmware assumed a {declared['gear_ratio']:g}:1 ratio; analysis uses "
                        f"{s.gear_ratio:g}:1 (measured). Firmware velocity/phase columns are not used.")

    logged = logged_model(df) if modern else None
    motion_valid_fw = df.Motion_Valid.to_numpy() == 1 if modern else np.ones(n, bool)
    vfd_hz = df.VFD_Freq_Setting.to_numpy(float)/10 if "VFD_Freq_Setting" in df else None

    if modern:
        required = {"Motion_Valid", "Axial_Force_Valid", "Force_Corrected_lbf", "Extension_From_Zero_in"}
        if not required.issubset(df):
            raise ValueError(f"Incomplete modern CSV: missing {sorted(required-set(df))}")
    differences = model_differences(logged, s) if logged else []
    explicit_phase = s.phase_offset_deg is not None or s.phase_correction_deg != 0
    if not modern:
        mode = "recompute"
    elif s.motion == "auto":
        mode = "recompute" if (differences or explicit_phase) else "firmware"
        if logged is None and not explicit_phase:
            messages.append("Could not read the firmware's model from this file (no crank motion "
                            "or missing columns); firmware motion columns used unverified.")
    else:
        mode = s.motion

    theta, omega = np.full(n, np.nan), np.full(n, np.nan)
    if mode == "firmware":
        velocity = df.Axial_Velocity_in_s.to_numpy(dtype=float).copy()
        extension = df.Extension_From_Zero_in.to_numpy(dtype=float).copy()
        velocity[~motion_valid_fw] = np.nan
        extension[~motion_valid_fw] = np.nan
        force = df.Force_Corrected_lbf.to_numpy(dtype=float)*force_gain
        force_valid = adc_ok & (df.Axial_Force_Valid.to_numpy() == 1) & np.isfinite(force)
        cosine = df.Projection_Cosine.to_numpy(float) if "Projection_Cosine" in df else np.full(n, np.nan)
        shock_angle = df.Shock_Angle_deg.to_numpy(float) if "Shock_Angle_deg" in df else np.full(n, np.nan)
        if "Crank_Phase_rad" in df:
            theta = df.Crank_Phase_rad.to_numpy(float).copy()
            theta[~motion_valid_fw] = np.nan
        if "RPM" in df:
            ratio = (logged["counts_per_crank_rev"]/s.encoder_cpr
                     if logged and "counts_per_crank_rev" in logged else s.gear_ratio)
            omega = df.RPM.to_numpy(float)/ratio*2*np.pi/60
        motion_source = "Firmware motion columns (file model matches analysis settings)"
        if differences:
            motion_source = "Firmware motion columns (FORCED; file model differs from analysis settings)"
            messages.append("Firmware motion used although it differs from the analysis model: "
                            + "; ".join(f"{k}: file {a:.6g}, analysis {b:.6g}" if not isinstance(a, str)
                                        else f"{k}: file {a}, analysis {b}" for k, a, b in differences))
        if not np.any(np.isfinite(velocity)):
            messages.append("Firmware motion invalid: measure pivot coordinates and set physical zero.")
    else:
        if differences:
            messages.append("Motion recomputed from encoder counts because the firmware model differs: "
                            + "; ".join(f"{k}: file {a:.6g}, analysis {b:.6g}" if not isinstance(a, str)
                                        else f"{k}: file {a}, analysis {b}" for k, a, b in differences))
        if s.phase_offset_deg is not None:
            phase0, phase_note = np.deg2rad(s.phase_offset_deg), "explicit --phase-offset-deg"
        elif logged and "phase_offset_rad" in logged:
            phase0, phase_note = logged["phase_offset_rad"], "firmware zero (operator-set full compression)"
        else:
            phase0, phase_note = None, None
        direction = s.encoder_direction or (logged or {}).get("encoder_direction", 1)
        if phase0 is None and s.estimate_phase and "Enc_Raw" in df:
            use = unique & adc_ok & (t >= s.skip_s) & (t <= t[-1]-s.trim_s)
            phase0, estimate = estimate_phase_offset(df, t, s, direction, time_source,
                                                     s.force_sign*s.lever_ratio*raw, use)
            if phase0 is not None:
                phase_note = (f"ESTIMATED from the force pattern ({estimate['phase_offset_deg']:.1f} deg; "
                              f"fit rms {estimate['residual_rms_lbf']:.2f} lbf vs next-best zero "
                              f"{estimate['next_best_residual_rms_lbf'] or float('nan'):.2f} lbf)")
                messages.append(f"No crank zero recorded: zero {phase_note}. Re-zero the rig for "
                                "certified results.")
            else:
                messages.append(f"Crank zero could not be estimated: {estimate['reason']}.")
        if "Enc_Raw" not in df or phase0 is None:
            velocity, extension, cosine, shock_angle = (np.full(n, np.nan) for _ in range(4))
            messages.append("No crank-angle reference: legacy or unzeroed captures need "
                            "--phase-offset-deg (theta at Enc_Raw=0, 0 = full compression). "
                            "No velocity inferred.")
            motion_source = "Unavailable (no phase reference)"
        else:
            kin = motion_from_counts(df, t, s, phase0, direction, time_source)
            theta, omega = kin["theta"], kin["omega"]
            velocity, extension = kin["velocity"], kin["extension"]
            cosine, shock_angle = kin["projection_cosine"], np.degrees(kin["shock_angle"])
            if modern:
                for arr in (velocity, extension, theta, omega, cosine, shock_angle):
                    arr[~motion_valid_fw] = np.nan
            motion_source = (f"Recomputed from encoder counts: {s.encoder_cpr} counts/motor rev x "
                             f"{s.gear_ratio:g} motor rev/crank rev; phase from {phase_note}"
                             + (f" + {s.phase_correction_deg:g} deg correction" if s.phase_correction_deg else ""))
            if not modern:
                messages.append("Legacy phase reference is user-supplied and cannot be certified from these columns.")
        # Force: raw vertical cell reading -> axial, F = lever*F_cell/cos(beta).
        force = s.lever_ratio*raw
        if s.cell_axis == "vertical":
            has_cos = np.isfinite(cosine)
            force = np.where(has_cos, force/np.where(has_cos, cosine, 1), force)
            if not has_cos.any():
                messages.append("Shock angle unknown: force shown without the 1/cos(beta) correction (max 0.53%).")
        force_valid = adc_ok & np.isfinite(force)
    motion_valid = np.isfinite(velocity)

    force = s.force_sign*(force-s.force_zero_lbf)
    force[~force_valid] = np.nan
    if s.force_delay_ms:
        force = shift_force(t, force, s.force_delay_ms, unique, s.gap_factor)
        messages.append(f"Force delayed by {s.force_delay_ms:g} ms (firmware FORCE_SAMPLE_DELAY_US must stay 0).")
    force = lowpass_at_times(t, force, s.force_cutoff, s.gap_factor)
    velocity = lowpass_at_times(t, velocity, s.vel_cutoff, s.gap_factor)
    window = (t >= s.skip_s) & (t <= t[-1]-s.trim_s)
    valid = unique & np.isfinite(force) & np.isfinite(velocity)
    dropped = None
    if "ADC_Sequence" in df:
        delta = np.diff(df.ADC_Sequence.to_numpy(dtype=float)) % 2**32
        if np.any(delta > 2**31):
            raise ValueError("ADC sequence goes backwards; separate sessions")
        # Repeated conversion numbers are not independent force measurements.
        valid &= np.r_[True, delta > 0]
        dropped = int(np.maximum(delta-1, 0).sum())
        if dropped:
            messages.append(f"{dropped} ADC conversions missing between logged rows.")
        if np.any(delta == 0):
            messages.append("Repeated ADC sequence rows excluded from F-V.")
    selected = valid & window

    # Gas force + tare from the zero-velocity points (always reported).
    offset = reversal_offset(theta, force, selected) if np.isfinite(theta).any() else {}
    if s.gas_offset == "reversal":
        if "offset_lbf" in offset:
            force = force-offset["offset_lbf"]
            messages.append(f"Subtracted reversal-point offset {offset['offset_lbf']:.3f} lbf "
                            "(mean force at full compression and full extension).")
        else:
            messages.append("Reversal offset requested but unavailable (needs crank angle).")
    if not np.any(selected):
        messages.append("No valid F-V samples in requested window; force diagnostics still saved.")
    if np.any(dt == 0):
        messages.append("Duplicate timestamps retained; later duplicate rows excluded from F-V.")
    if np.any(dt > nominal*s.gap_factor):
        messages.append("Acquisition gaps detected; filtering/delay interpolation do not cross gaps.")

    counts_check = None
    if "Enc_Raw" in df:
        in_window = window & adc_ok
        counts_check = estimate_counts_per_rev(unwrap_counts(df.Enc_Raw.to_numpy(float))[in_window],
                                               raw[in_window], s.counts_per_crank_rev)
        if counts_check and abs(counts_check["relative_difference"]) > 2e-3:
            messages.append(f"Force repeats every {counts_check['counts_per_crank_rev']:.0f} counts, not the "
                            f"configured {s.counts_per_crank_rev:.0f}: check --gear-ratio/--encoder-cpr.")
    lag = force_velocity_lag(theta, omega, force, s) if np.isfinite(theta[selected]).any() else None
    if s.gas_offset in ("stiffness", "gas"):
        # Position-dependent force (gas spring, or a spring/bump stop if fitted)
        # makes each speed appear at two force levels, which opens the F-V loop.
        # Remove k*(x - r) so F-V shows the velocity-dependent part, referenced
        # to mid-stroke.
        if lag and lag["position_stiffness_lbf_per_in"] is not None and lag["lag_stiffness_correlation"] < .95:
            k = lag["position_stiffness_lbf_per_in"]
            force = force-k*(np.asarray(extension, float)-s.crank_radius)
            messages.append(f"Subtracted position stiffness {k:.2f} lbf/in x (extension - {s.crank_radius:g} in): "
                            "F-V shows velocity-dependent force referenced to mid-stroke.")
        else:
            messages.append("Stiffness subtraction requested but stiffness could not be separated from lag; "
                            "position force left in.")
    if s.gas_offset == "gas":
        # Static gas force + tare: mean force at the two reversals. Unchanged by
        # the k*(x - r) term (equal and opposite at the two ends).
        if "offset_lbf" in offset:
            force = force-offset["offset_lbf"]
            messages.append(f"Gas compensation: subtracted static force {offset['offset_lbf']:.2f} lbf "
                            "(mean of full-compression and full-extension force).")
        else:
            messages.append("Static gas force unavailable (needs crank angle); not subtracted.")
    half = stroke_half(theta, omega, velocity, t, s)
    if s.fv_half == "both":
        fv_used = selected.copy()
    else:
        fv_used = selected & (half == (-1 if s.fv_half == "decel" else 1))
    peaks = peak_velocity_points(t, velocity, force, selected, s.gap_factor)
    for branch, point in peaks.items():
        first, last = point["first_stroke_force_lbf"], point["last_stroke_force_lbf"]
        if point["strokes"] >= 4 and abs(first) > 5 and abs(last-first) > .1*abs(first):
            messages.append(f"{branch} force at peak speed changed {100*(last-first)/abs(first):+.0f}% during the run "
                            f"({first:.1f} to {last:.1f} lbf): shock heating/fade or aeration. Warm up the shock "
                            "first; the curve is the median across strokes.")
    stroke = np.zeros(len(t), int)
    for number, seg in enumerate(segments(t, fv_used, s.gap_factor)):
        stroke[seg] = 2*number*len(t)+np.r_[0, np.cumsum(np.diff(np.sign(velocity[seg])) != 0)]
    if lag and not lag["force_increases_with_extension_velocity"]:
        messages.append("Force FALLS as rebound speed rises (rebound reads negative): load-cell polarity is "
                        "reversed or the crank zero is 180 deg off. Check wiring/zero, or rerun with "
                        "--force-sign -1 if the polarity is known to be reversed.")
    crank_hz = float(np.nanmedian(np.abs(omega[selected]))/(2*np.pi)) if np.isfinite(omega[selected]).any() else None
    ctx = dict(t=t, selected=selected, window=window, theta=theta, omega=omega, velocity=velocity,
               extension=extension, force=force, projection_cosine=np.asarray(cosine, float),
               shock_angle_deg=np.asarray(shock_angle, float), motion_valid=motion_valid,
               force_valid=force_valid, vfd_hz=vfd_hz, dropped=dropped, offset=offset, lag=lag,
               counts_check=counts_check, crank_hz=crank_hz, load_scale=load_scale,
               peak_force_lbf=float(np.nanmax(np.abs(force[window]))) if np.isfinite(force[window]).any() else None)
    checks = validation_checks(ctx, s)

    for column, values in (("Analysis_Time_s", t), ("Analysis_Crank_Phase_rad", theta),
                           ("Analysis_Omega_rad_s", omega), ("Analysis_Extension_in", extension),
                           ("Analysis_Velocity_in_s", velocity), ("Analysis_Shock_Angle_deg", shock_angle),
                           ("Analysis_Projection_Cosine", cosine), ("Analysis_Force_lbf", force),
                           ("Analysis_Valid", valid.astype(int)), ("Analysis_In_Window", window.astype(int)),
                           ("Analysis_Stroke_Half", half), ("Analysis_Used_FV", fv_used.astype(int))):
        out[column] = values
    bins = bin_fv(velocity[fv_used], force[fv_used], s.num_bins, s.min_count, stroke[fv_used])
    fits = fit_fv_lines(bins)
    models = fit_fv_models(bins, s.fit_mode)
    average_c = (fits["Compression"]["c_lbf_s_per_in"] + fits["Rebound"]["c_lbf_s_per_in"])/2 if len(fits) == 2 else None
    for branch, fit in fits.items():
        r2 = fit["r_squared_medians"]
        if r2 is not None and r2 < .5:
            messages.append(f"{branch} linear fit explains less than half the median-force variation (R2={r2:.3f}); a single c is a weak summary of this branch.")
    force_convention = None
    if lag:
        force_convention = ("+ force rises with extension (rebound) velocity"
                            if lag["force_increases_with_extension_velocity"]
                            else "+ force rises with compression velocity")
    report = dict(samples=n, duration_s=float(t[-1]), time_source=time_source,
                  median_interval_s=float(nominal), median_interval_rate_hz=float(1/nominal),
                  mean_logged_rate_hz=float((n-1)/t[-1]), max_interval_s=float(dt.max()),
                  duplicate_timestamps=int((dt == 0).sum()), large_gaps=int((dt > nominal*s.gap_factor).sum()),
                  missing_adc_conversions_between_rows=dropped, invalid_force_rows=int((~force_valid).sum()),
                  zero_force_readings_preserved=int((raw == 0).sum()), valid_fv_samples=int(fv_used.sum()),
                  in_window_samples=int(selected.sum()), fv_half=s.fv_half, peak_velocity_points=peaks,
                  motion_source=motion_source, settings=asdict(s),
                  analysis_model=dict(crank_radius_in=s.crank_radius, upper_height_in=s.upper_height,
                                      upper_offset_in=s.upper_offset, d_over_r=s.upper_height/s.crank_radius,
                                      gear_ratio=s.gear_ratio, encoder_cpr=s.encoder_cpr,
                                      counts_per_crank_rev=s.counts_per_crank_rev, cell_axis=s.cell_axis,
                                      lever_ratio=s.lever_ratio),
                  logged_firmware_model=logged, declared_firmware_model=declared or None,
                  conventions=dict(theta="0 = full compression (crank pin at top)",
                                   velocity="+ = extension/rebound, - = compression",
                                   extension="0 at full compression, 2r at full extension",
                                   force=f"measured sign x force_sign ({s.force_sign:+d}); {force_convention or 'not determined'}"),
                  load_scale=load_scale,
                  crank_frequency_hz=crank_hz, reversal_offset=offset, force_velocity_lag=lag,
                  counts_per_rev_check=counts_check, validation=checks, warnings=messages,
                  linear_fits=fits, average_c_lbf_s_per_in=average_c,
                  fv_models=models,
                  fit_selection=("Auto: six bins and 20% speed span per side; 30% residual reduction; BIC gain >=10; five-fold held-out improvement >=20%; knee spread <=20% of speed span. Descriptive evidence only, not a physical valving diagnosis." if s.fit_mode == "auto" else "Single line requested for each branch; no knee selection."),
                  c_interpretation="Signed dF/dv from direction median fits, with free intercept. average_c is the arithmetic mean of whole-range compression and rebound LINEAR slopes. Stage c values describe the ranges below/above each branch's independent knee. Effective load-path slopes, not isolated hydraulic damping.",
                  physical_accuracy="Requires measured geometry, ratio/phase, known-load calibration and measured delay. Load-path force includes gas force, seal friction and inertia.")
    # Segment averages require both branches to support two stages. Their knees
    # are estimated independently, so these averages do not define a shared knee.
    if len(models) == 2 and all(fit["model"] == "two_stage" for fit in models.values()):
        report["average_low_speed_c_lbf_s_per_in"] = float(np.mean([fit["low_speed_c_lbf_s_per_in"] for fit in models.values()]))
        report["average_high_speed_c_lbf_s_per_in"] = float(np.mean([fit["high_speed_c_lbf_s_per_in"] for fit in models.values()]))
    report["plot_note"] = (f"r={s.crank_radius:g} in, h={s.upper_height:g} in, ratio {s.gear_ratio:g}:1, "
                           f"{s.cell_axis} cell, lever {s.lever_ratio:g}")
    return out, bins, _json_safe(report)


# ---------------------------------------------------------------------------
# Delay scan (Section 5.4): run on the same shock at two or more speeds.
# ---------------------------------------------------------------------------
def delay_scan(filepaths, settings, delays_ms=None):
    """Low-speed loop width vs candidate ADC delay for several captures.

    Loop width from a delay error grows with crank speed; friction and
    compliance loops do not scale that way. The delay where loop width is
    most nearly the same at all speeds is the measured delay. Report only.
    """
    delays_ms = np.arange(0, 12.01, 0.5) if delays_ms is None else np.asarray(delays_ms, float)
    rows = []
    for path in filepaths:
        s = Settings(**{**asdict(settings), "force_delay_ms": 0.0, "gas_offset": "none"})
        sidecar = load_sidecar(path)
        out, _, report = analyze(load_data(path), s, sidecar)
        t = out.Analysis_Time_s.to_numpy(float)
        v = out.Analysis_Velocity_in_s.to_numpy(float)
        f = out.Analysis_Force_lbf.to_numpy(float)
        used = out.Analysis_Used_FV.to_numpy() == 1
        unique = np.r_[True, np.diff(t) > 0]
        widths = [low_speed_loop_width(t, v, shift_force(t, f, d, unique, s.gap_factor) if d else f,
                                       used, s.gap_factor) for d in delays_ms]
        lag = report["force_velocity_lag"] or {}
        rows.append(dict(file=Path(path).name, crank_hz=report["crank_frequency_hz"], widths_lbf=widths,
                         force_lag_deg=lag.get("force_lag_deg")))
    result = dict(delays_ms=delays_ms.tolist(), files=rows,
                  requirement="Same shock, same encoder zero (no re-zero between runs), different speeds.")
    speeds = [r["crank_hz"] for r in rows if r["crank_hz"]]
    if len(rows) >= 2 and speeds and max(speeds) > 1.3*min(speeds):
        spread = np.nanstd(np.array([r["widths_lbf"] for r in rows]), axis=0)
        result["width_spread_lbf"] = spread.tolist()
        best = int(np.nanargmin(spread))
        if best == len(delays_ms)-1 or spread[best] > .8*np.nanmax(spread):
            result["note"] = ("No clear minimum in the scanned range: loops are dominated by something other "
                              "than delay (a different encoder zero per run, gas force, or a changed shock).")
        else:
            result["speed_independent_delay_ms"] = float(delays_ms[best])
        # Lag = zero error + omega*delay, so a line through lag vs omega gives the delay.
        pairs = [(2*np.pi*r["crank_hz"], np.radians(r["force_lag_deg"])) for r in rows
                 if r["crank_hz"] and r["force_lag_deg"] is not None]
        if len(pairs) >= 2:
            w, lag = np.array(pairs).T
            slope, intercept = np.polyfit(w, lag, 1)
            result["lag_fit_delay_ms"] = float(slope*1000)
            result["lag_fit_zero_error_deg"] = float(np.degrees(intercept))
    else:
        result["note"] = "Need captures at clearly different speeds (e.g. 10 and 30 Hz) to pick a delay."
    return _json_safe(result)


# ---------------------------------------------------------------------------
# Plot and CLI
# ---------------------------------------------------------------------------
def plot_analysis(out, bins, report, filepath, show=False, raw_only=False):
    fig, axes = plt.subplots(2, 3, figsize=(19, 10), constrained_layout=True)
    t = out.Analysis_Time_s
    force_label = "Axial force (lbf)"
    convention = report.get("conventions", {}).get("force", "")
    axes[0, 0].plot(t, out.Force_lbf, lw=.6, color="0.6", label="Recorded cell force (Force_lbf)")
    axes[0, 0].plot(t, out.Analysis_Force_lbf, lw=.8, label="Analysis axial force")
    axes[0, 0].set(xlabel="Time (s)", ylabel=force_label, title="Force; signed values retained")
    axes[0, 0].legend(fontsize=8)
    axes[0, 1].plot(t, out.Analysis_Velocity_in_s, lw=.7)
    axes[0, 1].set(xlabel="Time (s)", ylabel="Velocity (in/s), + = extension/rebound",
                   title="Exact pivoting-link velocity; - = compression")
    valid = out.Analysis_Used_FV.to_numpy() == 1
    loop = (out.Analysis_Valid.to_numpy() == 1) & (out.Analysis_In_Window.to_numpy() == 1)
    theta = out.Analysis_Crank_Phase_rad.to_numpy(float)
    angle_ok = loop & np.isfinite(theta)
    ax = axes[0, 2]
    if angle_ok.any():
        ax.scatter(np.mod(np.degrees(theta[angle_ok]), 360), out.Analysis_Force_lbf.to_numpy()[angle_ok],
                   s=2, c=t.to_numpy()[angle_ok], cmap="viridis", alpha=.4)
        model = report.get("analysis_model", {})
        r, h = model.get("crank_radius_in"), model.get("upper_height_in")
        if r and h:
            peak = np.degrees(np.arccos(r/h))
            for x in (peak, 360-peak):
                ax.axvline(x, color="#dc2626", ls="--", lw=.8)
            for x in (0, 180, 360):
                ax.axvline(x, color="0.3", ls=":", lw=.8)
        ax.set_xlim(0, 360)
    else:
        ax.text(.5, .5, "Crank angle unavailable", ha="center", transform=ax.transAxes)
    ax.set(xlabel="Crank angle (deg), 0 = full compression, 180 = full extension", ylabel=force_label,
           title="Force vs crank angle (colour = time); dashed = peak |v|")
    if loop.any() and report.get("fv_half", "both") != "both":
        axes[1, 0].scatter(out.Analysis_Velocity_in_s.to_numpy()[loop], out.Analysis_Force_lbf.to_numpy()[loop],
                           s=2, alpha=.08, color="0.6", label="Full loop (all samples)")
    v, f = out.Analysis_Velocity_in_s.to_numpy()[valid], out.Analysis_Force_lbf.to_numpy()[valid]
    half_name = {"decel": "slowing half", "accel": "speeding-up half"}.get(report.get("fv_half"), "all")
    peaks = report.get("peak_velocity_points") or {}
    for label, m, color in (("Compression", v < 0, "#dc2626"), ("Rebound", v > 0, "#059669")):
        axes[1, 0].scatter(v[m], f[m], s=3, alpha=.15, color=color, label=f"{label} ({half_name})")
        axes[1, 1].scatter(np.abs(v[m]), f[m], s=3, alpha=.04, color=color)
        half = bins[bins.Branch == label]
        if len(half) and not raw_only:
            axes[1, 1].plot(half.Speed_in_s, half.Force_median_lbf, "o-", ms=3, lw=1.5, color=color, label=label+" median")
            axes[1, 1].fill_between(half.Speed_in_s, half.Force_p10_lbf, half.Force_p90_lbf, color=color, alpha=.12)
        point = peaks.get(label)
        if point and not raw_only:
            sign = -1 if label == "Compression" else 1
            err = [[point["force_lbf"]-point["force_p10_lbf"]], [point["force_p90_lbf"]-point["force_lbf"]]]
            axes[1, 0].errorbar(sign*point["peak_speed_in_s"], point["force_lbf"], yerr=err, fmt="s", ms=7,
                                color="k", mfc=color, capsize=3, zorder=5)
            axes[1, 1].errorbar(point["peak_speed_in_s"], point["force_lbf"], yerr=err, fmt="s", ms=7, color="k",
                                mfc=color, capsize=3, zorder=5,
                                label=f"{label} at peak speed: {point['force_lbf']:.1f} lbf ({point['strokes']} strokes)")
        fit = report.get("fv_models", report.get("linear_fits", {})).get(label)
        if fit and not raw_only:
            speed = np.array([fit["speed_min_in_s"], fit["speed_max_in_s"]])
            if fit.get("model") == "two_stage":
                knee = fit["knee_speed_in_s"]
                speed = np.array([speed[0], knee, speed[-1]])
                fit_label = (f"{label}: c low={fit['low_speed_c_lbf_s_per_in']:.2f}, "
                             f"high={fit['high_speed_c_lbf_s_per_in']:.2f} lbf s/in; knee={knee:.2f} in/s")
            else:
                fit_label = f"{label} line: c={fit['c_lbf_s_per_in']:.2f} lbf s/in"
            prediction = fitted_force(fit, speed)
            signed_velocity = -speed if label == "Compression" else speed
            axes[1, 0].plot(signed_velocity, prediction, "--", lw=2, color=color, label=fit_label)
            r2 = fit["r_squared_medians"]
            r2_text = f"{r2:.2f}" if r2 is not None else "undefined"
            axes[1, 1].plot(speed, prediction, "--", lw=2, color=color,
                            label=fit_label+f"\nb={fit['intercept_lbf']:.1f} lbf, R2(medians)={r2_text}")
            if fit.get("model") == "two_stage":
                knee_force = float(fitted_force(fit, knee))
                axes[1, 0].plot(-knee if label == "Compression" else knee, knee_force,
                                "D", ms=5, color=color)
                axes[1, 1].plot(knee, knee_force, "D", ms=5, color=color)
    axes[1, 0].set(xlabel="Velocity (in/s), + = extension/rebound, - = compression", ylabel=force_label,
                   title="F-V: full loop (grey) and characteristic half")
    axes[1, 1].set(xlabel="Shaft speed |v| (in/s)", ylabel=force_label,
                   title=f"Characteristic curve ({half_name}): medians, fits, peak-speed points")
    axes[1, 1].set_xlim(left=0)
    axes[1, 0].legend(fontsize=8)
    if len(bins) and not raw_only:
        axes[1, 1].legend(fontsize=8)
    # Validation summary panel.
    ax = axes[1, 2]
    ax.axis("off")
    lines = []
    for row in report.get("validation", []):
        value = row["value"]
        if isinstance(value, list):
            text = " / ".join(f"{x:.4g}" if isinstance(x, (int, float)) else str(x) for x in value)
        elif isinstance(value, (int, float)):
            text = f"{value:.4g}"
        else:
            text = str(value)
        lines.append(f"[{row['status'].upper():4s}] {row['check']}: {text}  (exp {row['expected']})")
    ax.text(0, 1, "Validation\n" + "\n".join(lines), va="top", ha="left", family="monospace", fontsize=7,
            transform=ax.transAxes, wrap=True)
    average_c = report.get("average_c_lbf_s_per_in")
    if average_c is not None and not raw_only:
        if "average_low_speed_c_lbf_s_per_in" in report:
            summary = (f"Mean branch c: low={report['average_low_speed_c_lbf_s_per_in']:.2f}, "
                       f"high={report['average_high_speed_c_lbf_s_per_in']:.2f} lbf s/in; "
                       "branch knees differ; free intercept; effective load-path slopes")
        else:
            summary = (f"Mean whole-range linear c = {average_c:.2f} lbf s/in; "
                       "free intercept; stage c values shown separately when supported")
        fig.supxlabel(summary + f"\nForce convention: {convention}", fontsize=9)
    if not len(v):
        for ax in axes[1, :2]:
            ax.text(.5, .5, "F-V unavailable\nCalibrate motion / check analysis window", ha="center", transform=ax.transAxes)
    for ax in list(axes[0]) + list(axes[1, :2]):
        ax.grid(alpha=.25)
        ax.axhline(0, color="0.4", lw=.5)
    note = report.get("plot_note", "")
    fig.suptitle(f"{Path(filepath).stem} | Axial shock force vs shaft velocity\n"
                 f"{report['valid_fv_samples']} F-V samples | {note}", fontsize=11)
    fig.savefig(filepath, dpi=150)
    if show:
        plt.show()
    plt.close(fig)


def add_analysis_arguments(parser):
    parser.add_argument("--raw", action="store_true", help="All valid samples without window trimming or filtering")
    parser.add_argument("--show", action="store_true", help="Show interactive plot window")
    parser.add_argument("--output-dir", type=Path)
    parser.add_argument("--crank-radius", type=float, default=RIG_CRANK_RADIUS_IN,
                        help="Crank pin to disk centre, in (default %(default)s)")
    parser.add_argument("--upper-height", "--top-distance", dest="upper_height", type=float,
                        default=RIG_UPPER_HEIGHT_IN,
                        help="Crank centre to the shock TOP EYE, in (default %(default)s). "
                             "Re-measure whenever the upper mount moves.")
    parser.add_argument("--upper-offset", type=float, default=RIG_UPPER_OFFSET_IN,
                        help="Horizontal offset of the top eye, in (default %(default)s)")
    parser.add_argument("--gear-ratio", type=float, default=RIG_GEAR_RATIO,
                        help="Motor revs per crank rev (default %(default)s, measured from logs; nameplate 20)")
    parser.add_argument("--encoder-cpr", type=int, default=RIG_ENCODER_CPR)
    parser.add_argument("--encoder-direction", type=int, choices=(-1, 1), default=None,
                        help="Default: from the firmware columns (modern) or +1 (legacy)")
    parser.add_argument("--phase-offset-deg", type=float,
                        help="Crank angle at Enc_Raw=0 (0 = full compression). Required for legacy CSVs; "
                             "modern CSVs use the firmware zero")
    parser.add_argument("--estimate-phase", action="store_true",
                        help="Captures with no recorded crank zero (legacy/unzeroed): estimate it from the "
                             "force pattern instead of skipping F-V")
    parser.add_argument("--phase-correction-deg", type=float, default=0.0,
                        help="Explicit correction added to the crank angle (see validation lag check)")
    parser.add_argument("--cell-capacity-lbf", type=float, default=CELL_CAPACITY_LBF,
                        help="Load cell capacity in lbf (default %(default).1f = Omega LCM103B-1K, 1000 kgf)")
    parser.add_argument("--cell-sensitivity-mv-v", type=float, default=CELL_SENSITIVITY_MV_V,
                        help="Rated output in mV/V; use the calibration certificate value (default %(default)s)")
    parser.add_argument("--lever-ratio", type=float, default=1.0,
                        help="Floating-brace lever ratio, applied as F_axial = lever*F_cell/cos(beta)")
    parser.add_argument("--cell-axis", choices=CELL_AXES, default="vertical",
                        help="vertical: fixed S-cell reads F*cos(beta) (as built); inline: cell tilts with the shock")
    parser.add_argument("--motion", choices=("auto", "firmware", "recompute"), default="auto",
                        help="auto (default): recompute from encoder counts when the firmware model differs")
    parser.add_argument("--recompute-motion", dest="motion", action="store_const", const="recompute",
                        help="Same as --motion recompute")
    parser.add_argument("--allow-model-mismatch", action="store_true",
                        help="Proceed when the firmware-declared geometry differs from these settings")
    parser.add_argument("--force-sign", type=int, choices=(-1, 1), default=1)
    parser.add_argument("--force-zero-lbf", type=float, default=0.0)
    parser.add_argument("--gas-offset", choices=GAS_OFFSET_MODES, default="gas",
                        help="gas (default): subtract the fitted gas-spring stiffness and the static gas "
                             "force so curves start near zero, like a commercial dyno. none: raw load-path "
                             "force. reversal: subtract mean force at full compression and full extension "
                             "(always reported). Never the cycle mean. stiffness: subtract the fitted "
                             "position stiffness k*(extension - r) so F-V shows damping without the "
                             "gas-spring force.")
    parser.add_argument("--fv-half", choices=FV_HALVES, default="decel",
                        help="Stroke half used for the F-V curve and fits. decel (default): |v| falling "
                             "toward each reversal, repeatable. accel: after each reversal, includes free-play/"
                             "cavitation dead zones. both: whole loop.")
    parser.add_argument("--force-delay-ms", type=float, default=0.0,
                        help=f"ADC filter delay to remove, ms (default 0; about {ADC_GROUP_DELAY_MS_ESTIMATE} "
                             "for ADS1220 at 330 SPS, measure with --delay-scan)")
    parser.add_argument("--force-cutoff", type=float, default=0.0,
                        help="Optional zero-phase lowpass Hz; keep >= 10x crank frequency")
    parser.add_argument("--vel-cutoff", type=float, default=0.0,
                        help="Optional velocity lowpass Hz; normally 0 (velocity is analytic)")
    parser.add_argument("--skip-s", type=float, default=3.0)
    parser.add_argument("--trim-s", type=float, default=1.0)
    parser.add_argument("--fit-mode", choices=("auto", "linear"), default="auto",
                        help="auto (default): use continuous low/high-speed lines only with supported knee; linear: always one line per branch")


def settings_from_args(args):
    s = Settings(**{name: getattr(args, name) for name in Settings.__dataclass_fields__ if hasattr(args, name)})
    if getattr(args, "raw", False):
        s.skip_s = s.trim_s = s.force_cutoff = s.vel_cutoff = 0.0
    return s


def process_file(filepath, args):
    s = settings_from_args(args)
    out, bins, report = analyze(load_data(filepath), s, load_sidecar(filepath))
    target = args.output_dir or Path(filepath).parent / "analysis"
    target.mkdir(parents=True, exist_ok=True)
    stem = Path(filepath).stem
    out.to_csv(target / f"{stem}_analysis.csv", index=False)
    bins.to_csv(target / f"{stem}_fv_curve.csv", index=False)
    fit_rows = [{"Branch": branch, **{k: v for k, v in fit.items() if k != "selection"},
                 **fit["selection"]} for branch, fit in report["fv_models"].items()]
    pd.DataFrame(fit_rows, columns=["Branch", "model", "c_lbf_s_per_in", "slope_force_vs_speed_lbf_s_per_in",
                                  "low_speed_c_lbf_s_per_in", "high_speed_c_lbf_s_per_in", "knee_speed_in_s",
                                  "low_speed_slope_force_vs_speed_lbf_s_per_in", "high_speed_slope_force_vs_speed_lbf_s_per_in",
                                  "intercept_lbf", "r_squared_medians", "median_rmse_lbf",
                                  "speed_min_in_s", "speed_max_in_s", "speed_bins", "method", "selected_reason",
                                  "residual_reduction_fraction", "bic_improvement", "held_out_error_reduction_fraction",
                                  "held_out_knee_spread_fraction", "held_out_folds"]
                 ).to_csv(target / f"{stem}_fv_fit.csv", index=False)
    # Retain the previous whole-range summary separately for comparison.
    pd.DataFrame([{"Branch": branch, **fit} for branch, fit in report["linear_fits"].items()]
                 ).to_csv(target / f"{stem}_fv_linear_fit.csv", index=False)
    (target / f"{stem}_quality.json").write_text(json.dumps(report, indent=2, allow_nan=False), encoding="utf-8")
    plot_analysis(out, bins, report, target / f"{stem}_fv.png", args.show, args.raw)
    print(f"Saved analysis to {target.resolve()} ({report['valid_fv_samples']} valid F-V samples)")
    print(f"Motion: {report['motion_source']}")
    for branch, fit in report["fv_models"].items():
        if fit["model"] == "two_stage":
            print(f"{branch}: low-speed c={fit['low_speed_c_lbf_s_per_in']:.3f}, "
                  f"high-speed c={fit['high_speed_c_lbf_s_per_in']:.3f} lbf s/in, "
                  f"knee={fit['knee_speed_in_s']:.3f} in/s, intercept={fit['intercept_lbf']:.3f} lbf")
        else:
            print(f"{branch}: c={fit['c_lbf_s_per_in']:.3f} lbf s/in, intercept={fit['intercept_lbf']:.3f} lbf; "
                  f"{fit['selection']['selected_reason']}")
    if "average_low_speed_c_lbf_s_per_in" in report:
        print(f"Mean branch c: low={report['average_low_speed_c_lbf_s_per_in']:.3f}, "
              f"high={report['average_high_speed_c_lbf_s_per_in']:.3f} lbf s/in (independent branch knees)")
    if report["average_c_lbf_s_per_in"] is not None:
        print(f"Mean whole-range linear c: {report['average_c_lbf_s_per_in']:.3f} lbf s/in (global summary; stage slopes are separate)")
    offset = report["reversal_offset"] or {}
    if "offset_lbf" in offset:
        print(f"Reversal offset: {offset['offset_lbf']:.3f} lbf (full compression {offset['full_compression_lbf']:.3f}, "
              f"full extension {offset['full_extension_lbf']:.3f}); "
              + ("subtracted" if args.gas_offset in ("reversal", "gas") else "not subtracted"))
    for branch, point in (report.get("peak_velocity_points") or {}).items():
        print(f"{branch} at peak speed {point['peak_speed_in_s']:.2f} in/s: {point['force_lbf']:.1f} lbf "
              f"(10-90%: {point['force_p10_lbf']:.1f} to {point['force_p90_lbf']:.1f}; {point['strokes']} strokes; "
              f"first {point['first_stroke_force_lbf']:.1f}, last {point['last_stroke_force_lbf']:.1f})")
    for row in report["validation"]:
        if row["status"] == "warn":
            print(f"CHECK WARN: {row['check']} = {row['value']} (expected {row['expected']}). {row['note']}")
    for message in report["warnings"]:
        print(f"WARNING: {message}")
    return report
