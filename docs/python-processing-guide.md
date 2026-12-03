# Shock Dyno: Firmware-to-Python Processing Guide

**Date:** 2026-10-24
**For:** whoever maintains `dyno_analysis.py`, `dynologger.py` and `test_dyno_analysis.py` in the `senior design python` workspace.
**Source firmware:** Teensy 4.1 project `SBM-Shock-Dyno` (files `include/Config.hpp`, `include/DynoModel.hpp`, `source/Sensors.cpp`, `source/ShockDyno.cpp`).
**Inputs used to verify it:** `shock_dyno_video_analysis.md` and `shock_dyno_video_tracking.csv` (frame-by-frame tracking of video `20260513_134915_1.mp4`), and the MEC441 Group 1 Fourth Progress Report (Sec. 6.1.5 upper mount, Sec. 8.2.3 whiffle-tree load cell).

This file says what the firmware now computes, what changed on 2026-10-24, the exact sign and angle conventions in the CSV, and what the Python side has to do so the force-velocity (F-V) curves are correct.

---

## 1. Summary of what changed in the firmware (2026-10-24)

| # | Setting | Old | New | Why | Effect on data |
|---|---|---|---|---|---|
| 0 | `ENC_COUNTS_PER_CRANK_REV` | 163840 (8192 x 20) | **159744 (8192 x 19.5)** | Measured from log periodicity (added after Python review, 2026-10-24) | Crank phase no longer drifts ~9 deg/rev; velocity no longer 2.5% low. `[MODEL]` line now prints `19.5000:1` and the counts per rev. |
| 1 | `UPPER_PIVOT_HEIGHT_IN` (h) | 28.0 in (estimate) | **19.5 in** | The shock swings about its **own top eye** in the floating-brace tabs. The video measures d/r = 9.78 (range 9.7 to 9.8) from that eye. With r = 2.0 in, h = 19.5 in. 28 in gives d/r = 14, which matches neither the video nor the mount. | Velocity shape changes by up to **1.7% of peak**. Extension changes by up to 0.031 in. Peak \|v\| = r·omega is unchanged. |
| 2 | `LOAD_CELL_AXIS` | `ShockAligned` | **`FixedAxis`, 0 deg (vertical)** | Report Sec. 8.2.3: the S-type cell stands **vertically** between the fixed top brace and the floating lower brace. It does not tilt with the shock, so it reads F_axial·cos(beta). | `Force_Corrected_lbf` = `Force_lbf`·lever / cos(beta). Max difference **0.53%**, at peak velocity. |
| 3 | `LOAD_CELL_LEVER_RATIO` (new) | n/a | **1.0** (placeholder) | The floating brace is pinned at one end. If the cell and the shock tabs are at different distances from that pin, the cell reads a scaled force. | No change until someone measures it. It is applied inside `Force_Corrected_lbf` only. `Force_lbf` stays the raw cell reading. |
| 4 | HMI force display | Showed "Axial N/A" until the crank was zeroed | Shows lever·`Force_lbf` until zeroed, then the corrected value | FixedAxis needs crank phase. | Display only. CSV unchanged. |
| 5 | Zero procedure text | "pin vertically above shaft" | "full compression, found as minimum exposed shaft" | Same theta = 0 point, but found mechanically rather than by eye. | None, if the zero was set accurately. |

No CSV columns were added, removed or renamed. The column order is unchanged (21 columns).

### Things verified as already correct (no change needed)

- The firmware motion model in `DynoModel.hpp` is the **exact pivoting-link model**. It is not a sinusoid and not a slider-crank formula. I re-derived it, and it is algebraically identical to Eq. 1 and Eq. 2 of the video analysis after the angle shift in Section 3.
- Velocity is computed **analytically** from crank angle and encoder omega. It is not a numerical derivative of position.
- **Corrected after the guide was first written:** the 20:1 gearbox ratio is wrong. The Python log analysis found the force pattern repeats every ~159,745 counts in all 36 logs (six longest runs: 19.501 +/- 0.002), and a separate check of two October logs agreed (19.496 and 19.506). The effective ratio is **19.5:1 = 159,744 counts/crank rev**. The 8192 CPR is right: logged motor speed is 29.7 rpm per VFD Hz, just under the 30 rpm/Hz synchronous limit. The video agrees: 15.23 crank rpm is faster than any 20:1 box can give at 10 Hz (15.0 max). The firmware now uses 159,744. Files logged before this fix have crank phase drifting ~9 deg/rev and velocity 2.5% low, so motion must be recomputed from counts with ratio 19.5.
- CSV header and printf columns match (21 and 21). Integer wrap handling, ADC rail rejection and the sequence check are fine.
- Every number in the video analysis was reproduced from its CSV: r = 36.30 px, circle rms 0.65 px, d = 355.2 px, **d/r = 9.784**, eye offset 0.83 deg, stroke 72.97 px vs 2r 72.61 px, omega 1.595 rad/s (15.23 rpm), exact model rms 0.46 px, sinusoid 1.09 px, slider-crank 2.16 px, peak velocity at cos(theta) = -r/d (95.9 deg), max sinusoid velocity error 5.32% at 137.7 deg.

---

## 2. Rig facts the Python code must assume

| Item | Value / behavior | Source |
|---|---|---|
| Mechanism | Pivoting link (inverted slider-crank). The shock **is** the link: top eye pinned, bottom eye on the crank pin. No slider or guide. | Video |
| Crank radius r | 2.0 in (stroke 4.0 in) | User-confirmed; report spec "stroke up to 4 in" |
| h = crank center to shock top eye | **19.5 in** (video ratio 9.7 to 9.8 times r = 19.4 to 19.6 in). **Must be re-measured each time the upper mount is moved.** Rail holes are 2 in apart, so a moved mount changes h by multiples of 2 in. | Video + report 6.1.5 |
| Horizontal offset a | 0 by construction when theta = 0 is set at true full compression | Firmware convention |
| Drive | 1750 rpm motor, VFD, gearbox sold as 20:1 but **measured 19.5:1** (159,744 counts/crank rev); encoder on the **motor** | Report 4.2.7, log analysis |
| Forward rotation | **Counterclockwise viewed from the front** (camera side) | Video |
| Spring | **None installed** in the video. Force = damping + gas force + seal friction (+ tiny inertia). | Video |
| Load cell | S-type, vertical, between the top brace (fixed) and the lower floating brace (pinned at one end). Heim joints top and bottom. | Report 8.2.3 |
| Shock tilt | +/-asin(r/h) = **+/-5.89 deg**. Max tilt happens at peak velocity. | Video, model |
| ADC | ADS1220, 330 SPS continuous, PGA 128 | Firmware |
| LOAD_SCALE | 0.0004657 lbf/count. This is the **datasheet** value for a 1000 lbf, 2.000 mV/V cell read ratiometrically: 1000·2 / (0.002·128·2^24). It is not an in-situ calibration. | Derived |

---

## 3. Angle and sign conventions (most important section)

The firmware and the video analysis use **different** conventions. Do not mix them.

### Firmware CSV convention

- `Crank_Phase_rad` = theta_fw, 0 to 2pi. **theta_fw = 0 at FULL COMPRESSION** (crank pin at the top, shortest shock). Positive is "clockwise" in a frame with x to the right and y up.
- Pin position: P = (r sin theta_fw, r cos theta_fw), with the upper eye at U = (a, h).
- `Eye_Distance_in` = D = |U - P| = sqrt((a - r sin theta)^2 + (h - r cos theta)^2)
- `Extension_From_Zero_in` = D - sqrt(a^2 + (h - r)^2) = **extension measured from full compression**, range 0 to 2r = 0 to 4 in.
- `Axial_Velocity_in_s` = v_fw = r·omega·(h sin theta - a cos theta) / D. **Positive = extension (rebound). Negative = compression.**
- omega = crank rad/s = (`RPM` / 19.5)·2pi/60. `RPM` is **motor** RPM, signed by `ENCODER_DIRECTION`.
- `Shock_Angle_deg` = atan2(a - r sin theta, h - r cos theta). It is positive when the top eye is to the right of the pin, i.e. the shock **bottom leans left** in the firmware frame. Its sign also depends on whether the firmware's "clockwise" matches the front view (see below).
- `Projection_Cosine` = (h - r cos theta)/D = cos(shock angle) for the vertical cell.

### Video analysis convention

- theta_v = 0 at **full extension** (BDC), increasing with rotation.
- x_v = compression from full extension (positive into the body).
- v_v = compression velocity, positive in compression.
- Tilt positive = shock bottom to the right in the front view.

### Conversion (for a = 0)

```
theta_v       = (theta_fw - pi) mod 2pi        (if firmware "clockwise" = rotation direction)
x_v           = 2r - Extension_From_Zero_in
v_v           = -Axial_Velocity_in_s
d (video)     = h (firmware), d/r = h/r
```

The firmware model is exactly the video's Eq. 1 and Eq. 2 under this substitution:
L = sqrt(h^2 + r^2 - 2hr cos theta_fw) = sqrt(d^2 + r^2 + 2dr cos theta_v), and
v_fw = r·omega·h sin(theta_fw)/L = -(d r omega sin theta_v)/L = -v_v.

### Direction caveat

The video shows a forward run turns the crank CCW from the front. The firmware calls positive "clockwise". Whether `Crank_Phase_rad` increases or decreases in a forward run depends on `ENCODER_DIRECTION` and the encoder wiring. **With a = 0 this does not affect velocity, extension or corrected force**, because both sin(theta) and omega flip together and cos(beta) is even. It only flips the sign of `Shock_Angle_deg` and swaps which physical side "theta = 90 deg" means. Python should not rely on the sign of `Shock_Angle_deg` for anything except diagnostics.

### Force sign

The firmware does not define whether compression load is positive. From the mechanics (Section 6.4 of the video doc): during the compression stroke the shock pushes up on the brace, and during rebound it pulls down. Python's `force_sign` must be set so the convention is documented and consistent. Check on a real run:

- Remove the gas offset (Section 5.3).
- Force should peak in one sign where v_fw is most negative (compression, theta_fw about 276 deg) and in the other sign where v_fw is most positive (rebound, theta_fw about 84 deg).
- Choose `force_sign` so the plot convention matches the team's choice (e.g. compression force positive with compression velocity positive, or the common dyno-sheet convention of rebound positive). State it on every plot.

---

## 4. CSV column reference (firmware `CSV DATA START` block)

| # | Column | Units | Meaning / caveats |
|---|---|---|---|
| 1 | `Time_ms` | ms | Teensy millis() latched at ADC data-ready |
| 2 | `Elapsed_ms` | ms | Since test start |
| 3 | `Enc_Raw` | motor counts | **Not raw**: counts relative to the last zero (encOffset). **Not** direction-corrected. |
| 4 | `Enc_Deg` | motor deg | Cumulative **motor** degrees (= Enc_Raw·360/8192). Not crank. Not direction-corrected. |
| 5 | `Enc_Rad` | motor rad | Same, in radians |
| 6 | `Revolutions` | motor rev | Enc_Raw/8192. Divide by 19.5 for crank revolutions. |
| 7 | `RPM` | motor rpm | Signed by `ENCODER_DIRECTION`. Count difference over a window of at least 5 ms (in practice about 6 ms, two ADC samples). Crank rpm = RPM/19.5. |
| 8 | `ADC_Raw` | counts | Signed 24-bit. Rails (-8388608, 8388607) mean clipped and invalid. |
| 9 | `Force_lbf` | lbf | (ADC_Raw - tare)·LOAD_SCALE. **Raw vertical cell reading**, no lever, no cosine. |
| 10 | `Force_Corrected_lbf` | lbf | **Axial shock force** = Force_lbf·LOAD_CELL_LEVER_RATIO / Projection_Cosine. NaN if the crank is not zeroed (FixedAxis needs phase). |
| 11 | `VFD_Freq_Setting` | 0.1 Hz | Commanded frequency x 10 |
| 12 | `Crank_Phase_rad` | rad | theta_fw (Section 3), already shifted by omega·FORCE_SAMPLE_DELAY_US (currently 0) |
| 13 | `Shock_Angle_deg` | deg | beta, see Section 3 sign note |
| 14 | `Eye_Distance_in` | in | Top eye to crank pin |
| 15 | `Extension_From_Zero_in` | in | 0 at full compression, 4.0 at full extension |
| 16 | `Axial_Velocity_in_s` | in/s | + extension (rebound), - compression |
| 17 | `Projection_Cosine` | - | cos(beta), 0.99473 to 1 |
| 18 | `Motion_Valid` | 0/1 | 1 when geometry is valid and the crank is zeroed |
| 19 | `Axial_Force_Valid` | 0/1 | 1 when `Force_Corrected_lbf` is valid |
| 20 | `Sample_Time_us` | us | micros() at data-ready (wraps at 2^32) |
| 21 | `ADC_Sequence` | - | Conversion counter. Gaps = skipped conversions. Repeats = duplicate rows. |

**Header lines printed before the CSV block** (since 2026-10-24) record the geometry used for that file:

```
[MODEL] r=2.000 in, h=19.500 in (d/r=9.75), offset=0.000 in, lever=1.0000.
[MODEL] Vertical cell: Force_Corrected_lbf = lever*Force_lbf/cos(shock angle).
[MODEL] theta=0 at full compression; velocity + = extension (rebound).
```

`dynologger.py` should save these lines next to each CSV (or in a sidecar `.json`) so every file records the geometry it was computed with.

### Legacy files (only the first 11 columns, e.g. `dyno_test_20260512_*.csv`)

- `Force_Corrected_lbf` in those files comes from an old, wrong formula. Ignore it. `dyno_analysis.py` already does this.
- `Force_lbf` is the **vertical** cell reading, not axial. To get axial force, divide by cos(beta) computed from the recomputed theta (max 0.53%) and multiply by the lever ratio. The current comment in `analyze()` ("Documented inline heim cell already measures axial force") is **out of date**.
- Motion must be recomputed: `--upper-height 19.5 --upper-offset 0 --gear-ratio 19.5`, plus a measured `--phase-offset-deg`. Without a known zero for those runs, phase cannot be certified.
- The first rows of those files show `RPM = -48079` because of an initialization glitch in the old firmware. `skip_s` drops them. They must never enter the F-V fit.

---

## 5. Required Python processing

### 5.1 Use the firmware velocity, never a sinusoid

Use `Axial_Velocity_in_s` (modern files) or `pin_geometry()` (legacy files). **Never** use v = r·omega·sin(theta) or a slider-crank formula.

| Approximation at d/r = 9.75 | Max displacement error | Max velocity error | Notes |
|---|---|---|---|
| Pure sinusoid | 0.051 r = 0.103 in (2.6% of stroke) | 5.3% of peak at 137.7/222.3 deg (video theta) | Opens a **fake F-V loop**: the same true velocity gets two values on the accelerating and decelerating halves |
| Slider-crank | 0.102 r (5.1% of stroke) | about 2x worse | Correction term has the **wrong sign** for this mechanism |
| Exact (firmware) | 0 | 0 | Use this |

`pin_geometry()` in `dyno_analysis.py` already has the exact formula. Only its inputs need updating.

### 5.2 Update default geometry

- `crank_radius = 2.0`, `upper_height = 19.5`, `upper_offset = 0.0`, `gear_ratio = 19.5`, `encoder_cpr = 8192`.
- The 28.0 in value must not appear anywhere as a default.
- Recommended: parse the `[MODEL]` header lines (or the sidecar) and **refuse** to recompute motion if the CLI geometry disagrees with the file's geometry, unless the user forces it.

### 5.3 Offset (gas force) removal

There is no spring, so the static force is the gas force (charge pressure x rod area) plus tare error. The firmware tares at boot, which subtracts the gas force at whatever position the shock was in.

- **Do not subtract the per-cycle mean.** That biases asymmetric dampers: with stronger rebound valving, the cycle-mean damping force is nonzero, so subtracting it moves real damping into the offset and makes the curve look falsely symmetric. (The current code correctly does not do this. Keep it that way.)
- **Recommended estimator** (add as an option and always report it, do not apply it silently): for each full cycle, find the two zero-velocity instants (theta_fw = 0, full compression; theta_fw = pi, full extension). Take the force at each, interpolated across the reversal over a short window (e.g. +/-2 deg of crank angle) because friction steps there. Offset = mean of the two. At those instants damping force is zero, and averaging both ends cancels most of the seal-friction step (friction flips sign at each reversal). Report the TDC and BDC values separately too. Their difference shows gas-force change with rod insertion plus friction.
- Alternative: a static reading at mid-stroke with the motor stopped, just before each run (`force_zero_lbf`).

### 5.4 ADC timing delay (`force_delay_ms`)

The DRDY timestamp is when the ADS1220 finishes a conversion, not the midpoint of the signal it averaged. For a sinc3 filter at 330 SPS the group delay is about **1.5 output periods = 4.5 ms**, plus any delay from the load-cell amplifier's filter. Firmware compensation (`FORCE_SAMPLE_DELAY_US`) is deliberately **0**, so Python is the only place to apply it. Do not apply it in both.

| VFD Hz | Crank omega (rad/s) | Phase error from 4.5 ms | Velocity error near reversals |
|---|---|---|---|
| 10 | 1.60 | 0.41 deg | about 0.7% of peak |
| 20 | 3.19 | 0.82 deg | about 1.4% of peak |
| 30 | 4.79 | 1.23 deg | about 2.2% of peak |

- Treat 4.5 ms as a **starting estimate only**. It still needs to be measured.
- Diagnostic (report it, do not auto-apply): run the same shock at two or three speeds and plot loop width at low |v| against candidate delay. Delay-induced loop width grows with omega, while friction and compliance hysteresis does not scale that way. The delay that makes low-speed loop width independent of test speed is the measured delay.
- The current `force_delay_ms` implementation (`np.interp(t + delay, t, force)`) has the correct sign: a value logged at t + delay is assigned to time t.

### 5.5 Filtering

- The fundamental is the crank frequency f_c = RPM/19.5/60 (0.25 Hz at 10 Hz VFD, 0.76 Hz at 30 Hz).
- The exact velocity has a real 2nd harmonic of about r/(2h) = 5.1% of the fundamental (v/(r omega) = sin theta - (r/2h) sin 2theta + ...; the earlier 10% figure was wrong). Do not filter it away.
- If force is low-passed, use a zero-phase filter (current `sosfiltfilt`, which is fine) with **cutoff of at least 10 x f_c**. Scale it with test speed instead of fixing it. For sweep tests, use 10x the highest f_c in the window.
- The firmware velocity is analytic and needs no filtering. If velocity is filtered, use the **same** cutoff as force so the two stay matched.
- Never compute velocity by differentiating filtered extension.

### 5.6 Omega

- Use the logged `RPM` sample by sample (the firmware already does in `Axial_Velocity_in_s`). The video shows the drive holds constant speed within about 5%, at the noise floor. If the logs show a strong once-per-rev ripple, that is encoder or drive behavior. **Do not** replace it with a constant-omega assumption.
- Sanity check: crank rpm (RPM/19.5) should be about 1.52 x (`VFD_Freq_Setting`/10) (logs: 29.7 motor rpm/Hz), at most 1.538 x (synchronous, 30/19.5). Flag files outside 1.45 to 1.54. Above 1.538 means the CPR or ratio is wrong.

### 5.7 Force projection and lever

- Modern files: use `Force_Corrected_lbf`. It already includes the lever ratio and 1/cos(beta).
- If you ever rebuild force from `Force_lbf`: F_axial = Force_lbf x lever / `Projection_Cosine`.
- A second-order effect that firmware does not model: if the shock tab sits a vertical distance e below the brace's pivot-pin height, the lateral component F·sin(beta) (up to 10.3% of F) makes a moment F·sin(beta)·e about the pin. That adds about F·sin(beta)·e/x_cell to the cell reading. Because beta and F both change sign between strokes, this error has the **same sign in both strokes**. If the team measures e and x_cell, it can be removed as F_axial = F_cell / (cos(beta) + sin(beta)·e/x_cell) for lever ratio 1. Leave it out until measured.

### 5.8 Inertia

Moving mass (shaft, eye, ring, bolt) x r·omega^2: at 30 Hz VFD, r·omega^2 = 2·4.79^2 = 46 in/s^2 (about 1.2 m/s^2). For about 1 kg of moving mass that is 0.26 lbf. **Negligible** below 30 Hz. Do not correct for it, but note it if speeds ever go much higher (it grows with omega^2).

---

## 6. Validation checks Python should run on every file

Report each as pass/warn in the analysis output.

| Check | Expected | If it fails |
|---|---|---|
| `Motion_Valid` and `Axial_Force_Valid` mostly 1 | Over 99% after skip_s | Crank not zeroed or ADC clipping |
| max - min `Extension_From_Zero_in` per cycle | 2r = 4.000 in exactly | Wrong r, or rows from an unzeroed state mixed in |
| Peak \|`Axial_Velocity_in_s`\| per stroke / (r·\|omega\|) | 1.000 (+/- RPM noise, about 1 to 2%) | Formula or unit error |
| theta_fw at peak rebound velocity | arccos(r/h) = **84.1 deg** | Wrong h (at h = 28 it would be 85.9 deg) |
| theta_fw at peak compression velocity | 360 - 84.1 = **275.9 deg** | Same |
| `Projection_Cosine` min | sqrt(1 - (r/h)^2) = **0.99473** | Wrong h or wrong axis mode |
| \|`Shock_Angle_deg`\| max | asin(r/h) = **5.89 deg** | Same |
| Crank rpm vs VFD | 1.45 to 1.54 x Hz | Gear ratio, CPR or encoder counting fault |
| `ADC_Sequence` gaps | Report count and % | USB/UI/Modbus stalls. Do not interpolate across gaps (current code does not). |
| Offset estimate TDC vs BDC | Close. The difference is gas-force change + friction. | Large difference: check the force sign and the zero |
| Force extrema phase | Max \|F\| near the velocity peaks (84/276 deg), not near reversals (0/180 deg) | Zero error, wrong force sign, or a spring was installed |
| F-V loop at v = 0 | Compression and rebound branches cross v = 0 near the same force | Zero error or delay. 1 deg of zero error is about 1.7% of peak velocity near reversals. |

### Expected peak shaft speed by VFD setting (r = 2.0 in, 19.5:1, measured 29.7 motor rpm per Hz)

| VFD Hz | Crank rpm | Peak shaft speed r·omega |
|---|---|---|
| 2 (jog) | 3.0 | 0.64 in/s |
| 10 (LOW preset) | 15.2 | 3.19 in/s |
| 15 | 22.8 | 4.79 in/s |
| 20 | 30.5 | 6.38 in/s |
| 30 (HIGH preset / slider max) | 45.7 | 9.57 in/s |

These use the logged slip. Always use measured RPM. The video run at 15.23 crank rpm matches the 10 Hz row. The design spec of 30 in/s would need about 94 Hz at r = 2 in, which is beyond this motor's rated speed.

---

## 7. Specific changes to make in the Python workspace

1. **Defaults:** `Settings.upper_height` default stays `None` (explicit is good), but the docs, CLI help and any scripts or notebooks that pass 28 should pass **19.5**. Add a comment that h is crank center to the **shock top eye**, not to the top heim or top brace.
2. **Legacy force path:** replace the comment "Documented inline heim cell already measures axial force". For legacy files: force = `Force_lbf` x lever / cos(beta(theta)) once theta is recomputed. Add `--lever-ratio` (default 1.0).
3. **Header capture:** `dynologger.py` should save the `[MODEL]`, `[VFD]` and `[TEST]` lines that precede `CSV DATA START` into a sidecar file. `dyno_analysis.py` should read r, h, offset and lever from it and cross-check them against the CLI.
4. **Offset estimator:** add the zero-velocity-point estimator (5.3) as an option. Always print the TDC and BDC values. Never subtract the cycle mean.
5. **Delay diagnostic:** add the multi-speed loop-width vs delay report (5.4). Keep `force_delay_ms` user-set.
6. **Cutoff rule:** if `force_cutoff` > 0, warn when it is below 10 x the crank frequency of the file. Warn when `force_cutoff != vel_cutoff` and velocity filtering is on.
7. **Validation table:** implement the checks in Section 6 and print them in the report JSON.
8. **Plots:** label the axes with the sign convention (e.g. "Velocity (in/s), + = rebound/extension"). If converting to compression-positive for display, do it once, explicitly, as v_display = -`Axial_Velocity_in_s`.
9. **Tests (`test_dyno_analysis.py`):** add synthetic-data tests:
   - Generate theta at constant omega with r = 2, h = 19.5. Compute v with the exact formula and F = c·v plus a gas offset G. Confirm the pipeline recovers c and G with **no loop** (hysteresis area about 0).
   - Same data but velocity replaced by r·omega·sin(theta): confirm the loop appears. This guards against regressions to the sinusoid.
   - An asymmetric damper (c_reb = 2·c_comp): confirm the zero-velocity offset estimator recovers G, while the cycle-mean estimator would be biased by the expected amount.
   - Peak-velocity phase: theta at max v = arccos(r/h) within 0.1 deg.
   - Force delay: shift F by 4.5 ms and confirm `force_delay_ms = 4.5` removes the loop.

---

## 8. Open items that need a measurement on the rig

| Item | How to measure | Why it matters |
|---|---|---|
| h (crank center to shock top eye) at the current mount hole | Tape or height gauge from the gearbox output shaft center to the top eye bolt center | Velocity shape (about 1.7% for 28 vs 19.5) |
| Crank radius r | Pin center to disk center (video: r = 0.345 x disk diameter) | Scales all motion |
| Encoder zero | Jog to minimum exposed shaft length (calipers/dial indicator on the shaft), then `z` | 1 deg is about 1.7% velocity error near reversals |
| Encoder direction | Forward jog: note whether `Crank_Phase_rad` rises or falls | Only matters for `Shock_Angle_deg` sign |
| Load cell sensitivity | Cell calibration certificate (mV/V). LOAD_SCALE assumes 2.000 mV/V, 1000 lbf. A 3 mV/V cell would make every force 1.5x too high. | Force scale |
| Lever ratio x_cell/x_shock | Distances from the brace pivot pin to the cell's lower heim and to the shock tabs; or hang a known weight from the shock clevis and compare | Force scale |
| ADC + amplifier delay | Multi-speed loop test (5.4) | Loop shape at higher speed |
| Force sign | Push up on the shock clevis by hand and watch `Force_lbf` | Plot convention |
| Tab offset e | Vertical distance from the brace pivot pin to the shock eye | Second-order force bias (5.7) |
