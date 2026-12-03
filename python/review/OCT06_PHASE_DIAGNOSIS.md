# October 6 offline F-V diagnosis

The pronounced cycle-by-cycle fan and jagged rebound medians are strongly
associated with a mismatch between repeating force cycles and the configured
encoder-to-crank count scale. This is a data-based inference, not a physical
encoder calibration. Both the original and candidate exports preserve every
original column, and both use identical recorded force samples.

The firmware source still specifies 2048 PPR, 8192 quadrature counts/motor
revolution, and 20 motor turns/crank turn: 163840 counts/crank revolution.
The latest CSV's logged crank phase agrees with this formula to within
0.000046 degrees. Thus the CSV consistently implements the configured formula;
its assumed mechanical count scale is what requires verification.

For each capture, locate rising force crossings at 30%, 50% and 70% of the
trimmed 5th-95th percentile force span. Smooth only the event locator with a
51-sample Savitzky-Golay window; the F-V plots use unsmoothed, unchanged force.
Interpolate crossing times/counts, exclude the first 3 seconds and final second,
then measure encoder counts between repeated events. Assuming one force cycle
per crank turn and the confirmed 20:1 gearbox, divide by 20 for an indirect
motor-count estimate. The following results use the central threshold:

| Capture time | Median counts/force cycle | Implied motor counts/rev | Phase drift with 8192 | Phase drift with 8000 | Repeated intervals |
| --- | --- | --- | --- | --- | --- |
| 12:49:14 | 159562.7 | 7978.1 | 61.08 degrees | 10.71 degrees | 6 |
| 12:51:50 | 159764.7 | 7988.2 | 161.04 degrees | 9.39 degrees | 18 |
| 12:55:51 | 159849.4 | 7992.5 | 154.87 degrees | 3.07 degrees | 18 |
| 13:02:33 | 159904.1 | 7995.2 | 51.69 degrees | 1.09 degrees | 6 |
| 13:05:57 | 159792.3 | 7989.6 | 53.42 degrees | 2.86 degrees | 6 |

At 13:05:57 the three thresholds give median count periods of 159784.3,
159792.3 and 159791.2. Their 8192 phase drift is approximately 53 degrees;
their 8000 drift is approximately 2-3 degrees. Agreement across force thresholds
and captures supports the scale hypothesis without optimizing phase or c to
make the F-V curve look better. Residual drift remains and is not automatically
corrected.

Using 8000 as an explicit alternative, with the same 2-inch crank radius,
28-inch upper pivot height, zero horizontal offset and physical phase zero,
brings the latest capture's separate bands into closely overlapping cycles.
See [the comparison](dyno_test_20261006_130557_079726_phase_comparison.png).
Color represents time in the recording, exposing the systematic progression
between successive cycles in the original motion calculation.

The sawtooth median curve has another consequence: at a given incorrectly
calculated speed, the force data contain distinct high-force and low-force
populations. Small changes in the population balance between adjacent bins
can make the median jump. A single/two-stage fit of those medians describes
the bins mathematically but cannot establish true damping coefficients while
the motion calibration is unresolved. Actual hysteresis can remain after
count calibration; the alternative deliberately retains it.

## Force/data checks

For 13:05:57, no missing ADC conversions, duplicate timestamps, large gaps or
ADC rail readings were logged. Every analysis force value equals the recorded
force. Force varies linearly with ADC counts with slope 0.00046569999 lbf/count,
matching the source's LOAD_SCALE=0.0004657; maximum rounding residual is
0.000055 lbf. ADC range is -6991 to 222241, far inside its signed 24-bit rails.
These checks verify conversion consistency and logged continuity, not the
physical load-cell scale, zero under load, or force/encoder delay. Known applied
loads remain necessary to verify actual force accuracy.

## Reproduce and next physical check

The standalone diagnostic is read-only with respect to captures/firmware:

```powershell
python review\check_capture_phase.py dyno_test_20261006_130557_079726.csv
```

It writes a phase/count JSON and comparison figure in `review`. The saved
five-capture results are `oct06_phase_diagnosis.json` (the JSON is replaced
with the captures supplied on each invocation).

The candidate F-V plot and exports are already saved in `analysis\encoder_8000_check`.
To reproduce them:

```powershell
python dynologger.py --plot dyno_test_20261006_130557_079726.csv --recompute-motion --encoder-cpr 8000 --upper-height 28 --upper-offset 0 --gear-ratio 20 --phase-offset-deg 0 --output-dir analysis\encoder_8000_check
```

The default remains firmware motion with 8192 counts. `--encoder-cpr 8000`
alone does not change a modern recording's velocity; `--recompute-motion` and
explicit geometry/ratio/phase are required.

Physically verify counts for one full crank revolution (preferably several
complete revolutions), referenced to the same crank mark, without re-zeroing
between endpoints. Expected magnitude is 160000 counts for 8000 motor counts,
or 163840 for 8192, at 20:1. Check the encoder's programmed PPR and compare
slow and running counts against a crank index/reference if lost counts are
suspected. A wrong initial zero or fixed sensor delay generally produces a
phase offset; the roughly linear cycle-to-cycle progression here specifically
raises count scale, gearbox ratio and lost-count concerns. Repeatable changing
damper response can also move force landmarks, so the force diagnostic alone
does not distinguish these mechanisms or authorize a certified calibration.

No firmware setting was changed, firmware uploaded, or hardware operated.
