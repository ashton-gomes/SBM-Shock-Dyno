# F-V line fit, offset and scatter

The current plotter also offers automatic low/high-speed fits when a knee is
supported. See [the two-stage fit update](TWO_STAGE_FV_FIT.md) for options,
selection checks and the latest capture. The whole-range linear summaries
discussed below are still retained separately.

The plotter now adds separate compression and rebound straight-line fits to the
direction median points, giving equal weight to each occupied speed bin. The
intercept is fitted freely; force samples, zero, sign and phase are unchanged.
Fits extend over the measured median-point range, with no forced zero crossing.

For `dyno_test_20261003_123419_081194.csv`:

| Branch | Fitted force versus absolute speed s (in/s) | Effective c = dF/dv (lbf s/in) | R-squared of medians |
| --- | --- | --- | --- |
| Compression (v=-s) | F = 17.690 - 8.406*s lbf | 8.406 | 0.9625 |
| Rebound (v=+s) | F = 15.799 + 4.142*s lbf | 4.142 | 0.8417 |

The arithmetic mean of these two c values is **6.274 lbf s/in**. This summarizes
approximately 0.05-3.18 in/s in this test. A single straight line does not describe
the full nonlinear/hysteretic response. The coefficients are effective signed
load-path slopes, not isolated hydraulic damping coefficients. Compression's
line slopes downward on the absolute-speed panel but upward when plotted against
signed extension-positive velocity. Negative c is retained if sensor polarity or
the measured response gives a negative slope; it is not silently rectified.

The latest PNG was regenerated in `analysis`; each future capture/replot gets
the same overlays. Results are also saved in `_fv_fit.csv` and `_quality.json`.
The mean is printed in the terminal and on the plot. R-squared refers to the
median points, not to every individual force sample or hardware accuracy.

## Approximately 20 lbf at low speed

The latest test contains 40 initial stationary samples with mean **0.00723 lbf**
and sample standard deviation **0.11843 lbf**. During the trimmed moving portion,
median force at |v|<0.15 in/s is **17.39135 lbf**. The plotted axial force equals
the recorded `Force_lbf` at every row: the plotter added no offset.

Near-zero speed in a running crank test is a turnaround, not a static unloaded
condition. Acceleration is substantial at turnaround. Spring/gas load, seal
friction, internal hysteresis, inertia of the load path and a reference tare
taken under load can all affect the force. A fitted intercept is a mathematical
summary of this entire curve; it is not a measured unloaded tare correction.
Subtracting approximately 20 lbf based only on the graph would remove unverified
physical force. Use a genuinely unloaded tare and known tension/compression loads
to check zero, span and polarity. Compare the stopped reading before and after
a test to distinguish a persistent zero change from moving-system effects.

[Penske's S-Link manual](https://www.penskeshocks.com/hubfs/Resources/Manuals/SLink%20Manual.pdf)
distinguishes continuous velocity plots, gas/friction measurements and hysteresis.

## The failed shock is not an established sole cause

Damper condition can contribute to irregular/nonlinear force, but this capture
does not identify its condition or separate it from timing/calibration/fixture
effects. Broad F-V sample spread combines acceleration/deceleration loops and
cycle variation; it is not a direct electrical-noise measurement.

The valid test records have no missing ADC sequence numbers, no large timestamp
gaps, and no invalid ADC rail readings. That rules out those logged faults in
these tests, not electrical or mechanical noise. The short stationary noise
measurement was before significant running and does not quantify motor/VFD noise.
Mechanical vibration and electrical interference can both affect strain-gauge
measurements; see [Beckhoff's strain-gauge measurement documentation](https://infosys.beckhoff.com/content/1033/ioanalogmanual/1499036171.html).

Force-peak crank phases in the latest run progress approximately 272, 287, 290,
304, 308 and 322 degrees across cycles. The earlier valid run also shows this
progression. This is an observation of force peaks relative to *calculated*
phase, not independent proof of crank position or an encoder fault. Changing
shock response can also change the phase of a force peak. Nevertheless, verify
actual encoder counts per motor revolution and per crank revolution, gearbox
ratio, backlash and timing before attributing all spread to the damaged shock.
The encoder model offers 2000 and 2048 PPR configurations, corresponding to
8000 and 8192 counts with four-times quadrature decoding. Do not change the
configured 8192 counts without physically checking the programmed resolution
and measuring a complete revolution.

Useful comparisons are a repeat run at the same speed/temperature, a known-good
shock in the same fixture, stationary zero before/after running, and measured
force/encoder synchronization. These are diagnostic comparisons, not corrections
automatically applied by this software.

## Validation

All 18 Python regression tests passed. Four new tests check recovery of known
compression/rebound c with a nonzero preload, constant-zero invariance of slopes,
retention of negative slopes, and degenerate/insufficient-speed fits. Both CLI
entry points processed real valid recordings successfully. Raw CSVs are unchanged.
No firmware changes, uploads or machine operation were performed for this fit update.

Detailed observations are saved in `offset_noise_fit_diagnostics.json`.

## Requested encoder-count comparison

After the user authorized a data-based check, both valid captures were examined
in encoder-count coordinates. Force autocorrelation suggests a repeating period
around 159700 counts per cycle, or approximately 7984 counts per motor revolution
assuming one force cycle per crank turn and the confirmed 20:1 gearbox. The
supported 8000-count setting is therefore a plausible alternative to 8192.
These are indirect inferences from force repetition, not a count calibration.
Changing force dynamics, lost encoder counts or a ratio error cannot be uniquely
distinguished using force alone.

With 8192, peak-force phases progress from approximately 272 to 322 degrees in
the latest run; the 8000 calculation keeps them approximately 262-269 degrees.
The [comparison figure](encoder_resolution_comparison.png) uses identical force
samples and test windows. No force shift, subtraction or sign correction was
introduced. Detailed algorithms, observations and both sets of fits are in
`encoder_resolution_comparison.json`.

For the latest capture, the candidate 8000-count recomputation gives c_comp=0.856,
c_reb=6.588 and arithmetic mean c=3.722 lbf s/in. Its compression line has
R-squared approximately 0.007, so a single compression c is a particularly weak
summary. The apparent median jumps occur when bins contain both distinct
acceleration/deceleration branches; a median need not sit between those branches.
Treat both sets of c estimates as provisional until encoder calibration is
settled. Do not choose the count scale merely to make a graph look smoother.

The firmware remains configured for 8192 counts. Check the encoder's programmed
PPR or physically measure a full revolution: 2048 PPR gives 8192 counts and 2000
PPR gives 8000 with four-times quadrature decoding. At the crank, one complete
revolution should give 163840 or 160000 counts respectively with the 20:1 ratio.
[Same Sky's encoder specifications](https://www.sameskydevices.com/catalog/motion-and-control/rotary-encoders/incremental/modular/amt13-v-kit)
list both programmable PPR settings.

An explicit comparison can now be reproduced without changing the saved
firmware-derived columns:

```powershell
python dynologger.py --plot dyno_test_20261003_123419_081194.csv --recompute-motion --encoder-cpr 8000 --upper-height 28 --upper-offset 0 --gear-ratio 20 --phase-offset-deg 0 --output-dir analysis\encoder_8000_check
```

Modern `Motion_Valid` flags are still respected; recomputation cannot make an
unzeroed capture valid. The configuration is printed on the comparison plot and
saved in its quality JSON. By default, firmware motion remains authoritative.
All **20** regressions passed after adding two tests for explicit modern motion
recalculation, preservation of original readings and rejection of missing
calibration. No firmware settings were changed during this comparison.
