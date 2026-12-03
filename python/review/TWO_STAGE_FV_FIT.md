# Optional low/high-speed F-V fit

The shared plotter now defaults to `--fit-mode auto`. Each compression/rebound
branch independently gets either its existing straight-line fit or a continuous
two-stage fit. Run the logger as usual:

```powershell
python dynologger.py --port COM5 --fit-mode auto
```

Use your Teensy's actual port. This option changes analysis after capture; it
does not command the motor to a higher speed. A run must actually cover speeds
below and above a knee to estimate both slopes. Higher speed does not by itself
require two slopes, and the fit may be either digressive or progressive.

To replot a saved capture or explicitly keep one line per branch:

```powershell
python dynologger.py --plot dyno_test_20261003_130945_812659.csv --fit-mode auto
python dynologger.py --plot dyno_test_20261003_130945_812659.csv --fit-mode linear --output-dir analysis\linear_only
```

The offline entry point accepts the same `--fit-mode` argument. `--raw` continues
to suppress fit overlays. Both fit modes preserve the force samples, zero,
sign, motion calibration, and existing analysis window.

## Continuous model and selection

For speed s = |v|, the two-stage model is:

`F(s) = b + m_low*s + (m_high - m_low)*max(0, s - knee)`

The two lines meet at the knee; there is no force step. The intercept is fitted
freely and neither line is extrapolated beyond the occupied median-speed range.
Fits give equal weight to each occupied speed-bin median, as the previous
straight-line fit did. c = dF/dv, so c = -m for compression and +m for rebound
with extension-positive velocity. Negative slopes remain visible.

Two stages are used only when all these conservative gates pass:

- At least six occupied median-speed bins on each side, with each side spanning
  at least 20% of the measured median-speed range.
- At least 30% reduction of median-point squared residuals versus one line.
- BIC improvement of at least 10, counting the fitted knee as a fourth parameter
  versus two parameters for one line.
- At least 20% lower total prediction error in five interleaved held-out folds.
  Each fold independently refits both the straight line and the two-stage knee
  using its training points.
- The five refitted knees span no more than 20% of the measured speed range.

Exact straight/constant data stay linear. Insufficient support, weak improvement,
or unstable knees also keep the straight line. There is no option to force a
knee. These checks support a descriptive approximation of the median curve;
they are not a confidence interval or proof of hydraulic valving. Neighboring
bins share the same recording, and broad hysteresis, inertia, phase errors or
encoder calibration errors can still influence the curve. The outstanding
8192-versus-8000 encoder-count check remains separate.

## Saved results

- `_fv.png`: selected fit overlays on both F-V panels; diamond at a supported
  knee; low/high c and knee labels, or a single c when two stages are unsupported.
- `_fv_fit.csv`: selected model, branch c or separate low/high c, knee, intercept,
  fit quality, and selection diagnostics. A two-stage row leaves the single-c
  fields blank to avoid confusing the whole-range slope with either segment.
- `_fv_linear_fit.csv`: the previous whole-range linear summaries for comparison.
- `_quality.json`: both `fv_models` and original `linear_fits`, including reasons
  for retaining a straight line and the fitting setting.

`average_c_lbf_s_per_in` remains the mean of the two whole-range LINEAR c values.
If both branches support knees, separate low/high means are reported too. Their
knees are independent; these means do not imply one shared knee or speed range.
If just one branch supports a knee, its segment c values are reported separately
and are not averaged with the other branch's single c.

## Latest saved capture and validation

Reprocessed `dyno_test_20261003_130945_812659.csv` with default firmware motion:

| Branch | Selected model | c low / single (lbf s/in) | c high (lbf s/in) | Knee (in/s) |
| --- | --- | --- | --- | --- |
| Compression | One line | 8.323 | — | — |
| Rebound | Two stages | 2.082 | 10.020 | 2.144 |

The rebound fit reduces held-out median prediction error by approximately 93.4%.
Compression fails the required complexity-penalized improvement, so it stays
linear. These are provisional measured-curve summaries subject to the hardware
calibration limitations above.

All 30 regression tests pass. The ten new tests cover both digressive/progressive
knees, continuity, noisy straight lines, constant curves, isolated spikes,
insufficient support, explicit linear mode, speed scaling, force offset/polarity,
independent branch selection, unchanged samples, and segment-average reporting.
Both CLI entry points were checked using saved recordings. No hardware was run
or firmware changed for this update.
