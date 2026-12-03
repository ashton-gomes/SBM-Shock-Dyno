# Shock dyno acquisition and force-velocity review

Follow-up: requested straight-line fits, effective c values, offset diagnostics
and an encoder-resolution comparison are now available. See
[F-V fits and offset investigation](FV_FIT_AND_OFFSET.md). The original review
below records the initial correction; current Python regression count is 20.

Reviewed the two Python tools, 40 raw CSV files (including copies in the offline
folder), the PlatformIO project `260912-120552-teensy41`, and its installed ADC
library. User confirmed the encoder is on the motor, 8192 quadrature counts per
motor revolution, a 20:1 gearbox, and approximately 28 inches from crankshaft
center to the fixed upper heim pivot including the load-cell assembly, with a
centered upper pivot (zero horizontal offset).

## Findings and corrections

| Issue | Effect | Correction |
| --- | --- | --- |
| Firmware used motor encoder phase as crank phase | 20 apparent crank revolutions per physical revolution; wrong motion frequency and velocity | 163840 encoder counts per crank revolution; divide motor RPM by 20 for velocity and delay compensation |
| Python multiplied force by frame-angle cosine | Alters an already axial measurement from the documented inline heim-mounted cell | Keep calibrated signed axial force; no frame-tilt projection |
| Automatic phase search minimized F-V loop area | Can remove actual hysteresis and confuse load effects with sensor latency | No automatic shift; only an independently measured delay may be requested |
| Force mean subtracted separately each cycle | Erases preload and real compression/rebound asymmetry; can introduce discontinuities | Preserve recorded force; constant measured zero adjustment is explicit |
| Zero force classified as stale | Replaces valid zero crossings with invented samples | Keep zeros; use ADC rails and modern validity/sequence fields |
| `abs()` forced compression/rebound signs | Hides polarity/zero/phase faults and legitimate force crossing | Force remains signed; classify direction using axial velocity |
| Digressive fit shown as main result | Can suggest a knee or damping law unsupported by the measurement | Show the complete signed F-V scatter and directional medians with sample spread |
| Filters assumed uniform sampling | Millisecond duplicates and large timing gaps make filter frequency/time inaccurate | Default filtering disabled; optional filter resamples only within valid contiguous intervals and excludes boundary transients |
| Duplicate Python processing pipelines | Logger and offline tool can disagree | Both use `dyno_analysis.py` |
| Installed `Read_Data_Samples()` lacks its own SPI transaction | Does not explicitly select the ADS1220's required mode 1 during measurement reads | Use installed `Read_Data()` plus `DataToInt()` for capture and tare; this read selects mode 1 and signed conversion |
| Serial timeout treated as complete line | Can save truncated measurements | Accumulate bytes until newline, validate row width and numeric values, preserve incomplete captures |

The old `--vel-cutoff` argument was unused; geometry arguments also failed in
some functions because Python default parameter values captured the original
constants. The new shared settings are passed explicitly.

## Evidence from saved measurements

For `dyno_test_20260513_141549.csv`, reproducing the original processing changed
the recorded mean force from **-6.69555 lbf** to **+0.000635 lbf**. The RMS difference
between original recorded force and the processed force was **6.71927 lbf**.
That particular file selected zero automatic phase shift; its offset change
comes from cycle averaging/smoothing/projection. The corrected default pipeline
changes none of its recorded force values (maximum absolute change **0 lbf**).

See [force comparison](force_processing_comparison.png),
[comparison numbers](original_processing_comparison.json), and
[recording audit](recording_audit.csv).

Several recordings have 104 ms maximum gaps, mean logged rates around 155-163 Hz,
and duplicate millisecond timestamps despite typical 3 ms intervals. Reporting
333 Hz from median spacing alone conceals missing samples. Early 30-second files
contain only approximately 423-428 samples. Their hardware-era ADC settings are
not recorded, so these files cannot establish the independent ADC conversion
rate or force/encoder synchronization. Modern CSV sequence numbers expose missing
conversions between logged rows. Equal numerical ADC readings are not, by
themselves, proof of stale conversions.

The fitted load-cell scale in these files is consistent with the configured
`0.0004657 lbf/count`; that establishes conversion consistency, not physical
calibration. Tare offsets differ between tests. Known weights and polarity tests
are needed to validate the scale, offset, and sign.

## Physical model and plotting convention

The current project documents a telescoping assembly with fixed upper pivot
U=(a,h), rotating lower pin P=(r*sin(theta),r*cos(theta)), theta=0 when the pin is
above the shaft, and positive angle clockwise. With r=2 inches:

```text
d = hypot(a-r*sin(theta), h-r*cos(theta))
omega_crank = RPM_motor * 2*pi / (60*20)
v_extension = r*omega_crank*(h*sin(theta)-a*cos(theta))/d
theta = encoder_counts * direction * 2*pi/(8192*20) + calibrated_phase
F_axial = (ADC_raw - tare_counts) * calibrated_lbf_per_count
```

An inline freely articulating sensor measures axial force directly. A fixed-axis
sensor would require a different model. See the force component and alignment
discussion in [Interface's Load Cell 101 guide](https://www.interfaceforce.com/wp-content/uploads/Interface-Load-Cell-101-Guide-2024-Edition.pdf).

The plotted velocity is positive for extension/rebound and negative for
compression. Force preserves the calibrated sensor polarity. Use `--force-sign
-1` only after a known tension/compression polarity test; do not derive the sign
from the direction of motion. The second F-V panel uses absolute velocity but
keeps the same signed forces. Medians combine increasing/decreasing speed within
each direction; shaded bands show the 10th-90th percentile **sample spread**, not
confidence intervals or instrument accuracy. The full scatter retains the loop.

An entire-cycle graph is a continuous velocity plot. A peak-velocity curve
requires multiple test speeds and force measured at peak shaft velocity for each
stroke, rather than independently pairing maximum force and maximum velocity.
Hysteresis contains useful behavior and need not disappear. These distinctions
are documented in [Penske's S-Link manual, pages 9-12](https://www.penskeshocks.com/hubfs/Resources/Manuals/SLink%20Manual.pdf).

## Remaining calibration

The height supplied is approximate. Measure both upper pivot coordinates to
improve velocity accuracy. Horizontal offset is user-confirmed zero;
both dimensions should still be checked with physical measurements. The 20:1 ratio is confirmed, but verify
8192 motor counts and 163840 counts per crank revolution physically, including
encoder direction and backlash/compliance effects. A motor encoder cannot
directly observe lost motion at the crank.

Set physical zero with the pin above the shaft, while stopped. A motor encoder's
index occurs 20 times per crank turn and is insufficient by itself to identify
absolute crank phase. Preserve the zero across test start; starting a test at an
arbitrary angle must not silently redefine phase.

Tare with the load cell unloaded to retain absolute load-path force. Firmware
still attempts tare at startup; if the installed shock already applies gas or
spring load, the stored zero subtracts that preload. A plotter cannot restore
unknown force subtracted in hardware. Verify span and polarity with known
tension and compression loads across the operating range.

The ADS1220 is configured for nominal 330 SPS normal-mode conversion. Its
conversion/filter delay is separate from CPU logging delay; data-ready alignment
does not eliminate it. Confirm with an independent dynamic timing measurement
before setting compensation. The [TI ADS1220 datasheet](https://www.ti.com/lit/ds/symlink/ads1220.pdf)
specifies SPI mode 1, conversion timing and digital filtering. Main-loop UI,
Modbus and USB work can still skip conversions; the fixes do not claim lossless
hardware acquisition. Capture at fixed speed for comparisons, monitor temperature
and run repeat tests. Mixed-speed sweeps combine different conditions in the
direction medians.

Load-path force includes gas/spring force, friction, gravity and relevant inertia.
It is not automatically isolated hydraulic damping. No arbitrary cycle mean or
curve fitting should be used to subtract those contributions.

## Usage

For a new CSV from calibrated firmware:

```powershell
python dynologger.py --plot new_test.csv
python "offline plotter\offline_dyno.py" new_test.csv
python dynologger.py --port COM5
```

Outputs go into an `analysis` directory: original columns plus derived values and
row-selection flags, a signed directional F-V CSV, a quality JSON, and a PNG.
Existing captures/previous plots remain available. `--show` uses an interactive
Matplotlib backend rather than forcing `Agg`. `--raw` removes trimming and filters;
ADC/motion validity checks still apply. No digressive knee is automatically
reported. The later requested linear fits report free intercepts and effective
slopes, as explained in the follow-up report.

For an old 11-column CSV, supply the **actual geometry and phase for that test**:

```powershell
python dynologger.py --plot old_test.csv --upper-height 28 --upper-offset 0 --gear-ratio 20 --phase-offset-deg ACTUAL_PHASE
```

Replace the uppercase placeholders with measured numbers. The old script's
assumption of maximum extension at zero corresponds to phase=180 only for a
centered upper pivot. The saved files do not establish that physical zero was
actually set. Legacy velocity uses encoder count differences and timestamps,
avoiding logged startup RPM spikes; millisecond quantization limits instantaneous
velocity precision. Invalid new firmware motion fields are respected; the tool
does not replace them with guessed geometry.

`--force-cutoff` and `--vel-cutoff` optionally apply a second-order offline
forward/backward filter using actual sample times. This is zero-phase software
filtering but changes amplitude and bandwidth. It is disabled by default.
[SciPy's sosfiltfilt documentation](https://docs.scipy.org/doc/scipy/reference/generated/scipy.signal.sosfiltfilt.html)
describes the filtering and endpoint padding. Very short intervals are excluded
when filtering is requested. `--force-delay-ms` adds only a measured delay beyond
any firmware compensation and drops unavailable endpoints; it never pads a
fabricated constant tail.

## Verification and artifacts

- 14 Python regressions passed: preservation of preload/asymmetry/hysteresis,
  zero readings, incorrect-polarity visibility, independent geometry derivatives,
  20:1 forward/reverse motion, invalid motion, ADC rails, duplicate timestamps,
  microsecond wrap, missing/repeated conversion sequence numbers, bounded explicit
  delay, gap handling, requested-window limits, and partial serial capture.
- Native firmware checks passed **537188 assertions**, including independent
  finite differences, force-vector projection, power balance, ADC conversion,
  full crank phase/wrap, and the actual motor-speed adapter with synthetic
  test-only dimensions. Maximum broad-case velocity arithmetic discrepancy was
  approximately 0.0000205 in/s; this is a numerical test result, not sensor accuracy.
- Teensy 4.1 PlatformIO compilation passed. No firmware was uploaded and no
  hardware was operated or physically calibrated.
- Original Python and firmware sources are backed up in `review/original_scripts`
  and `review/original_firmware`. A reviewable firmware diff is in
  `review/firmware_changes.diff`. Native checks are reproducible with
  `python test/verify_data_math.py` inside the PlatformIO project using its existing
  Zig compiler; results are written under `.pio/data-verification`.

The plot in `illustrative_assumptions` uses the **old unverified** 22-inch centered
geometry and a 180-degree phase solely to expose the full loop on an existing
recording. It is not a calibrated final F-V result and must not be used for tuning
until that old test's physical geometry and phase are established.

The [provisional F-V preview](provisional_fv.png) uses the user-confirmed centered
28-inch geometry and 20:1 ratio with the recorded signed force, but assumes the
historical crank zero was at the bottom (phase 180 degrees). That phase is not
verified by the CSV. A fresh capture with physically set zero is required to
remove this uncertainty. Its sample data and settings are saved alongside it.
