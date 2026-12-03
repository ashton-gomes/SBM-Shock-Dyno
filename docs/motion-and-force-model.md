# Video and mount verification (2026-10-24)

Checked against the tracked video (`shock_dyno_video_analysis.md`) and the MEC441
progress report. Two settings changed, and the motion formulas did not:

- `UPPER_PIVOT_HEIGHT_IN` 28.0 -> **19.5 in**. The shock pivots at its own top eye
  in the floating-brace tabs. Video d/r = 9.78, times r = 2.0 in. Re-measure when
  the mount is moved. The guidance below about "uppermost fixed heim" does not
  apply to this whiffle-tree mount.
- `LOAD_CELL_AXIS` ShockAligned -> **FixedAxis, vertical**. Report Sec. 8.2.3: the
  S-type cell stands vertically between the braces, so it reads F*cos(beta).
  Max correction 0.53%. New `LOAD_CELL_LEVER_RATIO` (1.0 until measured).
- Zero theta at full compression, found as the minimum exposed shaft, not by eye.
- Gear ratio 20 -> **19.5:1** (`ENC_COUNTS_PER_CRANK_REV` = 159744). Logs show the
  force pattern repeats every ~159745 counts (36 runs). With 20:1, phase drifted
  ~9 deg/rev and velocity read 2.5% low. The 20:1 statements below are outdated.

Full Python-side guidance: [python-processing-guide.md](python-processing-guide.md).

# Motor-encoder correction (2026-10-03)

The encoder is on the motor, with a confirmed 20:1 reduction. This review corrected phase, velocity and delay compensation accordingly and changed ADC reads to the library transaction-based SPI mode 1 path. Prior verification counts below document the earlier geometry work; current checks passed 537188 native assertions plus 14 Python regressions. See [data and F-V review](data-and-fv-review.md) for the current acquisition/plotting findings and calibration limits.

# Motion and force model verification

The supplied `20260513_134915_1.mp4` (5.22 seconds, approximately 30 fps) shows
the shock changing angle as its lower eye follows the rotating crank pin. No
separate guided slider or fixed-length connecting rod is visible. This model
therefore treats the assembly as a telescoping member between a fixed upper
pivot and a rotating lower pivot. The user confirmed a 2-inch crank radius and
a load cell with heim joints at both ends that stays axially loaded.

## Force for the confirmed mounting

The load cell is inline with the shock. Its axis follows the applied force:

```text
F_axial_lbf = (ADC_raw - ADC_tare) * LOAD_SCALE
```

Tilting relative to the frame does not require a correction when the sensor
tilts with the force. `LOAD_CELL_AXIS = ShockAligned` is the configured mode;
the display, waveform and `Force_Corrected_lbf` CSV column use this axial force.
The existing `Force_lbf` CSV column retains the calibrated sensor reading.
The two forces are equal for a valid inline measurement.

The old expression `cos(asin(clamp(r*sin(theta), -1, 1)))` used a length in an
inverse trigonometric function requiring a dimensionless ratio. With r=2 inches,
it clamped much of the cycle to +/-1, making the corrected force nearly zero.
It also describes neither this swinging geometry nor this cell's mounting.

For an alternative installation with a truly fixed sensing axis, define alpha
as its angle clockwise from vertical. The model supports that case explicitly:

```text
F_sensor = F_axial * cos(beta - alpha)
F_axial  = F_sensor / cos(beta - alpha)
```

This is a component measurement, so recovering axial force requires division.
An inline cell has beta=alpha at every instant, giving a factor of 1.
The fixed-axis mode rejects projections with absolute cosine below 0.1 instead
of clamping and reporting a misleading force. This does not correct cross-axis
sensitivity or fixture bending; the chosen mode must match the actual load path.
[Interface's Load Cell 101 Guide, page 31 (PDF page 35)](https://www.interfaceforce.com/wp-content/uploads/Interface-Load-Cell-101-Guide-2024-Edition.pdf)
describes the cosine component response and additional moment effects.

## Exact motion of the swinging assembly

Place the crankshaft center at (0,0), with x right and y up. Let the fixed upper
assembly pivot be U=(a,h). For an inline load cell or rigid adapter above the
shock, measure to the uppermost **fixed** heim pivot, including those members in
the assembly; their constant axial length cancels from the stroke and velocity.
Let r be the crank radius, and theta=0 place the crank pin vertically above the
shaft. Increasing theta is clockwise:

```text
P(theta) = (r*sin(theta), r*cos(theta))
dx = a - r*sin(theta)
dy = h - r*cos(theta)
d(theta) = sqrt(dx^2 + dy^2)
beta(theta) = atan2(dx, dy)
extension_from_zero(theta) = d(theta) - sqrt(a^2 + (h-r)^2)
omega = RPM_motor * 2*pi/(60*20)
v_axial = omega * r * (h*sin(theta) - a*cos(theta)) / d(theta)
```

Distance and extension are in inches, velocity in inches/second. Positive
velocity means extension, negative means compression. `Eye_Distance_in` is the
total pin-to-pin assembly distance; it is the shock eye distance only when no
extra inline cell/adapter length is included. Extension is referenced to theta=0,
which is the shortest distance only for a centered upper pivot (a=0).

For a=0, stroke=2r=4 inches and the exact velocity is:

```text
v_axial = omega * h*r*sin(theta) / sqrt(h^2+r^2-2*h*r*cos(theta))
```

The original `-r*sin(theta)*omega` approximated a vertical crank-pin coordinate,
not the derivative of shock length. It omitted the varying angle and had the
opposite sign from the extension-positive convention used here.

## Required calibration

Only `CRANK_RADIUS_IN = 2.0` existed in the original project. There was no upper
pivot distance, connecting-rod length, or equivalent parameter in `include`,
`source`, `src`, `lib`, `test`, or `platformio.ini`. The new settings in
`include/Config.hpp` are:

- `UPPER_PIVOT_OFFSET_IN`: horizontal distance a from shaft to fixed upper pivot,
  positive to the right, negative to the left. Set 0 only after checking alignment.
- `UPPER_PIVOT_HEIGHT_IN`: vertical distance h from shaft to fixed upper pivot.
  It must exceed the crank radius for this upper mounting.
- `ENCODER_DIRECTION`: +1 if clockwise motion increases counts, otherwise -1.
- `CRANK_PHASE_OFFSET_DEG`: optional measured offset from the manual zero position.
- `FORCE_SAMPLE_DELAY_US`: optional measured ADC/filter delay; default 0 pending
  measurement, not an assumed delay correction.

The user confirmed a centered upper pivot, configured with zero horizontal offset. The user supplied an approximate 28-inch upper-pivot height, now configured as 28.0 inches. The video has no
calibrated ruler or perspective correction, so pixel estimates are unsuitable
as final dimensions. Inline axial force remains valid with these settings
unset; geometry-dependent fields report `nan`, `Motion_Valid=0`, and the screen
shows `Motion N/A`.

After entering the measured dimensions, stop the machine, place the crank pin
vertically above the shaft, and press the encoder-zero button or send `z`.
Verify encoder direction by jogging. Starting a test no longer changes this
physical angle reference. Boot does not claim the crank is physically homed.
Tare and encoder zero are rejected while running.

The user confirmed a motor-mounted encoder with 8192 quadrature counts per motor revolution and a 20:1 motor/crank reduction. One crank revolution therefore produces 163840 counts. Crank phase uses this complete count interval; motor RPM is divided by 20 for axial velocity and delay compensation. `RPM`, `Enc_Deg`, `Enc_Rad`, and `Revolutions` retain motor-encoder units. Verify the physical counts, clockwise direction, crank zero, and backlash. No conversion from VFD hertz to shaft RPM is assumed.

## Acquisition and accuracy limits

The ADC data-ready interrupt latches encoder counts and microsecond time. A
conversion sequence check rejects an SPI read spanning a newer ADC conversion.
RPM uses signed raw-count differences over a minimum 5 ms window, independent
of the physical angle zero. Encoder differences account for 32-bit wrap, and
phase reduces integer counts modulo one revolution before float conversion.
CSV retains its original first 11 columns and appends phase, geometry, axial
velocity, projection, validity and conversion timestamps/sequence numbers.
`Enc_Deg`, `Enc_Rad` and `Revolutions` retain the raw encoder-relative convention;
`Crank_Phase_rad` uses the calibrated clockwise-positive physical reference.
`VFD_Freq_Setting` retains its original units of tenths of a hertz.
Skipped sequence numbers expose acquisition gaps during UI, USB or Modbus work;
this is not a lossless hardware acquisition guarantee.

DRDY alignment does not itself remove the ADS1220 digital-filter group delay.
Any configured delay correction assumes nearly constant speed during the delay.
Measure it before fitting force-versus-velocity curves at high speed. The
[TI ADS1220 datasheet](https://www.ti.com/lit/ds/symlink/ads1220.pdf) defines the
conversion timing; the existing firmware setting remains 330 SPS.

`LOAD_SCALE = 0.0004657 lbf/count` was retained because neither the video nor
the project provides known-load calibration measurements. Verify tare and span
with known tension and compression loads over the working range. Tare averaging
uses a 64-bit accumulator, and ADC rail readings invalidate axial force instead
of presenting a clipped value as valid. Calibration, sensor alignment, filter
delay, compliance, friction, gravity and moving-part inertia still determine
physical measurement accuracy. The reported axial force is the force in the
load path, including spring/gas force and applicable inertial effects; it is
not automatically isolated hydraulic damping force. The video cannot validate
the force calibration or quantify those effects.

## Numerical verification

`test/test_dyno_model.cpp` tests the actual model header, using independent
double-precision finite differences of pin-to-pin distance over full cycles,
several horizontal offsets, and forward/reverse/stationary rotation. It checks
the 4-inch centered stroke, signed inline force throughout the cycle, recovery
from simulated fixed-axis component readings, invalid geometry, singular
projections, missing calibration, and hardware-counter wrap.

Build the host checks with any C++11 compiler, for example:

```powershell
c++ -std=c++11 -Iinclude test/test_dyno_model.cpp -o test_dyno_model.exe
./test_dyno_model.exe
```

Build the Teensy firmware with `pio run`. These software checks verify the
equations and compilation; they do not replace measured geometry and a
known-load hardware validation.

Verification completed: the native C++ checks passed all 77,783 assertions,
and the Teensy 4.1 PlatformIO firmware build passed. Firmware was built locally;
it was not uploaded to the machine. No physical load calibration was performed.

Further independent vector, power-balance, symbolic, ADC and encoder checks are
recorded in [the detailed verification report](verification/further-math-verification.md).
These checks found and verified a fix for tare accepting clipped ADC readings.
