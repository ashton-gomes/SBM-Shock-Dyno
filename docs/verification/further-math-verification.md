# Independent verification of axial force and motion

No angle correction is required for an ideal inline load cell whose sensing
axis stays aligned with the shock force throughout the stroke. The relevant
angle is **between the force and the sensor axis**, not between the shock and
the machine frame. This conclusion follows from the user-described freely
articulating heim joints and inline load path. The video shows shock rotation
but does not expose enough of the load cell to independently verify its entire
mounting or its alignment under load.

## Independent derivation

Let the shock direction from the lower pin to the fixed upper pivot be the
unit vector u, and its signed axial force be F. The applied force vector is
F*u. A single-axis load cell measures the component along its sensing direction n:

```text
F_cell = (F*u) dot n
```

For a cell following the shock, n=u and u dot u=1, so F_cell=F. For a fixed
vertical cell and shock angle beta from vertical, F_cell=F*cos(beta).
These are different physical installations. Articulating joints are appropriate
for avoiding moment and side loads, but should be free to articulate over the
entire motion. Do not use frame tilt as a software correction for an aligned
cell. [Interface's technical library](https://www.interfaceforce.com/support/technical-library/)
describes rod-end bearings and the importance of a single axial load path.

For example, a 100 lbf force remains 100 lbf in an aligned cell at 0°, 10°, or
30° of frame tilt. Applying cos(30°) would give 86.603 lbf, an introduced error
of 13.397%. These angles are illustrative, not estimates of this machine's tilt.

![Independent force projection example](inline-force-verification.png)

The exact planar pin-to-pin distance is

```text
d^2 = a^2 + h^2 + r^2 - 2*r*(a*sin(theta) + h*cos(theta))
```

Differentiate with respect to time, with omega=dtheta/dt:

```text
2*d*v = 2*r*omega*(h*sin(theta) - a*cos(theta))
v = r*omega*(h*sin(theta) - a*cos(theta)) / d
```

This derivative remains exact when crank speed changes, provided omega is the
instantaneous crank speed. It is the same expression used by `DynoModel.hpp`.
Using the independent force vector at the crank pin to compute clockwise torque
also gives `torque*omega + F*v = 0`: the model satisfies virtual work and power
balance with the extension-positive convention.

## Tests actually run

A temporary native harness compiled the actual `DynoModel.hpp` and
`source/Sensors.cpp`; only the Arduino clock, ADC, encoder and display interfaces
were replaced by mocks. The test code is in `.pio/math-verification/verify_math.py`
and does not run on or command the machine.

| Check | Coverage | Result |
| --- | --- | --- |
| Force-vector projection and motion | 50,000 deterministic random cases, 2 in radius, synthetic upper heights 2.01–80 in, offsets -15–15 in, speeds -60–60 rad/s, signed loads -1000–1000 lbf | Passed |
| Velocity | Independent central differences of double-precision pin distance | Largest absolute discrepancy 0.000020479 in/s |
| Inline force | Known vector force projected onto the rotating sensor axis | Recovered axial force, independent of frame tilt |
| Fixed-axis force | Known force vector projected onto independent fixed axes | 46,723 valid cases recovered; 3,277 near-perpendicular cases rejected |
| Fixed-axis float arithmetic | Compared recovered force to known input force | Largest absolute discrepancy 0.000549317 lbf |
| Power balance | Independently computed torque from force vector at the crank | Maximum residual divided by max(1, abs(F)*r*abs(omega)) = 2.3886e-7 |
| Actual ADC conversion | 100,000 signed 24-bit ADC/tare combinations | Maximum rounding discrepancy from double arithmetic with the configured scale: 0.000244108 lbf |
| Actual encoder phase | 49,155 positions, including both count-wrap boundaries | Maximum phase discrepancy 4.1984e-7 rad (0.0000241°) |
| Actual encoder RPM | Forward, reverse, wrap and zero elapsed time | Passed |
| Actual tare | Large sums, zero samples, running machine, both ADC rails, recovery after rejection | Passed after clipped-tare fix |
| Symbolic verification | Differentiation, inline projection, fixed-axis projection, power balance | All four residuals simplify exactly to zero |

The new harness passed 445,898 assertions. The existing model test passed
77,783 assertions. The Teensy 4.1 firmware build also passed after the fix.
The sampled geometry is synthetic and deliberately broad; it does not supply
the missing hardware dimensions. Numerical discrepancies describe arithmetic
in these tests, not the physical sensor accuracy or a universal error bound.
Machine-readable results are in [numerical-results.json](numerical-results.json)
and [symbolic-results.json](symbolic-results.json).

## Issue found and fixed

The previous tare routine could average positive or negative ADC rail readings
and mark them as a valid zero. It now rejects clipped and out-of-range samples
and preserves the previous calibration. The sampling path and tare share
`adc_sample_valid`, so their ADC-validity rules agree.
Startup preserves a tare-failure message instead of replacing it with `Ready`,
and its serial diagnostic identifies the unloaded-tare requirement.

## What is still needed for accurate measurements

- Tare with the cell genuinely unloaded. Boot currently attempts automatic tare;
  if the installed shock has gas or spring preload, that preload is subtracted.
  The resulting force is relative to that tare, not the absolute total axial
  force. Use an unloaded tare for absolute force.
- Verify `LOAD_SCALE` with known axial loads in tension and compression over
  the working range. This mathematical test cannot verify its physical span,
  nonlinearity, hysteresis, temperature drift, or cross-axis response.
- Measure both fixed upper-pivot coordinates and set physical crank zero to
  enable velocity. Those coordinates still default to `NAN`; axial force is
  independent of them in the current inline mode.
- Check force/velocity timing with measured data. The ADC has a conversion/filter
  delay and RPM is a count/time average over a minimum 5 ms window, rather than
  a perfect instantaneous measurement during speed changes. No unmeasured delay
  or acceleration compensation was invented.

The measured quantity is force at the load cell. If the desired output is
hydraulic damping force alone, spring/gas preload, friction, gravity and the
dynamics of any material between the sensor and the chosen measurement point
may need separate modeling and measurements. That is a different correction
from the geometric angle projection, and it cannot be determined from this
video or uncalibrated simulated data. No firmware was uploaded and no hardware
force calibration was performed.
