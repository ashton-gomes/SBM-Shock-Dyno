# Force-velocity acquisition review (2026-10-03)

The encoder is motor-mounted: 8192 quadrature counts per motor revolution and
20 motor revolutions per crank revolution, confirmed by the user. Crank phase
therefore uses 163840 counts per revolution. `RPM` remains signed motor RPM;
geometry and ADC-delay compensation divide that speed by 20.

The upper-pivot height is the user's approximate 28-inch value. The user confirmed a centered upper pivot, configured with zero horizontal
offset. Inline heim-mounted force remains axial
and signed, with no frame-angle cosine multiplication.

Acquisition and tare now call the installed ADC library's `Read_Data()` and
`DataToInt()`, selecting SPI mode 1 explicitly. Data-ready snapshots, signed ADC
rail rejection and conversion sequence checking remain in place. Main-loop
blocking can still skip conversions; this is not a lossless sampling guarantee.

Both Python entry points in the sibling `senior design python` workspace now
use `dyno_analysis.py`. They preserve zeros, signs and hysteresis, accept the
modern axial velocity/validity fields, and report timing gaps. Automatic cycle
mean removal, phase optimization, polarity rectification and digressive fits
were removed. Legacy CSV files require actual geometry and phase to report
velocity. New files with invalid motion do not fall back to guessed dimensions.

Fourteen Python regression tests passed. Native checks passed 537188 assertions,
including the actual motor-speed adapter with synthetic test-only dimensions;
run `python test/verify_data_math.py` using the project's existing Zig compiler.
The Teensy build passed. Firmware was not uploaded. No known-load calibration or
hardware timing measurement was performed.

The full [review, sources and usage instructions](../../../../senior%20design%20python/review/CODE_REVIEW.md)
and [saved-force comparison](../../../../senior%20design%20python/review/force_processing_comparison.png)
are in the Python workspace. Preserve unloaded tare, verify span/sign with known
loads, set physical crank zero with the pin above the shaft, and independently
measure timing before treating the F-V curve as calibrated damping data.
