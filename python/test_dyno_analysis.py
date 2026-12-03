"""Independent physical-signal and capture regressions; no hardware commands."""
import io
import json
from pathlib import Path
import unittest
from unittest.mock import patch

import numpy as np
import pandas as pd
from dyno_analysis import (Settings as DefaultSettings, analyze, peak_velocity_points, stroke_half, bin_fv, estimate_counts_per_rev, fit_fv_lines, fit_fv_models,
                           fitted_force, force_velocity_lag, logged_model, low_speed_loop_width,
                           lowpass_at_times, parse_firmware_lines, pin_geometry, pin_kinematics,
                           reversal_offset, sample_times, sidecar_path)
from dynologger import capture_test


def Settings(**overrides):
    """Raw load-path processing for the signal-integrity tests below: no gas
    compensation and the whole loop. The production defaults (gas compensation,
    slowing half) are tested in DynoDefaultsTests with DefaultSettings."""
    return DefaultSettings(**{"gas_offset": "none", "fv_half": "both", **overrides})


def modern(t, velocity, force):
    n = len(t)
    return pd.DataFrame(dict(Elapsed_ms=t*1000, Sample_Time_us=t*1e6,
                             Force_lbf=force, Force_Corrected_lbf=force,
                             ADC_Raw=np.full(n, 1234), Axial_Velocity_in_s=velocity,
                             Extension_From_Zero_in=np.zeros(n), Motion_Valid=np.ones(n),
                             Axial_Force_Valid=np.ones(n), ADC_Sequence=np.arange(n)))


class TwoStageFitTests(unittest.TestCase):
    @staticmethod
    def bins(x, y, branch="Rebound"):
        return pd.DataFrame(dict(Branch=[branch]*len(x), Speed_in_s=x, Force_median_lbf=y))

    def test_recovers_continuous_digressive_and_progressive_slopes(self):
        x = np.linspace(.1, 12, 35)
        knee = 4.8
        for low, high in ((15., 3.), (3., 15.)):
            y = 20+low*x+(high-low)*np.maximum(0, x-knee)
            for branch, sign in (("Rebound", 1), ("Compression", -1)):
                bins = self.bins(x, 20+sign*(y-20), branch)
                fit = fit_fv_models(bins)[branch]
                self.assertEqual(fit['model'], 'two_stage')
                self.assertAlmostEqual(fit['low_speed_c_lbf_s_per_in'], low, places=5)
                self.assertAlmostEqual(fit['high_speed_c_lbf_s_per_in'], high, places=5)
                self.assertAlmostEqual(fit['knee_speed_in_s'], knee, places=5)
                self.assertAlmostEqual(fit['intercept_lbf'], 20, places=5)
                np.testing.assert_allclose(fitted_force(fit, x), bins.Force_median_lbf, atol=1e-5)
                # The two lines meet; the graph must not introduce a force step.
                around = fitted_force(fit, [knee-1e-9, knee+1e-9])
                self.assertLess(abs(around[1]-around[0]), 1e-6)

    def test_straight_and_constant_curves_keep_one_line(self):
        x = np.linspace(.1, 12, 35)
        for y in (20+7*x, np.full(len(x), 20.)):
            self.assertEqual(fit_fv_models(self.bins(x, y))['Rebound']['model'], 'linear')

    def test_noisy_straight_curves_do_not_force_an_elbow(self):
        x = np.linspace(.1, 12, 35)
        for seed in range(10):
            y = 20+7*x+np.random.default_rng(seed).normal(0, 3, len(x))
            self.assertEqual(fit_fv_models(self.bins(x, y))['Rebound']['model'], 'linear', seed)

    def test_noisy_supported_knee_predicts_held_out_points(self):
        x = np.linspace(.1, 12, 35)
        y = 20+15*x-12*np.maximum(0, x-4.8)+np.random.default_rng(42).normal(0, .6, len(x))
        fit = fit_fv_models(self.bins(x, y))['Rebound']
        self.assertEqual(fit['model'], 'two_stage')
        self.assertAlmostEqual(fit['knee_speed_in_s'], 4.8, delta=.25)
        self.assertGreater(fit['selection']['held_out_error_reduction_fraction'], .20)

    def test_isolated_spike_does_not_create_two_stages(self):
        x = np.linspace(.1, 12, 35)
        for location in (0, 7, 17, 27, 34):
            y = 20+7*x
            y[location] += 200
            self.assertEqual(fit_fv_models(self.bins(x, y))['Rebound']['model'], 'linear', location)

    def test_insufficient_bins_or_speed_coverage_keep_one_line(self):
        for x, knee in ((np.linspace(.1, 12, 11), 4.8), (np.linspace(.1, 12, 35), 11.5)):
            y = 20+15*x-12*np.maximum(0, x-knee)
            self.assertEqual(fit_fv_models(self.bins(x, y))['Rebound']['model'], 'linear')

    def test_linear_option_disables_even_a_supported_knee(self):
        x = np.linspace(.1, 12, 35)
        y = 20+15*x-12*np.maximum(0, x-4.8)
        self.assertEqual(fit_fv_models(self.bins(x, y), 'linear')['Rebound']['model'], 'linear')
        Settings(fit_mode='linear').validate()
        with self.assertRaises(ValueError):
            Settings(fit_mode='forced').validate()

    def test_force_offset_speed_scale_and_polarity_are_preserved(self):
        x = np.linspace(.1, 12, 35)
        y = 20+15*x-12*np.maximum(0, x-4.8)
        fit = fit_fv_models(self.bins(x*1000, -y+100))['Rebound']
        self.assertEqual(fit['model'], 'two_stage')
        self.assertAlmostEqual(fit['knee_speed_in_s'], 4800, places=2)
        self.assertAlmostEqual(fit['low_speed_c_lbf_s_per_in'], -.015, places=7)
        self.assertAlmostEqual(fit['high_speed_c_lbf_s_per_in'], -.003, places=7)
        self.assertAlmostEqual(fit['intercept_lbf'], 80, places=5)

    def test_directions_select_independently_without_changing_samples(self):
        t = np.arange(0, 8, .003)
        v = 12*np.sin(2*np.pi*t)
        speed = abs(v)
        f = 20+np.where(v < 0, -15*speed+12*np.maximum(0, speed-4.8), 7*speed)
        out, _, report = analyze(modern(t, v, f), Settings(skip_s=0, trim_s=0))
        self.assertEqual(report['fv_models']['Compression']['model'], 'two_stage')
        self.assertEqual(report['fv_models']['Rebound']['model'], 'linear')
        self.assertNotIn('average_low_speed_c_lbf_s_per_in', report)
        np.testing.assert_array_equal(out.Analysis_Force_lbf, f)
        np.testing.assert_array_equal(out.Analysis_Velocity_in_s, v)

    def test_average_stage_c_only_when_both_directions_support_knees(self):
        t = np.arange(0, 8, .003)
        v = 12*np.sin(2*np.pi*t)
        speed = abs(v)
        f = 20+np.where(v < 0, -15*speed+12*np.maximum(0, speed-4.8), 10*speed-8*np.maximum(0, speed-6))
        _, _, report = analyze(modern(t, v, f), Settings(skip_s=0, trim_s=0))
        self.assertAlmostEqual(report['average_low_speed_c_lbf_s_per_in'], 12.5, places=5)
        self.assertAlmostEqual(report['average_high_speed_c_lbf_s_per_in'], 2.5, places=5)


class PhysicsTests(unittest.TestCase):
    def test_explicit_modern_motion_recalculation_keeps_recorded_data(self):
        t = np.arange(0, 8, .003)
        theta = -1.5*t
        counts = theta*8000*20/(2*np.pi)
        kin = pin_kinematics(theta, -1.5, 2, 28, 0)
        force = 19+7*kin["velocity"]
        df = modern(t, np.full(len(t), 123), force)
        df['Enc_Raw'] = counts
        settings = Settings(motion="recompute", encoder_cpr=8000,
                            upper_height=28, upper_offset=0, gear_ratio=20, phase_offset_deg=0)
        out, _, report = analyze(df, settings)
        np.testing.assert_allclose(out.Analysis_Velocity_in_s[2:-2], kin["velocity"][2:-2], atol=1e-9)
        np.testing.assert_array_equal(out.Axial_Velocity_in_s, df.Axial_Velocity_in_s)
        # Vertical cell: recorded Force_lbf is F*cos(beta); analysis force is axial.
        np.testing.assert_allclose(out.Analysis_Force_lbf, force/kin["projection_cosine"], rtol=1e-12)
        df.Motion_Valid = 0
        _, _, invalid_report = analyze(df, settings)
        self.assertEqual(invalid_report['valid_fv_samples'], 0)

    def test_invalid_option_values_rejected(self):
        for bad in (dict(motion="guess"), dict(gas_offset="mean"), dict(cell_axis="tilted"),
                    dict(upper_height=1.5), dict(gear_ratio=0), dict(lever_ratio=-1)):
            with self.assertRaises(ValueError, msg=str(bad)):
                Settings(**bad).validate()

    def test_branch_fits_recover_c_and_preload_without_changing_force(self):
        t = np.arange(0, 8, .003)
        v = 3*np.sin(2*np.pi*t)
        f = 20+np.where(v < 0, 8*v, 5*v)
        out, _, report = analyze(modern(t, v, f), Settings(skip_s=0, trim_s=0))
        for branch, c in (("Compression", 8), ("Rebound", 5)):
            fit = report['linear_fits'][branch]
            self.assertAlmostEqual(fit['c_lbf_s_per_in'], c, places=10)
            self.assertAlmostEqual(fit['intercept_lbf'], 20, places=10)
            self.assertAlmostEqual(fit['r_squared_medians'], 1, places=10)
        self.assertAlmostEqual(report['average_c_lbf_s_per_in'], 6.5, places=10)
        np.testing.assert_array_equal(out.Analysis_Force_lbf, f)

    def test_constant_zero_changes_intercept_not_c(self):
        t = np.arange(0, 8, .003)
        v = 3*np.sin(2*np.pi*t)
        f = 20+np.where(v < 0, 8*v, 5*v)
        _, _, report = analyze(modern(t, v, f), Settings(force_zero_lbf=20))
        self.assertAlmostEqual(report['average_c_lbf_s_per_in'], 6.5, places=10)
        for fit in report['linear_fits'].values():
            self.assertAlmostEqual(fit['intercept_lbf'], 0, places=10)

    def test_negative_c_polarity_remains_visible(self):
        t = np.arange(0, 8, .003)
        v = 3*np.sin(2*np.pi*t)
        _, _, report = analyze(modern(t, v, -5*v), Settings())
        self.assertAlmostEqual(report['average_c_lbf_s_per_in'], -5, places=10)

    def test_fit_requires_speed_range_and_enough_bins(self):
        bins = pd.DataFrame(dict(Branch=['Rebound']*3, Speed_in_s=[1, 1, 1], Force_median_lbf=[1, 2, 3]))
        self.assertEqual(fit_fv_lines(bins), {})
        bins.Speed_in_s = [1, 2, 3]
        bins.Force_median_lbf = [4, 4, 4]
        fit = fit_fv_lines(bins)['Rebound']
        self.assertEqual(fit['c_lbf_s_per_in'], 0)
        self.assertIsNone(fit['r_squared_medians'])
        self.assertEqual(fit_fv_lines(bins.iloc[:2]), {})

    def test_measured_force_and_real_hysteresis_unchanged(self):
        t = np.arange(0, 8, .003)
        v = 7*np.sin(2*np.pi*2*t)
        # Asymmetric damping, preload, and real acceleration-dependent force.
        f = 30 + np.where(v > 0, 12*v, 5*v) + 20*np.cos(2*np.pi*2*t)
        out, _, _ = analyze(modern(t, v, f), Settings(skip_s=0, trim_s=0))
        np.testing.assert_array_equal(out.Analysis_Force_lbf, f)
        np.testing.assert_array_equal(out.Analysis_Velocity_in_s, v)

    def test_zero_is_a_valid_reading(self):
        df = modern(np.arange(10)*.01, np.ones(10), np.zeros(10))
        out, _, report = analyze(df, Settings(skip_s=0, trim_s=0))
        self.assertEqual(report['valid_fv_samples'], 10)
        self.assertTrue((out.Analysis_Force_lbf == 0).all())

    def test_wrong_branch_force_sign_is_not_rectified(self):
        bins = bin_fv(np.r_[-np.ones(20), np.ones(20)], np.r_[np.ones(20)*30, -np.ones(20)*7])
        self.assertEqual(bins.loc[bins.Branch == 'Compression', 'Force_median_lbf'].iloc[0], 30)
        self.assertEqual(bins.loc[bins.Branch == 'Rebound', 'Force_median_lbf'].iloc[0], -7)
        self.assertEqual(bins.Count.sum(), 40)

    def test_geometry_derivative_independently(self):
        theta = np.linspace(-7, 9, 4000)
        epsilon = 1e-5
        for offset in (-5, 0, 4):
            for omega in (-4, 0, 3):
                def distance(q):
                    return np.hypot(offset-2*np.sin(q), 23-2*np.cos(q))
                expected = (distance(theta+epsilon)-distance(theta-epsilon))/(2*epsilon)*omega
                _, actual = pin_geometry(theta, omega, 2, 23, offset)
                np.testing.assert_allclose(actual, expected, atol=2e-8)

    def test_motor_ratio_and_reverse_counts(self):
        t = np.arange(0, 5, .003)
        for omega in (-2.5, 2.5):
            theta = omega*t + .7
            counts = omega*t*8192*20/(2*np.pi)
            df = pd.DataFrame(dict(Elapsed_ms=t*1000, Enc_Raw=counts, ADC_Raw=np.ones(len(t)), Force_lbf=np.ones(len(t)), RPM=np.full(len(t), 99999)))
            out, _, _ = analyze(df, Settings(upper_height=22, upper_offset=3, gear_ratio=20, phase_offset_deg=np.rad2deg(.7), skip_s=0, trim_s=0))
            def distance(q):
                return np.hypot(3-2*np.sin(q), 22-2*np.cos(q))
            expected = np.gradient(distance(theta), t, edge_order=2)
            # Millisecond timestamps use a ~40 ms centred slope; ends are NaN.
            np.testing.assert_allclose(out.Analysis_Velocity_in_s[7:-7], expected[7:-7], atol=.0001)

    def test_legacy_requires_calibration(self):
        df = pd.DataFrame(dict(Elapsed_ms=np.arange(10)*10, Enc_Raw=np.arange(10), Force_lbf=np.ones(10), ADC_Raw=np.ones(10)))
        out, _, report = analyze(df, Settings(skip_s=0, trim_s=0))
        self.assertEqual(report['valid_fv_samples'], 0)
        np.testing.assert_array_equal(out.Analysis_Force_lbf, df.Force_lbf)

    def test_modern_invalid_motion_never_falls_back(self):
        df = modern(np.arange(10)*.01, np.ones(10), np.ones(10))
        df.Motion_Valid = 0
        _, _, report = analyze(df, Settings(upper_height=22, upper_offset=0, gear_ratio=20, phase_offset_deg=0))
        self.assertEqual(report['valid_fv_samples'], 0)

    def test_rails_invalid_duplicates_retained(self):
        df = modern(np.array([0, .01, .01, .02, .03]), np.ones(5), np.arange(5))
        df.loc[3, 'ADC_Raw'] = 8388607
        out, _, report = analyze(df, Settings(skip_s=0, trim_s=0))
        self.assertEqual(len(out), 5)
        self.assertEqual(report['valid_fv_samples'], 3)
        self.assertTrue(np.isnan(out.Analysis_Force_lbf.iloc[3]))

    def test_microsecond_wrap(self):
        df = pd.DataFrame(dict(Sample_Time_us=[2**32-2000, 2**32-1000, 0, 1000]))
        t, _ = sample_times(df)
        np.testing.assert_allclose(t, [0, .001, .002, .003])

    def test_sequence_gaps_counted(self):
        df = modern(np.arange(5)*.01, np.ones(5), np.ones(5))
        df.ADC_Sequence = [20, 21, 24, 24, 25]
        _, _, report = analyze(df, Settings(skip_s=0, trim_s=0))
        self.assertEqual(report['missing_adc_conversions_between_rows'], 2)
        self.assertEqual(report['valid_fv_samples'], 4)

    def test_explicit_delay_no_edge_padding(self):
        t = np.arange(0, 2, .01)
        df = modern(t, np.ones(len(t)), t-.05)
        out, _, _ = analyze(df, Settings(force_delay_ms=50, skip_s=0, trim_s=0))
        np.testing.assert_allclose(out.Analysis_Force_lbf[:-6], t[:-6], atol=1e-12)
        self.assertTrue(np.isnan(out.Analysis_Force_lbf.iloc[-1]))

    def test_gap_is_not_interpolated(self):
        t = np.r_[np.arange(0, 1, .01), np.arange(2, 3, .01)]
        f = np.r_[np.zeros(100), np.ones(100)*100]
        filtered = lowpass_at_times(t, f, 20, 5)
        np.testing.assert_allclose(filtered[:100][np.isfinite(filtered[:100])], 0, atol=1e-8)
        np.testing.assert_allclose(filtered[100:][np.isfinite(filtered[100:])], 100, atol=1e-8)

    def test_empty_requested_window_stays_empty(self):
        df = modern(np.arange(10)*.01, np.ones(10), np.ones(10))
        _, _, report = analyze(df, Settings())
        self.assertEqual(report['valid_fv_samples'], 0)

    def test_capture_partial_lines_and_timeouts(self):
        import serial
        chunks = iter([b'CSV DATA ST', b'', b'ART\r\nTime_ms,Elapsed_ms,ADC_Raw,Force_lbf\r\n',
                       b'100,0,123,0.', b'', b'0\r\n101,1,124,-2.0\r\nCSV DATA END\r\n'])
        class FakeSerial:
            in_waiting = 0
            def __enter__(self): return self
            def __exit__(self, *args): pass
            def read(self, n): return next(chunks)
            def write(self, data): raise AssertionError('No hardware commands allowed')
        folder = Path(__file__).resolve().parent / 'review' / 'capture_test'
        folder.mkdir(parents=True, exist_ok=True)
        with patch.object(serial, 'Serial', return_value=FakeSerial()), patch('sys.stdin', io.StringIO('')):
            filename = capture_test('FAKE', output_dir=folder, live=False)
            text = Path(filename).read_text()
            self.assertEqual(text, 'Time_ms,Elapsed_ms,ADC_Raw,Force_lbf\n100,0,123,0.0\n101,1,124,-2.0\n')
            self.assertTrue(sidecar_path(filename).exists())
            Path(filename).unlink()
            sidecar_path(filename).unlink()

    def test_capture_saves_firmware_model_lines(self):
        import serial
        chunks = iter([b'[MODEL] r=2.000 in, h=19.500 in (d/r=9.75), offset=0.000 in, lever=1.0000.\r\n',
                       b'CSV DATA START\r\nTime_ms,Elapsed_ms,ADC_Raw,Force_lbf\r\n',
                       b'[MODEL] Vertical cell: Force_Corrected_lbf = lever*Force_lbf/cos(shock angle).\r\n',
                       b'100,0,123,0.0\r\nCSV DATA END\r\n'])
        class FakeSerial:
            in_waiting = 0
            def __enter__(self): return self
            def __exit__(self, *args): pass
            def read(self, n): return next(chunks)
            def write(self, data): raise AssertionError('No hardware commands allowed')
        folder = Path(__file__).resolve().parent / 'review' / 'capture_test'
        folder.mkdir(parents=True, exist_ok=True)
        with patch.object(serial, 'Serial', return_value=FakeSerial()), patch('sys.stdin', io.StringIO('')):
            filename = capture_test('FAKE', output_dir=folder, live=False)
        data = json.loads(sidecar_path(filename).read_text())
        self.assertEqual(data['model'], dict(crank_radius=2.0, upper_height=19.5, upper_offset=0.0,
                                             lever_ratio=1.0, cell_axis='vertical'))
        Path(filename).unlink()
        sidecar_path(filename).unlink()


R, H = 2.0, 19.5
TRUE_N = 8192*19.5   # counts per crank revolution on the real rig


def firmware_frame(t, omega, axial_force, phase0=0.0, fw_height=H, fw_counts=TRUE_N,
                   fw_axis="vertical", true_counts=TRUE_N, vfd_hz=10.0):
    """CSV rows as the firmware would log them for a known true motion.

    fw_* describe the model the firmware assumed (old files: h=28, 163840
    counts/rev, inline cell). The physical rig always has r=2, h=19.5, a
    vertical cell, and true_counts counts per crank revolution.
    """
    n = len(t)
    counts = np.round(omega*t*true_counts/(2*np.pi))           # Enc_Raw, zero at theta=phase0
    theta = counts*2*np.pi/true_counts+phase0                   # true crank angle
    true = pin_kinematics(theta, omega, R, H, 0)
    cell = axial_force*true["projection_cosine"]                # vertical S-cell reading
    rpm = omega*true_counts/(2*np.pi)/8192*60                  # motor rpm, correct encoder
    theta_fw = np.mod(counts*2*np.pi/fw_counts+phase0, 2*np.pi)
    omega_fw = rpm/(fw_counts/8192)*2*np.pi/60
    fw = pin_kinematics(theta_fw, omega_fw, R, fw_height, 0)
    cosine = fw["projection_cosine"] if fw_axis == "vertical" else np.ones(n)
    return pd.DataFrame(dict(
        Time_ms=t*1000, Elapsed_ms=t*1000, Enc_Raw=counts, RPM=rpm, ADC_Raw=np.full(n, 1234),
        Force_lbf=cell, Force_Corrected_lbf=cell/cosine, VFD_Freq_Setting=np.full(n, vfd_hz*10),
        Crank_Phase_rad=theta_fw, Shock_Angle_deg=np.degrees(fw["shock_angle"]),
        Eye_Distance_in=fw["eye_distance"], Extension_From_Zero_in=fw["extension"],
        Axial_Velocity_in_s=fw["velocity"], Projection_Cosine=cosine, Motion_Valid=np.ones(n),
        Axial_Force_Valid=np.ones(n), Sample_Time_us=t*1e6, ADC_Sequence=np.arange(n))), true


class RigModelTests(unittest.TestCase):
    """Guide Section 7.9: synthetic checks of the exact pivoting-link pipeline."""
    t = np.arange(0, 30, 1/327.)
    omega = -1.6   # ~10 Hz VFD, counts decreasing like the October logs

    def test_peak_velocity_phase(self):
        theta = np.linspace(0, 2*np.pi, 2_000_001)
        v = pin_kinematics(theta, 1.0, R, H, 0)["velocity"]
        self.assertAlmostEqual(np.degrees(theta[np.argmax(v)]), np.degrees(np.arccos(R/H)), delta=.1)
        self.assertAlmostEqual(v.max(), R, places=9)          # peak |v| = r*omega exactly
        cosine = pin_kinematics(theta, 1.0, R, H, 0)["projection_cosine"]
        self.assertAlmostEqual(cosine.min(), np.sqrt(1-(R/H)**2), places=9)

    def test_linear_damper_recovered_without_loop(self):
        c, gas = 12.0, 25.0
        theta = self.omega*self.t
        force = gas+c*pin_kinematics(theta, self.omega, R, H, 0)["velocity"]
        df, true = firmware_frame(self.t, self.omega, force)
        out, _, report = analyze(df, Settings(fit_mode="linear"))
        for fit in report["linear_fits"].values():
            self.assertAlmostEqual(fit["c_lbf_s_per_in"], c, delta=.02*c)
            self.assertAlmostEqual(fit["intercept_lbf"], gas, delta=.3)
        used = out.Analysis_Used_FV.to_numpy() == 1
        width = low_speed_loop_width(out.Analysis_Time_s.to_numpy(), out.Analysis_Velocity_in_s.to_numpy(),
                                     out.Analysis_Force_lbf.to_numpy(), used)
        self.assertLess(width, .02*c*R*abs(self.omega))

    def test_sinusoidal_velocity_opens_a_fake_loop(self):
        theta = self.omega*self.t
        exact = pin_kinematics(theta, self.omega, R, H, 0)["velocity"]
        sinusoid = R*self.omega*np.sin(theta)
        force = 12*exact
        mask = np.ones(len(self.t), bool)
        fake = low_speed_loop_width(self.t, sinusoid, force, mask)
        self.assertGreater(fake, .5)
        self.assertLess(low_speed_loop_width(self.t, exact, force, mask), .02*fake)

    def test_old_firmware_model_is_recomputed(self):
        """October logs: firmware assumed h=28, 20:1 and an inline cell."""
        c_reb, c_comp = 16.0, 8.0
        theta = self.omega*self.t
        v = pin_kinematics(theta, self.omega, R, H, 0)["velocity"]
        force = 10+np.where(v > 0, c_reb*v, c_comp*v)
        df, true = firmware_frame(self.t, self.omega, force, fw_height=28, fw_counts=163840, fw_axis="inline")
        model = logged_model(df)
        self.assertAlmostEqual(model["upper_height"], 28, places=3)
        self.assertAlmostEqual(model["crank_radius"], 2, places=4)
        self.assertAlmostEqual(model["counts_per_crank_rev"], 163840, delta=1)
        self.assertEqual(model["cell_axis"], "inline")
        self.assertEqual(model["encoder_direction"], 1)
        out, _, report = analyze(df, Settings(fit_mode="linear"))
        self.assertTrue(report["motion_source"].startswith("Recomputed"))
        ok = np.isfinite(out.Analysis_Velocity_in_s.to_numpy())
        np.testing.assert_allclose(out.Analysis_Velocity_in_s[ok], true["velocity"][ok], atol=.02)
        np.testing.assert_allclose(out.Analysis_Force_lbf, force, rtol=1e-12)
        self.assertAlmostEqual(report["linear_fits"]["Rebound"]["c_lbf_s_per_in"], c_reb, delta=.2)
        self.assertAlmostEqual(report["linear_fits"]["Compression"]["c_lbf_s_per_in"], c_comp, delta=.2)
        # Firmware columns as logged would give badly wrong velocity late in the run.
        drift = np.nanmax(np.abs(df.Axial_Velocity_in_s-true["velocity"]))
        self.assertGreater(drift, .5)
        cpr = report["counts_per_rev_check"]
        self.assertAlmostEqual(cpr["counts_per_crank_rev"], TRUE_N, delta=.0005*TRUE_N)

    def test_matching_firmware_model_uses_firmware_columns(self):
        theta = self.omega*self.t
        force = 12*pin_kinematics(theta, self.omega, R, H, 0)["velocity"]
        df, _ = firmware_frame(self.t, self.omega, force)
        out, _, report = analyze(df, Settings())
        self.assertTrue(report["motion_source"].startswith("Firmware motion columns (file model matches"))
        np.testing.assert_array_equal(out.Analysis_Velocity_in_s, df.Axial_Velocity_in_s)
        statuses = {row["check"]: row["status"] for row in report["validation"]}
        for check in ("extension span per revolution (in)", "peak |v| / (r|omega|)",
                      "theta at max v/(r omega) (deg)", "projection cosine min", "|shock angle| max (deg)",
                      "motor rpm per VFD Hz", "counts per crank rev from force period"):
            self.assertEqual(statuses[check], "pass", check)

    def test_counts_per_rev_from_force_period(self):
        theta = self.omega*self.t
        force = 30*np.sin(theta)+8*np.abs(np.sin(theta))
        counts = theta*TRUE_N/(2*np.pi)
        estimate = estimate_counts_per_rev(counts, force, 163840)
        self.assertAlmostEqual(estimate["counts_per_crank_rev"], TRUE_N, delta=.0003*TRUE_N)
        self.assertLess(estimate["relative_difference"], -.02)

    def test_reversal_offset_unbiased_for_asymmetric_damper(self):
        gas = 25.0
        theta = self.omega*self.t
        v = pin_kinematics(theta, self.omega, R, H, 0)["velocity"]
        damping = np.where(v > 0, 2*6.0*v, 6.0*v)   # c_reb = 2 c_comp
        force = gas+damping
        offset = reversal_offset(theta, force, np.ones(len(self.t), bool))
        self.assertAlmostEqual(offset["offset_lbf"], gas, delta=.1)
        # The cycle mean would wrongly absorb (c_reb-c_comp)/2*mean|v| = 3*(2/pi)*r|omega|.
        whole = np.abs(theta) < 7*2*np.pi
        cycle_bias = force[whole].mean()-gas
        self.assertAlmostEqual(cycle_bias, 3*2/np.pi*R*abs(self.omega), delta=.15)
        self.assertGreater(abs(cycle_bias), 5*abs(offset["offset_lbf"]-gas))

    def test_reversal_offset_option_applied_only_on_request(self):
        theta = self.omega*self.t
        force = 25+10*pin_kinematics(theta, self.omega, R, H, 0)["velocity"]
        df, _ = firmware_frame(self.t, self.omega, force)
        out, _, report = analyze(df, Settings())
        np.testing.assert_allclose(out.Analysis_Force_lbf, force, rtol=1e-12)
        self.assertAlmostEqual(report["reversal_offset"]["offset_lbf"], 25, delta=.1)
        out, _, _ = analyze(df, Settings(gas_offset="reversal"))
        self.assertAlmostEqual(np.nanmedian(out.Analysis_Force_lbf-(force-25)), 0, delta=.1)

    def test_force_delay_removes_loop(self):
        theta = self.omega*4*self.t
        v = pin_kinematics(theta, self.omega*4, R, H, 0)["velocity"]
        force = 10*v
        late = np.interp(self.t-.0045, self.t, force)          # cell output 4.5 ms late
        df, _ = firmware_frame(self.t, self.omega*4, late/1.0, vfd_hz=30)
        widths = []
        for delay in (0, 4.5):
            out, _, _ = analyze(df, Settings(force_delay_ms=delay))
            used = out.Analysis_Used_FV.to_numpy() == 1
            widths.append(low_speed_loop_width(out.Analysis_Time_s.to_numpy(), out.Analysis_Velocity_in_s.to_numpy(),
                                               out.Analysis_Force_lbf.to_numpy(), used))
        self.assertGreater(widths[0], 5*widths[1])

    def test_lag_estimator_separates_zero_error_and_gas_stiffness(self):
        theta = self.omega*self.t
        kin = pin_kinematics(theta, self.omega, R, H, 0)
        v = kin["velocity"]
        speed = np.abs(v)
        damping = np.where(v > 0, 36*np.minimum(speed, 1.8)+16*np.maximum(speed-1.8, 0),
                           -(20*np.minimum(speed, .7)+3.5*np.maximum(speed-.7, 0)))+3*np.sign(v)
        for stiffness, zero_error in ((0, 0), (2, 0), (2, 3), (7, -4)):
            force = 5+damping+stiffness*kin["extension"]
            lag = force_velocity_lag(theta-np.radians(zero_error), np.full(len(theta), self.omega), force, Settings())
            self.assertAlmostEqual(lag["suggested_phase_correction_deg"], zero_error, delta=.15)
            self.assertAlmostEqual(lag["position_stiffness_lbf_per_in"], stiffness, delta=.1)

    def test_stiffness_option_removes_position_force(self):
        # Blown-shock-like run (Oct 24 log): damping plus a 10.5 lbf/in gas spring.
        theta = self.omega*self.t
        kin = pin_kinematics(theta, self.omega, R, H, 0)
        v = kin["velocity"]
        speed = np.abs(v)
        damping = np.where(v > 0, 36*np.minimum(speed, 1.8)+16*np.maximum(speed-1.8, 0),
                           -(20*np.minimum(speed, .7)+3.5*np.maximum(speed-.7, 0)))+3*np.sign(v)
        force = -14+damping+10.5*kin["extension"]
        df, _ = firmware_frame(self.t, self.omega, force)
        out, _, _ = analyze(df, Settings())
        np.testing.assert_allclose(out.Analysis_Force_lbf, force, rtol=1e-12)   # default unchanged
        out, _, _ = analyze(df, Settings(gas_offset="stiffness"))
        used = out.Analysis_Used_FV.to_numpy() == 1
        expected = -14+damping+10.5*R
        self.assertLess(np.abs(out.Analysis_Force_lbf.to_numpy()[used]-expected[used]).max(), .5)
        # A linear damper cannot separate stiffness from lag: force must be left alone.
        df, _ = firmware_frame(self.t, self.omega, -14+11*v+10.5*kin["extension"])
        out, _, report = analyze(df, Settings(gas_offset="stiffness"))
        np.testing.assert_allclose(out.Analysis_Force_lbf, -14+11*v+10.5*kin["extension"], rtol=1e-12)
        self.assertTrue(any("could not be separated" in w for w in report["warnings"]))

    def test_phase_correction_recovers_true_velocity(self):
        theta_true = self.omega*self.t+np.radians(4)              # zero set 4 deg late
        df, true = firmware_frame(self.t, self.omega, np.ones(len(self.t)), phase0=np.radians(4))
        df["Crank_Phase_rad"] = np.mod(df.Crank_Phase_rad-np.radians(4), 2*np.pi)
        out, _, _ = analyze(df, Settings(phase_correction_deg=4))
        ok = np.isfinite(out.Analysis_Velocity_in_s.to_numpy())
        expected = pin_kinematics(theta_true, self.omega, R, H, 0)["velocity"]
        np.testing.assert_allclose(out.Analysis_Velocity_in_s[ok], expected[ok], atol=.02)

    def test_declared_geometry_mismatch_refused(self):
        lines = ["[MODEL] r=2.000 in, h=21.500 in (d/r=10.75), offset=0.000 in, lever=1.0000.",
                 "[MODEL] Vertical cell: Force_Corrected_lbf = lever*Force_lbf/cos(shock angle).",
                 "[MODEL] Motor encoder: 8192 CPR; 20:1 motor/crank ratio."]
        declared = parse_firmware_lines(lines)
        self.assertEqual(declared, dict(crank_radius=2.0, upper_height=21.5, upper_offset=0.0, lever_ratio=1.0,
                                        cell_axis="vertical", encoder_cpr=8192, gear_ratio=20.0))
        df = modern(np.arange(0, 2, .003), np.ones(667), np.ones(667))
        with self.assertRaises(ValueError):
            analyze(df, Settings(), dict(model=declared))
        analyze(df, Settings(upper_height=21.5), dict(model=declared))
        analyze(df, Settings(allow_model_mismatch=True), dict(model=declared))

    def test_force_rescaled_to_lcm103b_1k(self):
        """Firmware assumed 1000 lbf at 2 mV/V; the cell is 1000 kgf at 3 mV/V."""
        theta = self.omega*self.t
        true_force = 40+30*pin_kinematics(theta, self.omega, R, H, 0)["velocity"]
        df, true = firmware_frame(self.t, self.omega, true_force)
        cell_true = df.Force_lbf.to_numpy()                    # vertical cell reading, true lbf
        counts_per_lbf = 1/(2204.62262/(3e-3*128*2**23))
        tare = 5000
        df["ADC_Raw"] = np.round(cell_true*counts_per_lbf)+tare
        df["Force_lbf"] = (df.ADC_Raw-tare)*0.0004657            # what the old firmware logged
        df["Force_Corrected_lbf"] = df.Force_lbf/df.Projection_Cosine
        out, _, report = analyze(df, Settings())
        self.assertAlmostEqual(report["load_scale"]["gain"], 1.46963, places=4)
        np.testing.assert_allclose(out.Analysis_Force_lbf, true_force, atol=.002)
        out, _, report = analyze(df, Settings(cell_capacity_lbf=1000, cell_sensitivity_mv_v=2.0))
        self.assertAlmostEqual(report["load_scale"]["gain"], 1.0, delta=2e-4)

    def test_overspeed_motor_flags_wrong_encoder_scale(self):
        theta = self.omega*self.t
        force = 12*pin_kinematics(theta, self.omega, R, H, 0)["velocity"]
        df, _ = firmware_frame(self.t, self.omega, force, vfd_hz=8.0)   # 15.6 crank rpm at 8 Hz: impossible
        _, _, report = analyze(df, Settings())
        statuses = {row["check"]: row["status"] for row in report["validation"]}
        self.assertEqual(statuses["motor rpm per VFD Hz"], "warn")


if __name__ == '__main__':
    unittest.main()


class DynoDefaultsTests(unittest.TestCase):
    """Production defaults: gas compensation, slowing half, per-stroke medians."""
    t = np.arange(0, 30, 1/327.)
    omega = -1.6

    def rig_run(self, dead_zone_in_s=0.6):
        theta = self.omega*self.t
        kin = pin_kinematics(theta, self.omega, R, H, 0)
        v, speed = kin["velocity"], np.abs(kin["velocity"])
        damping = np.where(v > 0, 30*np.minimum(speed, 1.5)+15*np.maximum(speed-1.5, 0),
                           -(9*np.minimum(speed, 1.0)+4*np.maximum(speed-1.0, 0)))
        # Free play / cavitation: no damping force just after each reversal.
        half = stroke_half(theta, np.full(len(theta), self.omega), v, self.t, DefaultSettings())
        damping = np.where((half == 1) & (speed < dead_zone_in_s), 0, damping)
        force = 25+8*kin["extension"]+damping          # static gas force + gas spring
        return firmware_frame(self.t, self.omega, force)[0], damping, v

    def test_defaults_give_pro_style_curve_through_origin(self):
        df, _, _ = self.rig_run()
        _, bins, report = analyze(df, DefaultSettings())
        rebound = report["fv_models"]["Rebound"]
        self.assertEqual(rebound["model"], "two_stage")
        self.assertAlmostEqual(rebound["knee_speed_in_s"], 1.5, delta=.1)
        self.assertAlmostEqual(rebound["low_speed_c_lbf_s_per_in"], 30, delta=1.5)
        self.assertAlmostEqual(rebound["high_speed_c_lbf_s_per_in"], 15, delta=1.5)
        self.assertLess(abs(rebound["intercept_lbf"]), 2)     # starts near zero after gas compensation
        half = bins[bins.Branch == "Compression"]
        expected = -(9*np.minimum(half.Speed_in_s, 1.0)+4*np.maximum(half.Speed_in_s-1.0, 0))
        self.assertLess(np.abs(half.Force_median_lbf-expected).max(), 2)

    def test_slowing_half_excludes_reversal_dead_zone(self):
        df, _, _ = self.rig_run()
        _, decel, _ = analyze(df, DefaultSettings())
        _, both, _ = analyze(df, DefaultSettings(fv_half="both"))
        # True force at 0.3-0.55 in/s is 9-16 lbf; the dead zone reads ~0 there.
        low = lambda b: b[(b.Branch == "Rebound") & b.Speed_in_s.between(.3, .55)].Force_p10_lbf.min()
        self.assertGreater(low(decel), 8)          # no flat zero-force band
        self.assertLess(low(both), 3)              # the whole loop includes the dead zone

    def test_strokes_count_once_per_bin(self):
        # Stroke 0 has 9x more samples in the bin than stroke 1; the result must be their middle.
        v = np.r_[np.full(90, 1.0), np.full(10, 1.0)]
        f = np.r_[np.full(90, 100.), np.full(10, 200.)]
        bins = bin_fv(v, f, num_bins=1, min_count=3, stroke=np.r_[np.zeros(90), np.ones(10)])
        self.assertAlmostEqual(bins.Force_median_lbf.iloc[0], 150)
        self.assertAlmostEqual(bin_fv(v, f, num_bins=1, min_count=3).Force_median_lbf.iloc[0], 100)

    def test_peak_velocity_points_and_fade(self):
        t = np.arange(0, 10, .003)
        v = 4*np.sin(2*np.pi*t)
        fade = 1-.03*t                                   # force falls 30% over the run
        points = peak_velocity_points(t, v, 10*v*fade, np.ones(len(t), bool))
        self.assertEqual(points["Rebound"]["strokes"], 10)
        self.assertAlmostEqual(points["Rebound"]["peak_speed_in_s"], 4, delta=.01)
        self.assertGreater(points["Rebound"]["first_stroke_force_lbf"], points["Rebound"]["last_stroke_force_lbf"]+8)
        self.assertLess(points["Compression"]["force_lbf"], -30)

    def test_legacy_crank_zero_estimated_from_force(self):
        theta = self.omega*self.t
        kin = pin_kinematics(theta+np.radians(137), self.omega, R, H, 0)
        v, speed = kin["velocity"], np.abs(kin["velocity"])
        damping = np.where(v > 0, 30*np.minimum(speed, 1.5)+15*np.maximum(speed-1.5, 0),
                           -(9*np.minimum(speed, 1.0)+4*np.maximum(speed-1.0, 0)))
        df, _ = firmware_frame(self.t, self.omega, 20+5*kin["extension"]+damping, phase0=np.radians(137))
        legacy = df[["Time_ms", "Elapsed_ms", "Enc_Raw", "RPM", "ADC_Raw", "Force_lbf", "VFD_Freq_Setting"]].copy()
        legacy["Force_Corrected_lbf"] = legacy.Force_lbf
        _, _, report = analyze(legacy, DefaultSettings())
        self.assertEqual(report["valid_fv_samples"], 0)          # no zero: skipped unless asked
        _, _, report = analyze(legacy, DefaultSettings(estimate_phase=True))
        estimated = float(report["motion_source"].split("pattern (")[1].split(" deg")[0])
        self.assertLess(abs((estimated-137+180) % 360-180), 2)
        self.assertAlmostEqual(report["fv_models"]["Rebound"]["low_speed_c_lbf_s_per_in"], 30, delta=2)
