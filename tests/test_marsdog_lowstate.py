"""Boundary and timing tests for the real sensor path; no ROS required."""
import ctypes
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "integration"))
from marsdog_lowstate import Aligner, LowState, RestartRequired, RosTimeMapper, interpolate


def frame(t=10., sequence=1, asynchronous=False):
    state = LowState()
    state.session_id, state.sample_sequence, state.snapshot_mono_s = 17, sequence, t
    state.imu_flags = 7
    for i in range(14):
        stamp = t - (i % 3)*.002 if asynchronous else t
        state.q_rad[i], state.dq_rad_s[i], state.tau_driver_nm[i] = i+stamp, 1., 2.*stamp
        state.feedback_mono_s[i], state.feedback_seq[i], state.joint_flags[i] = stamp, sequence, 1
    for i in range(3):
        state.imu_mono_s[i], state.imu_seq[i] = t - i*.002 if asynchronous else t, sequence
    state.acc_m_s2[:] = [state.imu_mono_s[0], 0., 9.81]
    state.gyro_rad_s[:] = [0., 0., 1.]
    angle = state.imu_mono_s[2]
    state.orientation_wxyz[:] = [math.cos(angle/2), 0., 0., math.sin(angle/2)]
    return state


class AlignmentTests(unittest.TestCase):
    def test_synchronous_packet_preserves_all_fourteen_joints(self):
        result = Aligner().add(frame())
        self.assertEqual(result.position, list(range(10, 24)))
        self.assertEqual(result.effort, [20.]*14)
        self.assertEqual(result.acceleration, [10., 0., 9.81])

    def test_asynchronous_signals_are_interpolated_to_common_time(self):
        aligner = Aligner()
        self.assertIsNone(aligner.add(frame(asynchronous=True)))
        result = aligner.add(frame(10.01, 2, True))
        self.assertAlmostEqual(result.source_time, 10.006)
        for i, position in enumerate(result.position):
            self.assertAlmostEqual(position, i+result.source_time)
        self.assertAlmostEqual(result.acceleration[0], result.source_time)
        self.assertAlmostEqual(result.orientation_wxyz[0], math.cos(result.source_time/2))

    def test_quaternion_shortest_arc_across_sign_flip(self):
        q = [math.cos(.2), 0., 0., math.sin(.2)]
        self.assertEqual(interpolate(q, [-v for v in q], .5, True), q)

    def test_reject_invalid_and_stale_samples(self):
        changes = [lambda s: setattr(s, "imu_flags", 3),
                   lambda s: s.joint_flags.__setitem__(13, 0),
                   lambda s: s.q_rad.__setitem__(2, float('nan')),
                   lambda s: s.feedback_mono_s.__setitem__(4, 9.),
                   lambda s: s.imu_mono_s.__setitem__(0, 11.),
                   lambda s: s.orientation_wxyz.__setitem__(slice(None), [0.]*4)]
        for change in changes:
            with self.subTest(change=change):
                state = frame()
                change(state)
                with self.assertRaises(ValueError):
                    Aligner().add(state)

    def test_fault_only_interpreted_with_status_valid_bit(self):
        state = frame()
        state.fault_code[1] = 5
        self.assertIsNotNone(Aligner().add(state))
        state.joint_flags[1] = 3
        with self.assertRaisesRegex(ValueError, "fault"):
            Aligner().add(state)

    def test_excessive_skew_rejected_even_when_individually_fresh(self):
        state = frame()
        state.imu_mono_s[2] = 9.96
        with self.assertRaisesRegex(ValueError, "skew"):
            Aligner().add(state)

    def test_duplicate_snapshots_do_not_reintegrate(self):
        aligner, state = Aligner(), frame()
        self.assertIsNotNone(aligner.add(state))
        self.assertIsNone(aligner.add(state))

    def test_session_restart_and_clock_reset_require_estimator_restart(self):
        changes = [lambda s: setattr(s, "session_id", 18),
                   lambda s: setattr(s, "snapshot_mono_s", 1.),
                   lambda s: setattr(s, "sample_sequence", 0)]
        for change in changes:
            aligner = Aligner()
            aligner.add(frame())
            state = frame(10.01, 2)
            change(state)
            with self.assertRaises(RestartRequired):
                aligner.add(state)

    def test_long_gap_never_integrated_as_short_interval(self):
        with self.assertRaises(ValueError):
            Aligner(max_gap=.2)
        aligner = Aligner()
        aligner.add(frame())
        with self.assertRaises(RestartRequired):
            aligner.add(frame(10.5, 2))

    def test_unchanged_sensor_sequence_cannot_create_new_measurement(self):
        aligner = Aligner()
        aligner.add(frame())
        state = frame(10.01, 2)
        state.feedback_seq[0] = 1
        self.assertIsNone(aligner.add(state))

    def test_ros_clock_mapping_uses_source_interval_not_arrival_jitter(self):
        mapper = RosTimeMapper()
        epoch = 1_800_000_000_000_000_000
        self.assertEqual(mapper.stamp(1234., 1234.01, epoch), epoch-10_000_000)
        self.assertEqual(mapper.stamp(1234.02, 1234.03, epoch+60_000_000), epoch+10_000_000)

    def test_ctypes_matches_independently_compiled_sdk_header(self):
        bundled_sdk = Path(__file__).resolve().parents[1] / "assets/marsdog_sdk"
        header = Path(os.environ.get("MARSDOG_SDK", bundled_sdk)) / "sdk/include"
        with tempfile.TemporaryDirectory() as directory:
            directory = Path(directory)
            fields = [key for key, _ in LowState._fields_]
            source = '#include <stdio.h>\n#include "marsdog_lowstate.h"\nint main(void) {\n'
            source += 'printf("%zu", sizeof(marsdog_lowstate_v1));\n'
            source += ''.join(f'printf(" %zu", offsetof(marsdog_lowstate_v1, {key}));\n' for key in fields)
            source += 'return 0; }\n'
            (directory/'probe.c').write_text(source)
            subprocess.run(['cc', '-I', str(header), str(directory/'probe.c'), '-o', str(directory/'probe')], check=True)
            actual = list(map(int, subprocess.check_output([str(directory/'probe')]).split()))
            self.assertEqual(actual, [ctypes.sizeof(LowState)] + [getattr(LowState, key).offset for key in fields])


if __name__ == '__main__':
    unittest.main()
