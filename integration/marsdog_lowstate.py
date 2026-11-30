"""Read the delivered LowState V1 C ABI and align asynchronous measurements.

No ROS, simulator, controller, or third-party Python dependency is required.
Timestamps in this module remain in the publisher's monotonic clock domain.
"""
from collections import deque
import ctypes as ct
from dataclasses import dataclass
import math
from pathlib import Path
import platform


class LowState(ct.Structure):
    # Matches sdk/include/marsdog_lowstate.h (natural C alignment, no packing).
    _fields_ = [
        ("session_id", ct.c_uint64), ("sample_sequence", ct.c_uint64),
        ("snapshot_mono_s", ct.c_double),
        *[(name, ct.c_double * 14) for name in
          ("q_rad", "dq_rad_s", "tau_driver_nm", "feedback_mono_s")],
        ("feedback_seq", ct.c_uint64 * 14),
        ("joint_flags", ct.c_uint32 * 14), ("fault_code", ct.c_uint32 * 14),
        ("acc_m_s2", ct.c_double * 3), ("gyro_rad_s", ct.c_double * 3),
        ("orientation_wxyz", ct.c_double * 4), ("imu_mono_s", ct.c_double * 3),
        ("imu_seq", ct.c_uint64 * 3), ("imu_flags", ct.c_uint32),
    ]


class Reader:
    def __init__(self, sdk_path, domain):
        if not 0 <= domain <= 232:
            raise ValueError("dds_domain must be in [0, 232]")
        library = Path(sdk_path).expanduser() / "sdk" / platform.machine() / "lib/libmarsdog_lowstate.so"
        if not library.is_file():
            raise FileNotFoundError(f"SDK library missing: {library}")
        self.lib = ct.CDLL(str(library))
        self.lib.marsdog_lowstate_open.argtypes = [ct.c_uint32, ct.POINTER(ct.c_void_p)]
        self.lib.marsdog_lowstate_open.restype = ct.c_int
        self.lib.marsdog_lowstate_take.argtypes = [ct.c_void_p, ct.POINTER(LowState), ct.c_size_t]
        self.lib.marsdog_lowstate_take.restype = ct.c_int
        self.lib.marsdog_lowstate_close.argtypes = [ct.c_void_p]
        self.lib.marsdog_lowstate_close.restype = None
        self.handle = ct.c_void_p()
        result = self.lib.marsdog_lowstate_open(domain, ct.byref(self.handle))
        if result < 0 or not self.handle:
            raise RuntimeError(f"LowState DDS open failed: {result}")

    def take(self):
        state = LowState()
        result = self.lib.marsdog_lowstate_take(self.handle, ct.byref(state), ct.sizeof(state))
        if result < 0:
            raise RuntimeError(f"LowState DDS take failed: {result}")
        return state if result else None

    def close(self):
        if self.handle:
            self.lib.marsdog_lowstate_close(self.handle)
            self.handle = ct.c_void_p()


class RestartRequired(RuntimeError):
    """A new estimator origin is necessary after a source discontinuity."""


@dataclass
class Aligned:
    source_time: float
    snapshot_time: float
    position: list
    velocity: list
    effort: list
    acceleration: list
    angular_velocity: list
    orientation_wxyz: list


def interpolate(a, b, fraction, quaternion=False):
    if quaternion:
        # SLERP: q and -q describe the same orientation.
        dot = sum(x*y for x, y in zip(a, b))
        if dot < 0:
            b, dot = [-v for v in b], -dot
        dot = min(1., dot)
        if dot < .9995:
            angle = math.acos(dot)
            left = math.sin((1-fraction)*angle) / math.sin(angle)
            right = math.sin(fraction*angle) / math.sin(angle)
            result = [left*x + right*y for x, y in zip(a, b)]
        else:
            result = [(1-fraction)*x + fraction*y for x, y in zip(a, b)]
        norm = math.sqrt(sum(v*v for v in result))
        return [v/norm for v in result]
    return [(1-fraction)*x + fraction*y for x, y in zip(a, b)]


class Aligner:
    def __init__(self, max_age=.05, max_skew=.03, max_gap=.1):
        if not all(math.isfinite(v) and v > 0 for v in (max_age, max_skew, max_gap)):
            raise ValueError("Age, skew and gap limits must be finite and positive")
        if max_gap > .1:
            raise ValueError("max_gap cannot exceed CAPO's 100 ms interval limit")
        self.max_age, self.max_skew, self.max_gap = max_age, max_skew, max_gap
        self.buffers = [deque(maxlen=256) for _ in range(17)]
        self.session = self.sequence = self.snapshot = self.last_output = None

    def add(self, state):
        if self.session is not None and state.session_id != self.session:
            raise RestartRequired("DDS session changed; restart the complete CAPO launch")
        if not math.isfinite(state.snapshot_mono_s) or state.snapshot_mono_s <= 0:
            raise ValueError("Invalid snapshot time")
        if self.sequence is not None:
            if state.sample_sequence < self.sequence or state.snapshot_mono_s < self.snapshot:
                raise RestartRequired("DDS sequence/time moved backwards; restart CAPO")
            if state.sample_sequence == self.sequence:
                return None
        self.session, self.sequence, self.snapshot = state.session_id, state.sample_sequence, state.snapshot_mono_s
        if state.imu_flags & 7 != 7:
            raise ValueError("IMU acceleration, gyro or orientation invalid")
        for index, flags in enumerate(state.joint_flags):
            if not flags & 1:
                raise ValueError(f"Motor {index+1}: feedback invalid")
            if flags & 2 and state.fault_code[index]:
                raise ValueError(f"Motor {index+1}: fault {state.fault_code[index]}")
        times = list(state.feedback_mono_s) + list(state.imu_mono_s)
        sequences = list(state.feedback_seq) + list(state.imu_seq)
        values = [[state.q_rad[i], state.dq_rad_s[i], state.tau_driver_nm[i]] for i in range(14)]
        values += [list(state.acc_m_s2), list(state.gyro_rad_s), list(state.orientation_wxyz)]
        if not all(math.isfinite(v) for group in values for v in group):
            raise ValueError("Non-finite joint or IMU measurement")
        if not all(math.isfinite(t) and t > 0 and -1e-6 <= self.snapshot-t <= self.max_age for t in times):
            raise ValueError("Source measurement stale or timestamp invalid")
        if max(times)-min(times) > self.max_skew:
            raise ValueError("Source measurement skew exceeds limit")
        norm = math.sqrt(sum(v*v for v in values[-1]))
        if not .7 < norm < 1.3:
            raise ValueError("Invalid orientation quaternion norm")
        values[-1] = [v/norm for v in values[-1]]
        for buf, stamp, seq, value in zip(self.buffers, times, sequences, values):
            if buf and (stamp < buf[-1][0] or seq < buf[-1][1]):
                raise RestartRequired("A sensor time/sequence moved backwards; restart CAPO")
            if not buf or (stamp > buf[-1][0] and seq > buf[-1][1]):
                buf.append((stamp, seq, value))
        target = min(buf[-1][0] for buf in self.buffers)
        if self.last_output is not None and target <= self.last_output:
            return None
        result = []
        for index, buf in enumerate(self.buffers):
            while len(buf) > 1 and buf[1][0] <= target:
                buf.popleft()
            if buf[0][0] > target:
                return None  # Initial history does not yet bracket the target.
            if buf[0][0] == target:
                result.append(buf[0][2])
            else:
                if len(buf) < 2 or buf[1][0]-buf[0][0] > self.max_age:
                    return None  # Never extrapolate across missing samples.
                fraction = (target-buf[0][0]) / (buf[1][0]-buf[0][0])
                result.append(interpolate(buf[0][2], buf[1][2], fraction, index == 16))
        if self.last_output is not None and target-self.last_output >= self.max_gap:
            raise RestartRequired("Aligned sensor gap exceeds limit; restart CAPO")
        self.last_output = target
        return Aligned(target, self.snapshot, *[list(v) for v in zip(*result[:14])], *result[14:])


class RosTimeMapper:
    """Anchor sender monotonic time once; do not compare two hosts' clocks."""
    def __init__(self):
        self.source_origin = self.ros_origin = None

    def stamp(self, source_time, snapshot_time, receipt_ros_ns):
        if self.source_origin is None:
            self.source_origin, self.ros_origin = snapshot_time, receipt_ros_ns
        return self.ros_origin + round((source_time-self.source_origin)*1e9)
