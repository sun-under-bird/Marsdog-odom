#!/usr/bin/env python3
"""Read-only Marsdog native DDS -> synchronized ROS 2 IMU and JointState."""
import json
import math
import sys
import time

from marsdog_lowstate import Aligner, Reader, RestartRequired, RosTimeMapper


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.executors import ExternalShutdownException
    from sensor_msgs.msg import Imu, JointState
    from std_msgs.msg import String

    class Bridge(Node):
        def __init__(self):
            super().__init__("marsdog_lowstate_bridge")
            defaults = dict(sdk_path="", dds_domain=42, poll_hz=1000., max_age_s=.05,
                            max_skew_s=.03, max_gap_s=.1, input_timeout_s=1.,
                            max_transport_lag_s=.2, startup_timeout_s=20.,
                            imu_topic="/marsdog/imu", joint_topic="/marsdog/joint_states",
                            imu_frame="imu_link", joint_frame="base_link", publish_raw=False)
            for key, value in defaults.items():
                self.declare_parameter(key, value)
            self.declare_parameter("joint_names", Parameter.Type.STRING_ARRAY)
            self.declare_parameter("torque_scale", [1.] * 14)
            self.declare_parameter("torque_offset_nm", [0.] * 14)
            p = lambda key: self.get_parameter(key).value
            if self.get_parameter("use_sim_time").value:
                raise ValueError("The native DDS bridge requires use_sim_time=false")
            self.names = p("joint_names")
            if len(self.names) != 14 or len(set(self.names)) != 14:
                raise ValueError("joint_names must contain 14 unique names in SDK motor ID order")
            self.scale, self.offset = p("torque_scale"), p("torque_offset_nm")
            if any(len(v) != 14 or not all(math.isfinite(x) for x in v) for v in (self.scale, self.offset)):
                raise ValueError("Torque scale/offset must each contain 14 finite values")
            if any(v == 0 for v in self.scale):
                raise ValueError("Torque scale cannot be zero")
            for key in ("poll_hz", "input_timeout_s", "max_transport_lag_s", "startup_timeout_s"):
                if not math.isfinite(p(key)) or p(key) <= 0:
                    raise ValueError(f"{key} must be finite and positive")
            self.aligner = Aligner(p("max_age_s"), p("max_skew_s"), p("max_gap_s"))
            self.mapper = RosTimeMapper()
            self.imu_frame, self.joint_frame = p("imu_frame"), p("joint_frame")
            self.timeout, self.startup_timeout = p("input_timeout_s"), p("startup_timeout_s")
            self.max_lag = p("max_transport_lag_s")
            # CAPO currently requests RELIABLE; native DDS uses its own Best Effort reader.
            self.imu_pub = self.create_publisher(Imu, p("imu_topic"), 10)
            self.joint_pub = self.create_publisher(JointState, p("joint_topic"), 10)
            self.status_pub = self.create_publisher(String, "/marsdog/lowstate_status", 10)
            self.raw_pub = self.create_publisher(String, "/marsdog/lowstate_raw", 10) if p("publish_raw") else None
            self.reader = Reader(p("sdk_path"), p("dds_domain"))
            self.started = self.last_valid = time.monotonic()
            self.received = self.published = self.rejected = 0
            self.last_error = "Waiting for native LowState DDS"
            self.create_timer(1./p("poll_hz"), self.poll)
            self.create_timer(1., self.status)
            self.get_logger().info(f"Reading native DDS domain {p('dds_domain')}; motor control is external")

        def poll(self):
            now = time.monotonic()
            elapsed = now-self.last_valid if self.published else now-self.started
            limit = self.timeout if self.published else self.startup_timeout
            if elapsed > limit:
                raise RestartRequired(f"No valid aligned input for {elapsed:.2f}s: {self.last_error}")
            state = self.reader.take()
            if state is None:
                return
            self.received += 1
            if self.raw_pub is not None:
                raw = {key: list(getattr(state, key)) if hasattr(getattr(state, key), '__len__') else getattr(state, key)
                       for key, _ in state._fields_}
                # SDK invalid samples contain NaN; use JSON null for portability.
                finite = lambda v: None if isinstance(v, float) and not math.isfinite(v) else v
                raw = {key: [finite(v) for v in value] if isinstance(value, list) else finite(value)
                       for key, value in raw.items()}
                self.raw_pub.publish(String(data=json.dumps(raw, allow_nan=False)))
            try:
                sample = self.aligner.add(state)
            except ValueError as exc:
                self.rejected += 1
                self.last_error = str(exc)
                return
            if sample is None:
                return
            receipt = self.get_clock().now().nanoseconds
            stamp = self.mapper.stamp(sample.source_time, sample.snapshot_time, receipt)
            lag = (receipt-stamp)*1e-9
            if lag > self.max_lag or lag < -.01:
                raise RestartRequired(f"ROS/source clock discontinuity or transport lag: {lag:.3f}s")
            imu, joint = Imu(), JointState()
            imu.header.stamp.sec, imu.header.stamp.nanosec = divmod(stamp, 10**9)
            imu.header.frame_id = self.imu_frame
            imu.orientation.w, imu.orientation.x, imu.orientation.y, imu.orientation.z = sample.orientation_wxyz
            imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z = sample.angular_velocity
            imu.linear_acceleration.x, imu.linear_acceleration.y, imu.linear_acceleration.z = sample.acceleration
            # SDK already supplies body-axis data and URDF joint directions.
            joint.header.stamp, joint.header.frame_id = imu.header.stamp, self.joint_frame
            joint.name, joint.position, joint.velocity = self.names, sample.position, sample.velocity
            joint.effort = [scale*value+offset for scale, value, offset in zip(self.scale, sample.effort, self.offset)]
            self.imu_pub.publish(imu)
            self.joint_pub.publish(joint)
            self.published += 1
            self.last_valid, self.last_error = now, ""

        def status(self):
            info = dict(received=self.received, published=self.published, rejected=self.rejected,
                        session_id=self.aligner.session, last_error=self.last_error,
                        since_valid_s=time.monotonic()-self.last_valid)
            self.status_pub.publish(String(data=json.dumps(info)))
            if self.last_error:
                self.get_logger().warning(self.last_error)

    rclpy.init()
    node = None
    try:
        node = Bridge()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except (RuntimeError, OSError, ValueError) as exc:
        print(f"Marsdog input stopped: {exc}", file=sys.stderr, flush=True)
        raise SystemExit(1)
    finally:
        if node is not None:
            node.reader.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
