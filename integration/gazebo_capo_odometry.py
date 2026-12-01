"""Publish Gazebo sensor samples to CAPO and compare time-matched outputs."""

import csv
import math
import time

import matplotlib
import numpy as np
import rclpy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float64MultiArray
from tf2_msgs.msg import TFMessage
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from marsdog_interactive import TrajectoryTracker
from marsdog_model import LEGS
from marsdog_ros2_bridge import yaw_of


def stamp_ns(stamp):
    return stamp.sec * 10**9 + stamp.nanosec


class GazeboOdometry:
    def __init__(self, node, names, estimator, output, warmup, sample_period, stack, camera_offset=None):
        self.node = node
        self.names = names
        self.estimator = estimator
        self.output = output
        self.warmup = warmup
        self.sample_period = sample_period
        self.tracker = TrajectoryTracker()
        self.samples = 0
        self.yaw_squared_error = 0.0
        self.yaw_zero = None
        self.frame_stamp = 0
        self.messages = {}
        self.body_tf = None
        if camera_offset is not None:
            self.body_tf = TransformBroadcaster(node)
            self.camera_tf = StaticTransformBroadcaster(node)
            mount = TransformStamped()
            mount.header.frame_id = "base_link"
            mount.child_frame_id = "camera_link"
            mount.transform.translation.x, mount.transform.translation.y, mount.transform.translation.z = camera_offset
            mount.transform.rotation.w = 1.0

            optical = TransformStamped()
            optical.header.frame_id = "camera_link"
            optical.child_frame_id = "camera_optical_frame"
            # Gazebo looks along +X; the ROS optical frame has +Z forward and +Y down.
            rotation = optical.transform.rotation
            rotation.x, rotation.y, rotation.z, rotation.w = -0.5, 0.5, -0.5, 0.5
            self.camera_tf.sendTransform([mount, optical])
        self.clock = node.create_publisher(Clock, "/clock", 10)
        self.imu = node.create_publisher(Imu, "/marsdog/imu", 10)
        self.joints = node.create_publisher(JointState, "/marsdog/joint_states", 10)
        self.truth = node.create_publisher(Odometry, "/sim/ground_truth", 10)
        outputs = (
            ("/SMX/Odom", Odometry, lambda msg: self.receive("3d", msg)),
            ("/SMX/Odom_2D", Odometry, lambda msg: self.receive("2d", msg)),
            ("/tf", TFMessage, self.receive_tf),
            ("/SMX/ContactEstimate", Float64MultiArray, self.receive_contacts),
        )
        self.output_topics = []
        for topic, message_type, callback in outputs:
            node.create_subscription(message_type, topic, callback, 10)
            self.output_topics.append(topic)
        self.odometry_csv = csv.writer(stack.enter_context((output / "odometry.csv").open("w", newline="")))
        self.odometry_csv.writerow(["stamp_ns", "gt_x", "gt_y", "gt_z", "gt_yaw",
                                    "capo_x", "capo_y", "capo_z", "capo_yaw", "capo_vx", "capo_vy",
                                    "gt_vx", "gt_vy", *(f"fz_{leg}" for leg in LEGS)])
        self.inputs_csv = csv.writer(stack.enter_context((output / "inputs.csv").open("w", newline="")))
        self.inputs_csv.writerow(["stamp_ns", *(f"imu_quat_{axis}" for axis in "wxyz"),
                                  *(f"imu_gyro_{axis}" for axis in "xyz"),
                                  *(f"imu_acc_{axis}" for axis in "xyz"),
                                  *(f"{name}.{signal}" for signal in ("q_rad", "dq_rad_s", "tau_nm")
                                    for name in names)])

    def wait_until_ready(self):
        deadline = time.monotonic() + 15
        while time.monotonic() < deadline and self.estimator.poll() is None:
            if (self.imu.get_subscription_count() and self.joints.get_subscription_count() and
                    all(self.node.count_publishers(topic) for topic in self.output_topics)):
                return
            rclpy.spin_once(self.node, timeout_sec=0.05)
        raise RuntimeError("CAPO ROS inputs or outputs are missing. Inspect capo.log.")

    def receive(self, kind, msg):
        if stamp_ns(msg.header.stamp) == self.frame_stamp:
            self.messages[kind] = msg

    def receive_tf(self, msg):
        for transform in msg.transforms:
            if transform.header.frame_id == "odom" and transform.child_frame_id == "base_footprint":
                self.receive("tf", transform)

    def receive_contacts(self, msg):
        if (msg.layout.dim and msg.layout.dim[0].label == f"imu_stamp_ns={self.frame_stamp}" and
                len(msg.data) == 12):
            self.messages["contact"] = msg

    def publish_body_transform(self, planar, spatial, yaw):
        if (spatial.header.frame_id, spatial.child_frame_id) != ("odom", "base_link"):
            raise RuntimeError("CAPO's 3D odometry must use odom and base_link for the house TF")
        flat, body = planar.pose.pose, spatial.pose.pose
        dx = body.position.x - flat.position.x
        dy = body.position.y - flat.position.y
        cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
        translation = (cos_yaw*dx + sin_yaw*dy, -sin_yaw*dx + cos_yaw*dy,
                       body.position.z - flat.position.z)
        # The inverse planar quaternion has only w and z components.
        w, z = flat.orientation.w, -flat.orientation.z
        q = body.orientation
        rotation = (w*q.x - z*q.y, w*q.y + z*q.x, w*q.z + z*q.w, w*q.w - z*q.z)
        if not all(map(math.isfinite, (*translation, *rotation))):
            raise RuntimeError("Non-finite CAPO body transform")
        message = TransformStamped()
        message.header.stamp = spatial.header.stamp
        message.header.frame_id = planar.child_frame_id
        message.child_frame_id = spatial.child_frame_id
        tf = message.transform
        tf.translation.x, tf.translation.y, tf.translation.z = translation
        tf.rotation.x, tf.rotation.y, tf.rotation.z, tf.rotation.w = rotation
        self.body_tf.sendTransform(message)

    def step(self, state):
        t, x, y, z, w, qx, qy, qz, gx, gy, gz, ax, ay, az, vx, vy, vz, _ = state[:18]
        joints = state[18:]
        self.frame_stamp = round(t * 10**9)
        self.messages.clear()
        sec, nanosec = divmod(self.frame_stamp, 10**9)
        stamp = Time(sec=sec, nanosec=nanosec)
        self.clock.publish(Clock(clock=stamp))

        imu = Imu()
        imu.header.stamp, imu.header.frame_id = stamp, "imu_link"
        imu.orientation.w, imu.orientation.x, imu.orientation.y, imu.orientation.z = w, qx, qy, qz
        imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z = gx, gy, gz
        imu.linear_acceleration.x, imu.linear_acceleration.y, imu.linear_acceleration.z = ax, ay, az
        self.imu.publish(imu)

        joint = JointState()
        joint.header.stamp, joint.header.frame_id = stamp, "base_link"
        joint.name = self.names
        joint.position, joint.velocity, joint.effort = joints[:14], joints[14:28], joints[28:]
        self.joints.publish(joint)
        self.inputs_csv.writerow([self.frame_stamp, w, qx, qy, qz, gx, gy, gz, ax, ay, az, *joints])

        truth = Odometry()
        truth.header.stamp, truth.header.frame_id, truth.child_frame_id = stamp, "sim_world", "base_link"
        truth.pose.pose.position.x, truth.pose.pose.position.y, truth.pose.pose.position.z = x, y, z
        truth.pose.pose.orientation = imu.orientation
        truth.twist.twist.linear.x, truth.twist.twist.linear.y, truth.twist.twist.linear.z = vx, vy, vz
        truth.twist.twist.angular = imu.angular_velocity
        self.truth.publish(truth)

        deadline = time.monotonic() + 3
        while len(self.messages) < 4 and time.monotonic() < deadline and self.estimator.poll() is None:
            rclpy.spin_once(self.node, timeout_sec=0.005)
        if len(self.messages) < 4:
            missing = sorted({"2d", "3d", "tf", "contact"} - self.messages.keys())
            raise RuntimeError(f"Missing CAPO outputs {missing} at {t:.3f} s. Inspect capo.log.")
        odom = self.messages["2d"]
        p, q, velocity = odom.pose.pose.position, odom.pose.pose.orientation, odom.twist.twist.linear
        transform = self.messages["tf"].transform
        if (odom.header.frame_id, odom.child_frame_id) != ("odom", "base_footprint") or (
                transform.translation.x, transform.translation.y, transform.rotation) != (p.x, p.y, q):
            raise RuntimeError("CAPO's planar odometry and TF disagree")
        spatial = self.messages["3d"]
        height = spatial.pose.pose.position.z
        capo_yaw = yaw_of((q.w, q.x, q.y, q.z))
        gt_yaw = yaw_of((w, qx, qy, qz))
        values = (x, y, z, gt_yaw, p.x, p.y, height, capo_yaw, velocity.x, velocity.y, vx, vy,
                  *self.messages["contact"].data[:4])
        if not all(math.isfinite(value) for value in values):
            raise RuntimeError(f"Non-finite CAPO odometry at {t:.3f} s")
        if self.body_tf is not None:
            self.publish_body_transform(odom, spatial, capo_yaw)
        self.odometry_csv.writerow([self.frame_stamp, *values])
        self.samples += 1
        if t >= self.warmup:
            self.tracker.add(dict(capo_x=p.x, capo_y=p.y, capo_yaw=capo_yaw,
                                  gt_x=x, gt_y=y, gt_yaw=gt_yaw))
            yaw_difference = capo_yaw - gt_yaw
            if self.yaw_zero is None:
                self.yaw_zero = yaw_difference
            error = yaw_difference - self.yaw_zero
            self.yaw_squared_error += math.atan2(math.sin(error), math.cos(error))**2

    def results(self):
        tracker = self.tracker
        if tracker.count < 2:
            raise RuntimeError("Not enough timestamp-matched CAPO samples for evaluation")
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        estimate, truth = np.array(tracker.estimate), np.array(tracker.truth)
        figure, axis = plt.subplots(figsize=(7, 5), layout="constrained")
        axis.plot(*truth.T, label="Gazebo ground truth")
        axis.plot(*estimate.T, label="CAPO")
        axis.set(xlabel="x [m]", ylabel="y [m]", title="Initial planar pose alignment")
        axis.axis("equal")
        axis.legend()
        figure.savefig(self.output / "comparison.png", dpi=150)
        plt.close(figure)
        return {"input_frames": self.samples, "matched_frames": self.samples,
                "sample_hz": 1 / self.sample_period, "evaluated_frames": tracker.count,
                "alignment": "initial SE(2) pose only", "ground_truth_path_m": tracker.path,
                "position_rmse_m": tracker.rmse, "max_position_error_m": tracker.max_error,
                "endpoint_error_m": tracker.error,
                "yaw_rmse_deg": math.degrees(math.sqrt(self.yaw_squared_error / tracker.count))}
