"""Attach CPU HF-Net descriptors to the timestamp-matched Gazebo RGB-D input."""

import struct
import zlib

import cv2
from cv_bridge import CvBridge
from message_filters import Subscriber, TimeSynchronizer
import numpy as np
import onnxruntime as ort
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rtabmap_msgs.msg import KeyPoint, Point2f, RGBDImage
from sensor_msgs.msg import CameraInfo, Image


# Three rounds of the official HF-Net NMS and align-corners descriptor sampling
# match the CPU features stored in the offline mapping database.
def local_features(scores, descriptors):
    scores = scores[0]
    kernel = np.ones((9, 9), dtype=np.uint8)

    def pool(values):
        return cv2.dilate(values, kernel, borderType=cv2.BORDER_CONSTANT, borderValue=-float("inf"))

    maxima = scores == pool(scores)
    for _ in range(2):
        suppressed = pool(maxima.astype(np.float32)).astype(bool)
        remaining = np.where(suppressed, 0, scores)
        maxima |= (remaining == pool(remaining)) & ~suppressed
    y, x = np.nonzero(maxima & (scores >= 0.005))
    confidence = scores[y, x]
    order = np.argsort(-confidence, kind="stable")[:600]
    x, y = x[order], y[order]
    dense = descriptors[0].transpose(1, 2, 0)
    sample_x = x.astype(np.float32) * (79 / 639)
    sample_y = y.astype(np.float32) * (59 / 479)
    x0, y0 = np.floor(sample_x).astype(int), np.floor(sample_y).astype(int)
    x1, y1 = np.minimum(x0 + 1, 79), np.minimum(y0 + 1, 59)
    dx, dy = (sample_x - x0).astype(np.float32)[:, None], (sample_y - y0).astype(np.float32)[:, None]
    vectors = ((1 - dx) * (1 - dy) * dense[y0, x0] + dx * (1 - dy) * dense[y0, x1]
               + (1 - dx) * dy * dense[y1, x0] + dx * dy * dense[y1, x1])
    length = np.linalg.norm(vectors, axis=1, keepdims=True)
    return x, y, confidence[order], vectors / np.maximum(length, 1e-6)


def descriptor_bytes(matrix):
    rows, columns = matrix.shape
    # RTAB-Map's compressed cv::Mat ends with rows, columns, and CV_32FC1 (5).
    return zlib.compress(matrix.astype("<f4", copy=False).tobytes()) + struct.pack("<iii", rows, columns, 5)


class HFNetRGBD(Node):
    def __init__(self):
        super().__init__("marsdog_hfnet_cpu")
        path = self.declare_parameter("model_path", "").value
        options = ort.SessionOptions()
        options.intra_op_num_threads = 4
        options.inter_op_num_threads = 1
        self.model = ort.InferenceSession(path, sess_options=options, providers=["CPUExecutionProvider"])
        inputs = self.model.get_inputs()
        outputs = {tuple(tensor.shape): tensor.name for tensor in self.model.get_outputs()}
        shapes = ((1, 480, 640), (1, 256, 60, 80), (1, 4096))
        if (len(inputs) != 1 or inputs[0].shape != [1, 1, 480, 640] or inputs[0].type != "tensor(float)"
                or any(shape not in outputs for shape in shapes)):
            raise ValueError("Expected the 640x480 HF-Net ONNX with dense local and 4096-D global outputs")
        self.input_name = inputs[0].name
        self.outputs = [outputs[shape] for shape in shapes]
        self.bridge = CvBridge()
        self.publisher = self.create_publisher(RGBDImage, "/slam/hfnet/rgbd_image", 1)
        self.last_stamp = None
        inputs = [
            Subscriber(self, Image, "/camera/image", qos_profile=qos_profile_sensor_data),
            Subscriber(self, Image, "/camera/depth_image", qos_profile=qos_profile_sensor_data),
            Subscriber(self, CameraInfo, "/camera/camera_info", qos_profile=qos_profile_sensor_data),
        ]
        self.sync = TimeSynchronizer(inputs, 6)
        self.sync.registerCallback(self.on_rgbd)
        self.get_logger().info("HF-Net CPU ready, processing synchronized RGB-D at up to 1 Hz")

    def on_rgbd(self, rgb, depth, info):
        stamp = Time.from_msg(rgb.header.stamp).nanoseconds
        age = self.get_clock().now().nanoseconds - stamp
        if age < -50_000_000 or age > 500_000_000:
            return
        if self.last_stamp is not None and 0 <= stamp - self.last_stamp < 1_000_000_000:
            return
        if any((msg.width, msg.height, msg.header.frame_id) != (640, 480, rgb.header.frame_id)
               for msg in (rgb, depth, info)) or depth.encoding not in ("32FC1", "16UC1"):
            self.get_logger().error("HF-Net requires aligned 640x480 RGB, metric depth and camera info",
                                    throttle_duration_sec=5.0)
            return
        self.last_stamp = stamp
        image = self.bridge.imgmsg_to_cv2(rgb, desired_encoding="mono8")
        scores, dense, global_descriptor = self.model.run(
            self.outputs, {self.input_name: image[None, None].astype(np.float32)}
        )
        x, y, confidence, descriptors = local_features(scores, dense)
        if not len(x) or not np.isfinite(descriptors).all() or not np.isfinite(global_descriptor).all():
            self.get_logger().warning("HF-Net returned no valid features", throttle_duration_sec=5.0)
            return
        message = RGBDImage()
        message.header = rgb.header
        message.rgb, message.depth = rgb, depth
        message.rgb_camera_info = message.depth_camera_info = info
        message.key_points = [
            KeyPoint(pt=Point2f(x=float(px), y=float(py)), size=1.0, angle=-1.0, response=float(score))
            for px, py, score in zip(x, y, confidence)
        ]
        message.descriptors = descriptor_bytes(descriptors)
        message.global_descriptor.header = rgb.header
        message.global_descriptor.type = 1
        message.global_descriptor.data = descriptor_bytes(global_descriptor)
        self.publisher.publish(message)


def main():
    rclpy.init()
    try:
        node = HFNetRGBD()
        try:
            rclpy.spin(node)
        finally:
            node.destroy_node()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
