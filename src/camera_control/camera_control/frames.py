from threading import Condition, Event
from time import monotonic

import cv2
import message_filters
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image


class CameraNode(Node):
    def __init__(self, name, aligned_depth):
        super().__init__(name)
        self.configure_parameter('base_frame', 'base_link')
        self.configure_parameter('calibration_file', 'calibration.yaml')
        self.configure_parameter('max_frame_age_s', 0.5)
        self.configure_parameter('frame_wait_s', 2.0)
        self.base_frame = self.setting('base_frame')
        self.bridge = CvBridge()
        self.condition = Condition()
        self.latest = None
        self.stopping = Event()
        self.image_group = MutuallyExclusiveCallbackGroup()
        topics = [
            (Image, 'color_topic', '/camera/camera/color/image_raw'),
            (CameraInfo, 'color_info_topic', '/camera/camera/color/camera_info'),
        ]
        if aligned_depth:
            topics.append((Image, 'depth_topic', '/camera/camera/aligned_depth_to_color/image_raw'))
        self.subscribers = []
        for message_type, parameter, default in topics:
            self.configure_parameter(parameter, default)
            self.subscribers.append(message_filters.Subscriber(
                self, message_type, self.setting(parameter),
                qos_profile=qos_profile_sensor_data, callback_group=self.image_group))
        if not (0 < self.setting('max_frame_age_s') <= 5 and 0 < self.setting('frame_wait_s') <= 10):
            raise ValueError('Invalid camera timeout settings.')
        # The RealSense wrapper stamps color, CameraInfo and aligned depth from one frameset.
        self.sync = message_filters.TimeSynchronizer(self.subscribers, 12)
        self.sync.registerCallback(self.receive_frames)

    def configure_parameter(self, name, default):
        self.declare_parameter(name, default, ParameterDescriptor(read_only=True))

    def setting(self, name):
        return self.get_parameter(name).value

    def receive_frames(self, color, info, depth=None):
        with self.condition:
            self.latest = (color, info, depth)
            self.condition.notify_all()

    def fresh_frames(self, after_ns):
        deadline = monotonic() + self.setting('frame_wait_s')
        max_age_ns = self.setting('max_frame_age_s') * 1e9
        with self.condition:
            while not self.stopping.is_set() and rclpy.ok():
                if self.latest:
                    color, _, _ = self.latest
                    stamp = Time.from_msg(color.header.stamp).nanoseconds
                    age = self.get_clock().now().nanoseconds - stamp
                    if stamp > after_ns and 0 <= age <= max_age_ns:
                        return self.latest
                remaining = deadline - monotonic()
                if remaining <= 0:
                    break
                self.condition.wait(min(remaining, 0.05))
        raise ValueError('No fresh synchronized camera data arrived before the timeout.')


def intrinsics(color, info):
    if (not color.header.frame_id or color.header.frame_id != info.header.frame_id
            or (color.width, color.height) != (info.width, info.height)
            or info.binning_x > 1 or info.binning_y > 1
            or info.roi.x_offset or info.roi.y_offset
            or info.roi.width not in (0, color.width) or info.roi.height not in (0, color.height)):
        raise ValueError('RGB image and CameraInfo have different frames or geometry.')
    k = np.asarray(info.k, dtype=float).reshape((3, 3))
    d = np.asarray(info.d, dtype=float)
    if not np.isfinite(k).all() or not np.isfinite(d).all() or min(k[0, 0], k[1, 1]) <= 0:
        raise ValueError('Invalid color camera intrinsics.')
    lengths = {'plumb_bob': (0, 5), 'rational_polynomial': (8,)}
    if info.distortion_model not in lengths or len(d) not in lengths[info.distortion_model]:
        raise ValueError(f'Unsupported color distortion model: {info.distortion_model}.')
    return k, d


def normalized_ray(u, v, k, distortion):
    x, y = cv2.undistortPoints(np.array([[[u, v]]], dtype=float), k, distortion)[0, 0]
    return np.array([x, y, 1.0])


def spin_camera(node_type, args):
    rclpy.init(args=args)
    node = None
    executor = MultiThreadedExecutor(num_threads=3)
    try:
        node = node_type()
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception as error:
        rclpy.logging.get_logger('camera_control').fatal(str(error))
        raise SystemExit(1) from error
    finally:
        if node is not None:
            node.stopping.set()
        executor.shutdown()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
