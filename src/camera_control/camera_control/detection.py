# The py_dice_detection workflow was adapted for this package. See ../THIRD_PARTY_NOTICES.
from math import isfinite
from pathlib import Path

import numpy as np
import yaml
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

from arm_control_interface.msg import Die
from arm_control_interface.srv import DetectDice
from camera_control.frames import CameraNode, intrinsics, normalized_ray, spin_camera
from camera_control.qr24 import calibration_matrix, transform_from_ros


def color_ray_depth(z_depth, ray, depth_axis, depth_offset):
    # Aligned pixels retain Z in the depth camera. Solve the depth component of
    # p_depth = R_depth_color * (z_color * ray) + t_depth_color.
    factor = float(np.dot(depth_axis, ray))
    if not isfinite(factor) or factor < 1e-8:
        raise ValueError('Color ray is invalid in the depth optical frame.')
    z_color = (z_depth - depth_offset) / factor
    if not isfinite(z_color) or z_color <= 0:
        raise ValueError('Depth sample does not project in front of the color camera.')
    return z_color


def overlap(a, b):
    width, height = np.maximum(0, np.minimum(a[2:], b[2:]) - np.maximum(a[:2], b[:2]))
    intersection = width * height
    return intersection / (np.prod(a[2:] - a[:2]) + np.prod(b[2:] - b[:2]) - intersection)


class DetectionNode(CameraNode):
    def __init__(self):
        super().__init__('detect_dice', aligned_depth=True)
        for name, default in {
            'model_path': '', 'class_values': [1, 2, 3, 4, 5, 6], 'confidence': 0.65,
            'duplicate_iou': 0.6, 'min_box_pixels': 8.0, 'depth_patch_radius': 2,
            'depth_min_m': 0.1, 'depth_max_m': 2.0, 'max_depth_spread_m': 0.008,
            'depth_value_frame': 'camera_depth_optical_frame',
            'board_min_xy': [0.0, 0.0], 'board_max_xy': [0.0, 0.0],
            'board_surface_z': 0.0, 'die_size': 0.022, 'top_tolerance': 0.005,
        }.items():
            self.configure_parameter(name, default)

        self.bounds_min = np.asarray(self.setting('board_min_xy'))
        self.bounds_max = np.asarray(self.setting('board_max_xy'))
        die_size = self.die_size = self.setting('die_size')
        self.top_z = self.setting('board_surface_z') + die_size
        self.board_margin = die_size
        self.tolerance = self.setting('top_tolerance')
        self.class_values = self.setting('class_values')
        self.confidence = self.setting('confidence')
        self.duplicate_iou = self.setting('duplicate_iou')
        self.min_box = self.setting('min_box_pixels')
        self.radius = self.setting('depth_patch_radius')
        self.depth_min, self.depth_max = self.setting('depth_min_m'), self.setting('depth_max_m')
        self.depth_spread = self.setting('max_depth_spread_m')
        self.depth_value_frame = self.setting('depth_value_frame')
        if (self.bounds_min.shape != (2,) or self.bounds_max.shape != (2,)
                or not np.isfinite([*self.bounds_min, *self.bounds_max, self.top_z]).all()
                or np.any(self.bounds_min >= self.bounds_max)
                or not self.depth_value_frame or sorted(self.class_values) != list(range(1, 7))
                or not (0 < self.tolerance < die_size / 2 and 0 < self.confidence <= 1
                        and 0 < self.duplicate_iou < 1 and 1 <= self.radius <= 10
                        and 2 * self.radius + 2 <= self.min_box < float('inf')
                        and 0 < self.depth_min < self.depth_max < float('inf')
                        and 0 < self.depth_spread < float('inf'))):
            raise ValueError('Invalid board, depth, or detector parameters.')

        model_path = Path(self.setting('model_path')).expanduser()
        if not model_path.is_file():
            raise ValueError('Set model_path to a local YOLO checkpoint trained for all six die faces.')
        path = Path(self.setting('calibration_file')).expanduser()
        try:
            data = yaml.safe_load(path.read_text(encoding='utf-8'))
            if (data['method'] != 'QR24' or data['units'] != 'm'
                    or data['base_frame'] != self.base_frame
                    or not isinstance(data['camera_frame'], str) or not data['camera_frame']
                    or not isinstance(data['ee_frame'], str) or not data['ee_frame']):
                raise ValueError('Expected QR24 calibration in meters for the configured base frame.')
            self.camera_frame = data['camera_frame']
            self.base_camera = calibration_matrix(data['T_base_camera'])
            calibration_matrix(data['T_ee_target'])
        except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError) as error:
            raise ValueError(f'Cannot load QR24 calibration from {path}: {error}') from error

        try:
            from ultralytics import YOLO
        except ImportError as error:
            raise ValueError('Install Ultralytics YOLO in the Python environment used by ROS.') from error
        self.model = YOLO(str(model_path), task='detect')
        if sorted(self.model.names) != list(range(6)):
            raise ValueError('The YOLO model must have exactly six detection classes (IDs 0–5).')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_service(DetectDice, 'detect_dice', self.detect)

    def top_center(self, box, depth, scale, k, distortion, depth_from_color):
        u, v = (box[:2] + box[2:]) / 2
        x, y = round(float(u)), round(float(v))
        r = self.radius
        patch = depth[y - r:y + r + 1, x - r:x + r + 1].astype(float) * scale
        valid = patch[np.isfinite(patch) & (patch >= self.depth_min) & (patch <= self.depth_max)]
        if valid.size < (patch.size + 1) // 2:
            raise ValueError('Too few valid depth pixels on a detected die.')
        low, high = np.percentile(valid, [10, 90])
        if high - low > self.depth_spread:
            raise ValueError('Depth patch spans multiple surfaces.')
        ray = normalized_ray(u, v, k, distortion)
        depth_m = color_ray_depth(np.median(valid), ray, depth_from_color[2, :3],
                                  depth_from_color[2, 3])
        for start, end in (((box[0], v), (box[2], v)), ((u, box[1]), (u, box[3]))):
            span = normalized_ray(*end, k, distortion) - normalized_ray(*start, k, distortion)
            span_m = np.linalg.norm(self.base_camera[:3, :3] @ span) * depth_m
            if not 0.45 * self.die_size <= span_m <= 1.8 * self.die_size:
                raise ValueError('Bounding box size is inconsistent with one die.')
        optical = ray * depth_m
        point = (self.base_camera @ np.append(optical, 1.0))[:3]
        if not np.isfinite(point).all():
            raise ValueError('Invalid transformed die position.')
        if np.any(point[:2] < self.bounds_min) or np.any(point[:2] > self.bounds_max):
            raise ValueError('Detected die outside the configured playing area.')
        if abs(point[2] - self.top_z) > self.tolerance:
            raise ValueError('Die top outside the configured height band. Check for stacking.')
        return point

    def near_board(self, box, k, distortion):
        # Use the known plane to exclude features well outside the board, such as
        # dice in the cup. Every returned pick point still requires measured depth.
        u, v = (box[:2] + box[2:]) / 2
        origin = self.base_camera[:3, 3]
        direction = self.base_camera[:3, :3] @ normalized_ray(u, v, k, distortion)
        if not np.isfinite(direction).all() or abs(direction[2]) < 1e-8:
            raise ValueError('Camera ray cannot be intersected with the board plane.')
        depth = (self.top_z - origin[2]) / direction[2]
        if depth <= 0:
            raise ValueError('The board plane is behind the camera. Check the QR24 calibration.')
        xy = (origin + depth * direction)[:2]
        return (np.all(xy >= self.bounds_min - self.board_margin)
                and np.all(xy <= self.bounds_max + self.board_margin))

    def detect_boxes(self, image, k, d):
        prediction = self.model.predict(image, conf=self.confidence, iou=0.9, verbose=False)[0]
        boxes = prediction.boxes
        coordinates = boxes.xyxy.cpu().numpy()
        classes = boxes.cls.cpu().numpy()
        confidence = boxes.conf.cpu().numpy()
        accepted = []
        for index in np.argsort(-confidence):
            box, kind = coordinates[index], classes[index]
            if not np.isfinite([*box, kind, confidence[index]]).all():
                raise ValueError('Non-finite YOLO detection.')
            if not self.near_board(box, k, d):
                continue
            if (kind not in range(6) or np.any(box[2:] - box[:2] < self.min_box)
                    or np.any(box[:2] <= 0)
                    or np.any(box[2:] >= [image.shape[1] - 1, image.shape[0] - 1])):
                raise ValueError('Invalid or clipped die bounding box.')
            if any(overlap(box, other) >= self.duplicate_iou and kind == label
                   for other, label in accepted):
                continue
            if any(overlap(box, other) > 0.15 for other, _ in accepted):
                raise ValueError('Overlapping detections cannot be assigned safely.')
            accepted.append((box, kind))

        if len(accepted) > 5:
            raise ValueError('Detector returned more than five dice.')
        return accepted

    def detect(self, request, response):
        try:
            after = Time.from_msg(request.after).nanoseconds
            color, info, depth_msg = self.fresh_frames(after)
            k, d = intrinsics(color, info)
            if (color.header.frame_id != self.camera_frame
                    or depth_msg.header.frame_id != self.camera_frame
                    or (depth_msg.width, depth_msg.height) != (color.width, color.height)):
                raise ValueError('RGB, aligned depth and QR24 calibration do not share the expected geometry.')
            scale = {'16UC1': 0.001, '32FC1': 1.0}.get(depth_msg.encoding)
            if scale is None:
                raise ValueError(f'Unsupported depth encoding: {depth_msg.encoding}.')
            depth_from_color = np.eye(4)
            if self.depth_value_frame != self.camera_frame:
                depth_from_color = transform_from_ros(self.tf_buffer.lookup_transform(
                    self.depth_value_frame, self.camera_frame, Time.from_msg(color.header.stamp),
                ).transform)
            depth = self.bridge.imgmsg_to_cv2(depth_msg)
            image = self.bridge.imgmsg_to_cv2(color, desired_encoding='bgr8')
            dice = []
            for box, kind in self.detect_boxes(image, k, d):
                point = self.top_center(box, depth, scale, k, d, depth_from_color)
                die = Die()
                die.value = self.class_values[int(kind)]
                die.top_center.x, die.top_center.y, die.top_center.z = map(float, point)
                dice.append(die)

            response.header.stamp = color.header.stamp
            response.header.frame_id = self.base_frame
            response.dice = dice
            response.success = True
            response.status = f'Validated {len(dice)} dice.'
        except Exception as error:
            response.status = str(error)
        return response


def main(args=None):
    spin_camera(DetectionNode, args)
