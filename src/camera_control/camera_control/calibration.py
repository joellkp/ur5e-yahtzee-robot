# The calibration_srvcli workflow was adapted for this package. See ../THIRD_PARTY_NOTICES.
import os
from pathlib import Path
from tempfile import NamedTemporaryFile

import cv2
import numpy as np
import yaml
from rclpy.duration import Duration
from rclpy.time import Time
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

from camera_control.frames import CameraNode, intrinsics, spin_camera
from camera_control.qr24 import calibration_matrix, solve_qr24, transform_from_ros


def _orient_board_corners(gray, corners, pattern):
    cols, rows = pattern
    grid = corners.reshape(rows, cols, 2)

    def cell_level(cell):
        x, y = np.rint(cell.mean(axis=(0, 1))).astype(int)
        return int(gray[y, x])

    # Compare each end cell with its own neighbor, even if one end is in shadow.
    first = cell_level(grid[:2, :2]) - cell_level(grid[:2, 1:3])
    last = cell_level(grid[-2:, -2:]) - cell_level(grid[-2:, -3:-1])
    if min(abs(first), abs(last)) < 20 or first * last >= 0:
        raise ValueError('Chessboard origin unclear. Check illumination and visibility.')
    return corners if first < 0 else corners[::-1].copy()


def estimate_board_pose(gray, pattern, square, k, d, reprojection_limit):
    """Estimate T_camera_target with an identifiable origin and metric square size."""
    found, corners = cv2.findChessboardCornersSB(gray, pattern)
    if not found:
        raise ValueError('Full chessboard not found. Keep its origin identifiable across poses.')
    corners = _orient_board_corners(gray, corners, pattern)
    cols, rows = pattern
    object_points = np.zeros((rows * cols, 3), dtype=np.float64)
    object_points[:, :2] = np.mgrid[:cols, :rows].T.reshape(-1, 2) * square
    ok, rotation, translation = cv2.solvePnP(object_points, corners, k, d)
    if not ok:
        raise ValueError('solvePnP could not estimate the chessboard pose.')
    camera_target = np.eye(4)
    camera_target[:3, :3] = cv2.Rodrigues(rotation)[0]
    camera_target[:3, 3] = translation.ravel()
    projected, _ = cv2.projectPoints(object_points, rotation, translation, k, d)
    rms = float(np.sqrt(np.mean(np.sum((projected - corners) ** 2, axis=2))))
    if not np.isfinite(rms) or rms > reprojection_limit or np.any(
            (object_points @ camera_target[:3, :3].T + camera_target[:3, 3])[:, 2] <= 0):
        raise ValueError(f'Chessboard pose rejected (reprojection RMS {rms:.3f} px).')
    return camera_target, rms


class CalibrationNode(CameraNode):
    def __init__(self):
        super().__init__('calibrate', aligned_depth=False)
        self.configure_parameter('ee_frame', 'wrist_3_link')
        self.configure_parameter('board_columns', 4)
        self.configure_parameter('board_rows', 11)
        self.configure_parameter('square_size_m', 0.0)
        self.configure_parameter('min_samples', 8)
        self.configure_parameter('max_reprojection_px', 1.0)
        self.configure_parameter('max_translation_rms_m', 0.0)
        self.configure_parameter('max_linear_rms', 0.0)

        self.pattern = (self.setting('board_columns'), self.setting('board_rows'))
        if (min(self.pattern) < 3 or sum(self.pattern) % 2 == 0
                or self.setting('min_samples') < 3):
            raise ValueError('Use at least 3 x 3 inner corners, with one even and one odd count, '
                             'and at least three samples.')
        self.samples = []
        self.optical_frame = None
        self.image_geometry = None
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.create_service(Trigger, 'calibration/capture', self.capture)
        self.create_service(Trigger, 'calibration/solve', self.solve)
        self.create_service(Trigger, 'calibration/reset', self.reset)

    def capture(self, _request, response):
        try:
            square = self.setting('square_size_m')
            reprojection_limit = self.setting('max_reprojection_px')
            if not (0 < square < 1 and 0 < reprojection_limit < float('inf')):
                raise ValueError('Set the measured square_size_m and a positive reprojection limit.')
            color, info, _ = self.fresh_frames(self.get_clock().now().nanoseconds)
            k, d = intrinsics(color, info)
            frame = color.header.frame_id
            geometry = (color.width, color.height, tuple(info.k), tuple(info.d), info.distortion_model)
            if self.samples and (frame != self.optical_frame or geometry != self.image_geometry):
                raise ValueError('Camera frame or intrinsics changed. Reset the series.')
            stamp = Time.from_msg(color.header.stamp)
            transform = self.buffer.lookup_transform(
                self.base_frame, self.setting('ee_frame'), stamp, timeout=Duration(seconds=0.25))
            base_ee = transform_from_ros(transform.transform)
            if any(np.linalg.norm(base_ee[:3, 3] - old[:3, 3]) < 0.001
                   and np.linalg.norm(base_ee[:3, :3] - old[:3, :3]) < 0.01 for old, _ in self.samples):
                raise ValueError('This robot pose is too close to an existing sample.')

            gray = self.bridge.imgmsg_to_cv2(color, desired_encoding='mono8')
            camera_target, rms = estimate_board_pose(gray, self.pattern, square, k, d, reprojection_limit)
            self.samples.append((base_ee, camera_target))
            self.optical_frame = frame
            self.image_geometry = geometry
            response.success = True
            response.message = f'{len(self.samples)} pairs collected, last reprojection RMS {rms:.3f} px.'
        except Exception as error:
            response.message = str(error)
        return response

    def solve(self, _request, response):
        try:
            if len(self.samples) < self.setting('min_samples'):
                raise ValueError(f'Need at least {self.setting("min_samples")} valid pose pairs.')
            x, y, metrics = solve_qr24(self.samples)
            calibration_matrix(x)
            calibration_matrix(y)
            for metric, parameter in [('translation_rms_m', 'max_translation_rms_m'),
                                      ('linear_rms', 'max_linear_rms')]:
                limit = self.setting(parameter)
                if not 0 < limit < float('inf'):
                    raise ValueError(f'Set a positive acceptance limit for {parameter}. Measured: {metrics}')
                if metrics[metric] > limit:
                    raise ValueError(f'QR24 residual above {parameter}: {metrics}')
            path = Path(self.setting('calibration_file')).expanduser()
            data = {
                'method': 'QR24', 'units': 'm', 'base_frame': self.base_frame,
                'ee_frame': self.setting('ee_frame'), 'camera_frame': self.optical_frame,
                'T_ee_target': x.tolist(), 'T_base_camera': y.tolist(), 'residuals': metrics,
            }
            temporary_path = None
            try:
                with NamedTemporaryFile(mode='w', encoding='utf-8', dir=path.parent,
                                        delete=False) as stream:
                    temporary_path = Path(stream.name)
                    yaml.safe_dump(data, stream, sort_keys=False)
                os.replace(temporary_path, path)
            finally:
                if temporary_path is not None:
                    temporary_path.unlink(missing_ok=True)
            response.success = True
            response.message = f'Saved {path}. {metrics}\nT_ee_target:\n{x}\nT_base_camera:\n{y}'
            self.get_logger().info(response.message)
        except Exception as error:
            response.message = str(error)
        return response

    def reset(self, _request, response):
        self.samples.clear()
        self.optical_frame = None
        self.image_geometry = None
        response.success = True
        response.message = 'Calibration series cleared.'
        return response


def main(args=None):
    spin_camera(CalibrationNode, args)
