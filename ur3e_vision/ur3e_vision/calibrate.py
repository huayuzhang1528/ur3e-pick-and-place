"""Finds where the camera is, from one picture of a ChArUco board at a known place.

Lay the printed board flat on the table (or start the world `calibration`), then

    ros2 run ur3e_vision calibrate --board-pose X Y YAW

X, Y [m] and YAW [deg] are the centre of the board and the direction of its long edge in
the robot frame `base`. The lens data come from /camera/color/camera_info. The result is
written to config/camera.yaml, or to --out.
"""

import argparse

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

from .camera import Camera
from .settings import load_settings

SQUARES = (8, 5)
SQUARE = 0.050           # [m]
MARKER = 0.037           # [m]
BOARD_THICKNESS = 0.002  # [m]


def make_board():
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    if hasattr(cv2.aruco, 'CharucoBoard_create'):       # OpenCV 4.6, as in Ubuntu 24.04
        return cv2.aruco.CharucoBoard_create(*SQUARES, SQUARE, MARKER, dictionary)
    return cv2.aruco.CharucoBoard(SQUARES, SQUARE, MARKER, dictionary)


def draw_board(size):
    board = make_board()
    return board.draw(size) if hasattr(board, 'draw') else board.generateImage(size)


def find_corners(image):
    """Corners of the squares: where they are on the board [m], and in the image [px]."""
    board = make_board()
    if hasattr(cv2.aruco, 'CharucoDetector'):
        pixels, ids, _, _ = cv2.aruco.CharucoDetector(board).detectBoard(image)
        corners = board.getChessboardCorners()
    else:
        markers, marker_ids, _ = cv2.aruco.detectMarkers(image, board.dictionary)
        if marker_ids is None:
            return np.empty((0, 3)), np.empty((0, 2))
        _, pixels, ids = cv2.aruco.interpolateCornersCharuco(markers, marker_ids, image, board)
        corners = board.chessboardCorners
    if ids is None:
        return np.empty((0, 3)), np.empty((0, 2))
    return np.asarray(corners)[ids.ravel()].astype(np.float64), pixels.reshape(-1, 2).astype(np.float64)


def base_T_board(x, y, yaw_deg, top_z):
    """The board frame has its origin in the top left corner, x along the long edge,
    y down the picture and z into the table."""
    c, s = np.cos(np.radians(yaw_deg)), np.sin(np.radians(yaw_deg))
    T = np.eye(4)
    T[:3, :3] = [[c, s, 0], [s, -c, 0], [0, 0, -1]]
    corner_to_centre = np.array([SQUARES[0] * SQUARE / 2, SQUARES[1] * SQUARE / 2, 0])
    T[:3, 3] = np.array([x, y, top_z]) - T[:3, :3] @ corner_to_centre
    return T


def locate_board(image, K):
    """camera_T_board and the mean reprojection error [px]."""
    points, pixels = find_corners(image)
    if len(points) < 12:
        raise RuntimeError(f'only {len(points)} board corners found, need 12')
    ok, rvec, tvec = cv2.solvePnP(points, pixels, K, None)
    if not ok:
        raise RuntimeError('the board pose could not be computed')
    projected, _ = cv2.projectPoints(points, rvec, tvec, K, None)
    error = float(np.linalg.norm(projected.reshape(-1, 2) - pixels, axis=1).mean())
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = cv2.Rodrigues(rvec)[0], tvec.ravel()
    return T, error, len(points)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--board-pose', nargs=3, type=float, metavar=('X', 'Y', 'YAW'),
                        default=(0.0, -0.36, 180.0))
    parser.add_argument('--out', help='default: the camera_file of config/vision.yaml')
    args = parser.parse_args()
    settings = load_settings()

    rclpy.init()
    node = rclpy.create_node('calibrate')
    got = {}
    node.create_subscription(Image, '/camera/color/image_raw',
                             lambda m: got.__setitem__('image', m), qos_profile_sensor_data)
    node.create_subscription(CameraInfo, '/camera/color/camera_info',
                             lambda m: got.__setitem__('info', m), qos_profile_sensor_data)
    while len(got) < 2:
        rclpy.spin_once(node, timeout_sec=1.0)
    image = CvBridge().imgmsg_to_cv2(got['image'], 'bgr8')
    K = np.array(got['info'].k).reshape(3, 3)
    distortion = np.array(got['info'].d)
    if np.any(np.abs(distortion) > 1e-6):
        raise SystemExit('the picture is distorted: use a rectified image topic')

    camera_T_board, error, corners = locate_board(image, K)
    board = base_T_board(*args.board_pose, settings['table_z'] + BOARD_THICKNESS)
    camera = Camera(K, board @ np.linalg.inv(camera_T_board))
    out = args.out or settings['camera_file']
    camera.save(out, f'Written by calibrate: {corners} corners, reprojection error {error:.2f} px.')
    print(f'{corners} corners, reprojection error {error:.3f} px')
    print(f'camera at {np.round(camera.base_T_camera[:3, 3], 4).tolist()} m in base, saved to {out}')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
