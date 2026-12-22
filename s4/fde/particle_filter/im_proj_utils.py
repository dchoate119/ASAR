# Daniel Choate 
# Data loading from ROS bag 

import os

import cv2
import numpy as np
import pandas as pd
import yaml

RAW_DIR = "/home/daniel-choate/Datasets/VTTI_airfield/raw/MSNV_0000_0000_0_250804_1830_00156"
PARQUET_DIR = os.path.join(RAW_DIR, "parquet")
CAM_FORWARD_YAML = "/home/daniel-choate/SurfNav4UAS_Data/config/camera_forward.yaml"
CAM_FORWARD_MP4 = os.path.join(RAW_DIR, "video", "MSNV_0000_0000_0_250804_1830_00156_camera_forward.mp4")

# Body (x fwd, y left, z up) -> optical (x right, y down, z fwd); columns = optical axes in body.
# Equals the camera_forward_optical quaternion in /tf_static.
R_SWAP = np.array([[0, 0, 1],
                   [-1, 0, 0],
                   [0, -1, 0]], dtype=float)


def load_topic(name):
    """Read one exported topic from the raw parquet folder.

    name : file name without extension, e.g. "novatel__oem7__imu__data_raw"
    Returns a pandas DataFrame.
    """
    return pd.read_parquet(os.path.join(PARQUET_DIR, name + ".parquet"))


def load_cam_calib(path=CAM_FORWARD_YAML):
    """Read a ROS camera_info YAML.

    Returns K (3x3), D (distortion coefficients, OpenCV order), (width, height).
    """
    with open(path) as f:
        c = yaml.safe_load(f)
    K = np.array(c["camera_matrix"]["data"]).reshape(3, 3)
    D = np.array(c["distortion_coefficients"]["data"])
    return K, D, (c["image_width"], c["image_height"])


def quat_to_roll_pitch(q):
    """Roll and pitch from a ROS quaternion (x, y, z, w), same convention as accel_to_roll_pitch.

    q : (N, 4). Assumes R = Rz(yaw) Ry(pitch) Rx(roll).
    Returns roll, pitch in radians.
    """
    x, y, z, w = np.asarray(q, dtype=float).T
    roll = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x**2 + y**2))
    pitch = np.arcsin(np.clip(2 * (w * y - z * x), -1, 1))
    return roll, pitch


def cam_rotation(roll, pitch, R_mount=np.eye(3)):
    """World -> camera rotation R_cw, with yaw = 0.

    World: level, x along heading, y left, z up. Camera: optical frame.
    R_body = Ry(pitch) Rx(roll); R_cw = (R_body R_mount R_SWAP)^T.
    """
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    return (Ry @ Rx @ R_mount @ R_SWAP).T


def ground_homography(K, R_cw, h):
    """Homography from ground plane (X, Y, 1) [m] to undistorted pixels.

    Camera center at C = (0, 0, h) in the world frame; ground is z = 0.
    H = K [r1 r2 t], t = -R_cw C.
    """
    t = -R_cw @ np.array([0.0, 0.0, h])
    return K @ np.column_stack([R_cw[:, 0], R_cw[:, 1], t])


def read_frame(idx, path=CAM_FORWARD_MP4):
    """Read frame idx from a video as RGB."""
    cap = cv2.VideoCapture(path)
    cap.set(cv2.CAP_PROP_POS_FRAMES, idx)
    ok, img = cap.read()
    cap.release()
    if not ok:
        raise IndexError(f"could not read frame {idx}")
    return cv2.cvtColor(img, cv2.COLOR_BGR2RGB)


def topdown_warp(img_undist, H, x_range, y_range, res):
    """Warp an undistorted image onto a top-down ground grid.

    x_range : (x_min, x_max) forward [m];  y_range : (y_min, y_max) left [m];  res : m per output pixel.
    Output row 0 = x_max (far), column 0 = y_max (left), so the image reads as viewed from above, heading up.
    """
    (x_min, x_max), (y_min, y_max) = x_range, y_range
    n_rows = int(round((x_max - x_min) / res))
    n_cols = int(round((y_max - y_min) / res))
    # (col, row, 1) -> ground (X, Y, 1)
    M = np.array([[0, -res, x_max],
                  [-res, 0, y_max],
                  [0, 0, 1]], dtype=float)
    # H @ M maps output pixels -> source pixels, so sample with WARP_INVERSE_MAP
    return cv2.warpPerspective(img_undist, H @ M, (n_cols, n_rows),
                               flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP)

