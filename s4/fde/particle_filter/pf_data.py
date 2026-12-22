# Daniel Choate 
# Real data implementation for bayesian filter
# VTTI Airfield at KBCB in blacksburg, VA

import numpy as np
import cv2
from im_proj_utils import load_topic, load_cam_calib, quat_to_roll_pitch, cam_rotation, ground_homography, read_frame, topdown_warp
FPS = 59.9985            # forward camera video frame rate
H_CAM = 1.871 + 0.063    # camera height above ground [m], from /tf_static

class RunwayLog:
    """
    Runway realtime data log:
    Currently for KBCB in blackburg VA
    """
    def __init__(self, t_start, hz, n_steps, xrange, yrange, res):
        self.t_start = t_start          # Starting time 
        self.hz = hz                    # Freqency
        self.dt = 1/self.hz             # Delta t timestep
        self.n_steps = n_steps          # Number of timesteps
        self.xrange = xrange            # Range of x distance (meters) for im projection
        self.yrange = yrange            # Range of y distance (meters) for im projection
        self.res = res                  # Satellite image resolution (meters/pixel)
        self.t = t_start + self.dt * np.arange(n_steps)   # step times, video time [s]
        self.load_data()
        self.build_tops()
        self.build_ds()

    def load_data(self):
        """ 
        Camera intrinsics + per frame absolute timesteps
        """
        self.K, self.D, _ = load_cam_calib()
        self.cam_t = load_topic("gstd__camera_forward__sample_info")["timestamp"].values # (N_frames,) [s]

        # INS attitude (imu/data, ~100 Hz, GPS-aided stand-in)
        ins = load_topic("novatel__oem7__imu__data")
        self.ins_t = ins["timestamp"].values                                         # (N_ins,) [s]
        self.roll, self.pitch = quat_to_roll_pitch(ins[["orientation.x", "orientation.y",
                                              "orientation.z", "orientation.w"]].values)   # (N_ins,), (N_ins,) [rad]

        # INS ground speed (inspva, ~50 Hz, GPS-aided stand-in)
        pva = load_topic("novatel__oem7__inspva")
        self.pva_t = pva["timestamp"].values                                         # (N_pva,) [s]
        self.speed = np.hypot(pva["east_velocity"], pva["north_velocity"]).values    # (N_pva,) [m/s]


    def build_tops(self):
        """
        Top-down ground patch at each step time, using INS roll/pitch at the frame time.
        """
        d = np.deg2rad(-2.05) # -2.9 -1.98                     # pitch offset (mount + grade), hardcoded for 410-481 s
        psi = np.deg2rad(-1.27)   # 0    -1.27  -1.74            # yaw mount offset (camera turned right), from 435 s frame
        Ry = np.array([[np.cos(d), 0, np.sin(d)], [0, 1, 0], [-np.sin(d), 0, np.cos(d)]])
        Rz = np.array([[np.cos(psi), -np.sin(psi), 0], [np.sin(psi), np.cos(psi), 0], [0, 0, 1]])
        R_mount = Rz @ Ry
        self.tops, self.valids = [], []            # n_steps x (n_rows, n_cols, 3), n_steps x (n_rows, n_cols) bool
        for t in self.t:
            idx = int(round(t * FPS))              # video frame index
            tc = self.cam_t[idx]                   # absolute frame time [s]
            r = np.interp(tc, self.ins_t, self.roll)
            p = np.interp(tc, self.ins_t, self.pitch)
            H = ground_homography(self.K, cam_rotation(r, p, R_mount), H_CAM)   # (3, 3)
            img = cv2.undistort(read_frame(idx), self.K, self.D)               # (2048, 2448, 3) These dims might be off actually...
            self.tops.append(topdown_warp(img, H, self.xrange, self.yrange, self.res))
            # Valid-pixel mask: warp all-ones; < 1 where bilinear sampling touched the black fill outside the image
            ones = np.ones(img.shape[:2], np.float32)
            self.valids.append(topdown_warp(ones, H, self.xrange, self.yrange, self.res) > 0.999)


    def build_ds(self):
        """
        Distance travelled into each step [m]: mean INS ground speed over [t_k - dt, t_k) times dt.
        """
        t_abs = self.cam_t[np.round(self.t * FPS).astype(int)]          # (n_steps,) absolute step times [s]
        self.ds = np.array([self.speed[(self.pva_t >= ta - self.dt) & (self.pva_t < ta)].mean() * self.dt
                            for ta in t_abs])                         # (n_steps,) [m]


    def __len__(self):
        return self.n_steps

    def __getitem__(self, k):
        """
        Measurement at step k: top-down patch (n_rows, n_cols, 3), valid-pixel mask (n_rows, n_cols) bool,
        distance moved into step k [m].
        """
        return self.tops[k], self.valids[k], self.ds[k]

    