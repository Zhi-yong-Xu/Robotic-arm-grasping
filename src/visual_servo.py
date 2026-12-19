"""Four-corner monocular IBVS in optical coordinates (+right, +down, +forward)."""
from dataclasses import dataclass

import mujoco
import numpy as np


# MuJoCo cameras have +up and look along -Z.
OPTICAL = np.diag([1., -1., -1.])


@dataclass(frozen=True)
class ImageObservation:
    marker: str  # display name of the physical tag
    time: float
    corners: np.ndarray  # four RGB corner rays scaled by fitted depth, in optical coordinates
    corner_offsets: np.ndarray  # corresponding known marker geometry in world axes
    rotation: np.ndarray  # optical to world, at exposure
    origin: np.ndarray  # optical center in world at exposure
    marker_from_target: np.ndarray  # marker offset from the tracked cube/goal, world axes


@dataclass(frozen=True)
class ImageReference:
    observation: ImageObservation
    marker_from_tcp: np.ndarray  # desired displacement, world axes
    target_velocity: np.ndarray  # used to compensate motion between images
    predict_age: float


@dataclass(frozen=True)
class ImageFeedback:
    observation: ImageObservation
    current: np.ndarray  # four corresponding normalized [x, y] pairs
    desired: np.ndarray

    @property
    def error(self):
        return self.current - self.desired


def servo_mode(cfg):
    mode = cfg.get('servo_mode', 'pbvs')
    if mode not in ('pbvs', 'ibvs'):
        raise ValueError("vision.servo_mode must be 'pbvs' or 'ibvs'")
    return mode


def point_features(point):
    """Normalized pixel coordinates (one corner)."""
    return point[..., :2] / point[..., 2:]


def interaction_matrix(point):
    return corner_interaction(point[None, :])


def corner_interaction(points):
    """Stack two image rows per corner; optical depth is a Jacobian coefficient only."""
    x, y = point_features(points).T
    iz = 1. / points[:, 2]
    L = np.zeros((len(points) * 2, 6))
    L[::2] = np.array([-iz, np.zeros_like(x), x*iz, x*y, -(1+x*x), y]).T
    L[1::2] = np.array([np.zeros_like(x), -iz, y*iz, 1+y*y, -x*y, -x]).T
    return L


class CornerIBVS:
    """Solve four-corner feedback for translation while regulating orientation separately."""
    def __init__(self, robot, vision):
        self.robot = robot
        self.cam_id = vision.cam_id
        self.gain = vision.ibvs_gain

    def compute_linear(self, ref, p_tcp, q_des, feedforward, w):
        d, cam = self.robot.data, self.cam_id
        origin = d.cam_xpos[cam]
        rot = d.cam_xmat[cam].reshape(3, 3) @ OPTICAL
        tcp_rot = d.site_xmat[self.robot.ee_site_id].reshape(3, 3)
        arm = origin - p_tcp

        obs = ref.observation
        age = np.clip(d.time - obs.time, 0., ref.predict_age)
        # Transport the last measured feature with wrist FK and a short target-motion prediction.
        # This uses the measured marker, never the planned target pose as the measurement.
        current = (obs.corners @ obs.rotation.T + (obs.origin - origin)
                   + age * ref.target_velocity) @ rot

        tcp_des = np.empty(9)
        mujoco.mju_quat2Mat(tcp_des, q_des)
        relative_rotation = tcp_des.reshape(3, 3) @ tcp_rot.T
        desired = (ref.marker_from_tcp - relative_rotation @ arm + obs.corner_offsets) @ (relative_rotation @ rot)
        if not (np.isfinite(current).all() and np.isfinite(desired).all()
                and min(current[:, 2].min(), desired[:, 2].min()) > .005):
            return None, None

        feedback = ImageFeedback(obs, point_features(current), point_features(desired))
        L = corner_interaction(current)
        Lv = .5 * (L[:, :3] + corner_interaction(desired)[:, :3])
        # The eight residuals are all image coordinates, with no independent depth error.
        rhs = -self.gain * feedback.error.ravel() - L[:, 3:] @ (rot.T @ w)
        v = np.linalg.lstsq(Lv, rhs, rcond=None)[0]
        return rot @ v + feedforward - np.cross(w, arm), feedback
