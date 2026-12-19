"""Calibrated RGB-only wrist camera shared by PBVS and IBVS."""
from collections import deque
import math
from typing import NamedTuple

import mujoco
import numpy as np

from .aruco_markers import ArucoTracker, TAGS
from .visual_servo import ImageObservation, OPTICAL, servo_mode


class Track:
    """Recent positions and a least-squares velocity in simulation time."""
    def __init__(self, window=4):
        self.samples = deque(maxlen=window)
        self.velocity = np.zeros(3)

    def add(self, t, pos, max_gap):
        if self.samples and t - self.samples[-1][0] > max_gap:
            self.samples.clear()
        self.samples.append((t, pos))
        times = np.array([s[0] for s in self.samples]) - t
        centered = times - times.mean()
        self.velocity = (centered @ np.array([s[1] for s in self.samples]) / (centered @ centered)
                         if len(times) > 1 else np.zeros(3))

    def estimate(self, t, max_age):
        if not self.samples or t - self.samples[-1][0] > max_age:
            return None
        stamp, pos = self.samples[-1]
        return pos + (t - stamp) * self.velocity, self.velocity


class MarkerDetection(NamedTuple):
    name: str
    tag_id: int
    corners: np.ndarray  # ordered pixel corners in this RGB frame
    used: bool


class WorkspaceVision:
    """Localize decoded object, tray and placement tags without target truth or RGB-D."""
    def __init__(self, robot, cfg):
        self.robot = robot
        model = robot.model
        self.name = cfg.get('camera', 'wrist_cam')
        self.servo_mode = servo_mode(cfg)
        self.ibvs_gain = float(cfg.get('ibvs_gain', 5.0))
        if self.servo_mode == 'ibvs' and not (math.isfinite(self.ibvs_gain) and self.ibvs_gain > 0):
            raise ValueError('vision.ibvs_gain must be finite and positive')
        self.image_observations = {}
        self.cam_id = model.camera(self.name).id
        cam_body = model.cam_bodyid[self.cam_id]
        tcp_body = model.site_bodyid[robot.ee_site_id]
        if (model.cam_mode[self.cam_id] != mujoco.mjtCamLight.mjCAMLIGHT_FIXED
                or model.body_weldid[cam_body] == 0
                or model.body_weldid[cam_body] != model.body_weldid[tcp_body]):
            raise ValueError('vision.camera must be rigidly attached to the TCP link')
        self.fovy = float(model.cam_fovy[self.cam_id])
        self.width = int(cfg.get('width', 960))
        self.height = int(cfg.get('height', 720))
        focal = self.height / (2 * math.tan(math.radians(self.fovy) / 2))
        principal = (np.array([self.width, self.height]) - 1) / 2
        self.tracker = ArucoTracker(focal, principal)
        side_normal = np.asarray(cfg.get('cube_side_normal_xy', [1., 0.]), dtype=float)
        if side_normal.shape != (2,) or not np.isclose(np.linalg.norm(side_normal), 1.):
            raise ValueError('vision.cube_side_normal_xy must be a horizontal unit vector')
        side_normal = np.r_[side_normal, 0.]
        up = np.array([0., 0., 1.])
        self._side_basis = np.column_stack((np.cross(up, side_normal), up, side_normal))
        self._slide_marker_z = float(cfg.get('slide_marker_z', .0006))
        self._place_marker_z = float(cfg.get('place_marker_z', -.0094))
        if not all(map(math.isfinite, (self._slide_marker_z, self._place_marker_z))):
            raise ValueError('vision fixture marker heights must be finite')
        self._slide_aux_offset = None
        if 'slide_aux_from_primary_xy' in cfg:
            xy = np.asarray(cfg['slide_aux_from_primary_xy'], dtype=float)
            if xy.shape != (2,) or not np.isfinite(xy).all():
                raise ValueError('vision.slide_aux_from_primary_xy must be finite [dx, dy]')
            self._slide_aux_offset = np.r_[xy, 0.]
        self.half_size = float(cfg.get('cube_half_size', .02))
        rate = float(cfg.get('rate_hz', 30.0))
        self.max_age = float(cfg.get('max_age_s', .13))
        self.occlusion_age = float(cfg.get('occlusion_age_s', .65))
        self.predict_age = float(cfg.get('predict_age_s', .08))
        self.loss_timeout = float(cfg.get('loss_timeout_s', 1.0))
        if not (all(math.isfinite(v) and v > 0 for v in
                    (rate, self.max_age, self.predict_age, self.occlusion_age, self.loss_timeout, self.half_size))
                and 1 / rate <= self.predict_age <= self.max_age <= self.occlusion_age < self.loss_timeout
                and 1 <= self.width <= model.vis.global_.offwidth
                and 1 <= self.height <= model.vis.global_.offheight):
            raise ValueError('Invalid workspace camera rate, image size, cube size, or loss timing')
        self.period = 1 / rate
        self.cube, self.slide = Track(), Track()
        self.place = None
        self.place_time = -math.inf
        self.frame_time = -math.inf
        self.next_frame = 0.0
        self.renderer = None  # No GL context until the first task update.
        self.rgb = None
        self.frame_markers = ()
        self.scene_option = mujoco.MjvOption()
        self.scene_option.geomgroup[3:] = 0  # Hide project collision/debug geometry.
        self.place_search_xy = None
        if 'place_search_xy' in cfg:
            xy = np.asarray(cfg['place_search_xy'], dtype=float)
            if xy.shape != (2,) or not np.isfinite(xy).all():
                raise ValueError('vision.place_search_xy must be finite [x, y]')
            self.place_search_xy = xy
        self.marker_to_goal = np.asarray(cfg.get('marker_to_goal_xy', [0., .06]), dtype=float)
        if self.marker_to_goal.shape != (2,) or not np.isfinite(self.marker_to_goal).all():
            raise ValueError('vision.marker_to_goal_xy must be finite [dx, dy]')
        if 'place_marker_xy' in cfg:
            xy = np.asarray(cfg['place_marker_xy'], dtype=float)
            if xy.shape != (2,) or not np.isfinite(xy).all():
                raise ValueError('vision.place_marker_xy must be finite [x, y]')
            # Scene setup only: the controller never reads the configured marker XY.
            model.geom('place_vision_marker').pos[:2] = xy

    def close(self):
        if self.renderer is not None:
            self.renderer.close()
            self.renderer = None

    def update(self):
        data = self.robot.data
        t = float(data.time)
        if t + 1e-9 < self.next_frame:
            return False
        self.next_frame = (math.floor((t + 1e-9) / self.period) + 1) * self.period
        self.frame_time = t
        if self.renderer is None:
            self.renderer = mujoco.Renderer(self.robot.model, self.height, self.width)
        r = self.renderer
        r.update_scene(data, camera=self.cam_id, scene_option=self.scene_option)
        self.rgb = r.render()
        rot = data.cam_xmat[self.cam_id].reshape(3, 3) @ OPTICAL
        origin = data.cam_xpos[self.cam_id]
        pixels = self.tracker.detect(self.rgb)
        horizontal = np.eye(3)
        poses = {}
        top, side, slide, place, slide_aux = TAGS
        for spec, basis, z in ((top, horizontal, None), (side, self._side_basis, None),
                               (slide, horizontal, self._slide_marker_z),
                               (place, horizontal, self._place_marker_z),
                               (slide_aux, horizontal, self._slide_marker_z)):
            if spec == slide_aux and self._slide_aux_offset is None:
                continue
            quad = pixels.get(spec.tag_id)
            if quad is not None:
                pose = self.tracker.measure(quad, spec.size, basis, rot, origin, plane_z=z)
                if pose is not None:
                    poses[spec.tag_id] = pose

        cube_tag = top if top.tag_id in poses else side
        used = set()
        cube_pose = poses.get(cube_tag.tag_id)
        if cube_pose is not None:
            offset = cube_pose.normal * (self.half_size + .0004)
            self.cube.add(t, rot @ cube_pose.center + origin - offset, self.max_age)
            self._store_corners('cube', cube_tag, t, rot, origin, cube_pose, offset)
            used.add(cube_tag.tag_id)
        slide_marker = slide if slide.tag_id in poses else slide_aux
        slide_pose = poses.get(slide_marker.tag_id)
        if slide_pose is not None:
            offset = np.zeros(3) if slide_marker == slide else self._slide_aux_offset
            # Both tags estimate one common tray reference, so switching IDs does not
            # introduce a fictitious jump in its position or velocity history.
            self.slide.add(t, rot @ slide_pose.center + origin - offset, self.max_age)
            self._store_corners('slide', slide_marker, t, rot, origin, slide_pose, offset)
            used.add(slide_marker.tag_id)
        place_pose = poses.get(place.tag_id)
        if place_pose is not None:
            # Calibrated displacement from the sticker to the desired cube center.
            offset = np.r_[self.marker_to_goal, self.half_size - .0006]
            self.place, self.place_time = rot @ place_pose.center + origin + offset, t
            self._store_corners('place', place, t, rot, origin, place_pose, -offset)
            used.add(place.tag_id)
        self.frame_markers = tuple(MarkerDetection(spec.name, spec.tag_id, pixels[spec.tag_id], spec.tag_id in used)
                                   for spec in TAGS if spec.tag_id in pixels)
        return True

    def _store_corners(self, key, spec, time, rot, origin, pose, offset):
        self.image_observations[key] = ImageObservation(
            f'{spec.name} #{spec.tag_id}', time, pose.corners, pose.offsets, rot, origin.copy(), offset)
