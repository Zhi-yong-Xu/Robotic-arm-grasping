"""抓取状态机，输出末端位姿，并用接触力反馈控制夹爪。"""
import math

import mujoco
import numpy as np

from .registry import task_registry
from .trajectory import TrajState
from .visual_servo import ImageReference


class BaseTask:
    def update(self, t, p_cur, q_cur) -> TrajState:
        raise NotImplementedError

    @property
    def payload_compensation_active(self) -> bool:
        """任务当前是否需要额外的物体重力前馈。"""
        return False

    @property
    def arm_integral_mode(self) -> str:
        """任务不使用分阶段积分时，保持控制器的普通积分行为。"""
        return "track"

    @property
    def done(self) -> bool:
        return False


@task_registry.register("panda_grasp")  # 保留三台机械臂配置中的历史任务名。
class PandaGraspTask(BaseTask):
    (MOVE_TO_INIT, MOVE_TO_CUBE_ABOVE, OPEN_GRIPPER, MOVE_TO_GRAB_HEIGHT,
     CLOSE_GRIPPER, VERIFY_GRASP, LIFT_CUBE, MOVE_TO_PLACE_ABOVE,
     MOVE_TO_PLACE_HEIGHT, RELEASE_CUBE, RETREAT, MOVE_BACK_TO_INIT,
     FINISHED, FAILED) = range(14)
    _GRIP_READY_RATIO = 0.90
    _LIFT_TRACK_FADE_M = 0.015
    _PHASE_NAMES = ("初始位姿", "抓取点上方", "张爪", "下降抓取", "闭爪", "确认抓取",
                    "抬升", "搬运", "下降放置", "释放", "垂直撤离", "返回初始位姿")

    def __init__(self, robot, cfg: dict, pickup=None, vision=None):
        self.robot = robot
        self.vision = vision
        self.pickup = pickup if pickup is not None and pickup.enabled else None
        self.track_xy_tol = float(cfg.get("track_xy_tol", 0.003))
        self.track_speed_tol = float(cfg.get("track_speed_tol", 0.018))
        self.min_pickup_speed = float(cfg.get("min_pickup_speed", 0.0))
        if not math.isfinite(self.min_pickup_speed) or self.min_pickup_speed < 0:
            raise ValueError("min_pickup_speed must be finite and nonnegative")
        if not all(math.isfinite(x) and x > 0 for x in (self.track_xy_tol, self.track_speed_tol)):
            raise ValueError("track_xy_tol and track_speed_tol must be finite and positive")
        m, d = robot.model, robot.data
        self.init_pos = np.asarray(cfg["init_pos"], dtype=float)
        self.place_pos = np.asarray(cfg["place_pos"], dtype=float) if vision is None else None
        quat = np.asarray(cfg["target_quat"], dtype=float)
        self.target_quat = quat / np.linalg.norm(quat)
        self.lift_h = float(cfg.get("safe_lift_height", 0.15))
        self.grab_h = float(cfg.get("grab_height", 0.0))
        self.pos_tol = float(cfg.get("pos_tol", 0.008))
        self.quat_tol = float(cfg.get("quat_tol", 0.08))
        self.wait_steps = int(cfg.get("gripper_wait_steps", 200))
        self.max_phase = int(cfg.get("max_steps_per_phase", 5000))
        self.lift_duration_steps = int(cfg.get("lift_duration_steps", 250))
        self.g_open = float(cfg.get("gripper_open", 0.04))
        self.g_close = float(cfg.get("gripper_close", 0.0))
        self.max_retry = int(cfg.get("max_grasp_retries", 3))

        def steps(seconds):
            return max(1, math.ceil(seconds / robot.dt))

        self.stable_steps = steps(float(cfg.get("grasp_stable_s", 0.05)))
        self.loss_steps = steps(float(cfg.get("grasp_loss_s", 0.05)))
        self.verify_timeout = self.stable_steps + steps(1.5)
        self.min_finger_force = float(cfg.get("min_finger_force", 0.5))
        self.grip_friction = float(cfg.get("grip_friction", 0.75))
        self.grip_safety_factor = float(cfg.get("grip_safety_factor", 1.5))
        self.grip_min_force = float(cfg.get("grip_min_force", 2.0))
        self.grip_max_force = float(cfg.get("grip_max_force", 80.0))
        if not (all(map(math.isfinite, (self.grip_friction, self.grip_safety_factor,
                                       self.grip_min_force, self.grip_max_force)))
                and self.grip_friction > 0 and self.grip_safety_factor >= 1
                and 0 < self.min_finger_force < self._GRIP_READY_RATIO * self.grip_min_force
                and self.grip_min_force <= self.grip_max_force):
            raise ValueError("夹持力参数无效：检查摩擦系数、安全系数和单指力上下限")
        self.max_slip = float(cfg.get("max_grasp_slip", 0.008))
        self.place_timeout = steps(float(cfg.get("place_timeout_s", 15.0)))
        self.place_speed = float(cfg.get("place_speed", 0.02))
        self.place_xy_tol = float(cfg.get("place_xy_tol", 0.012))
        self.max_place_depth = float(cfg.get("max_place_depth", 0.010))
        self.min_support_ratio = float(cfg.get("min_support_ratio", 0.9))
        self.max_support_ratio = float(cfg.get("max_support_ratio", 1.2))
        if not 0 < self.min_support_ratio < 1 < self.max_support_ratio < math.inf:
            raise ValueError("承托力比例上下限必须跨过 1，且都为正的有限数")
        self.place_still_speed = float(cfg.get("place_still_speed", 0.01))
        self.release_steps = steps(0.2)
        self.release_settle_steps = steps(0.1)

        self.cube_bid = m.body("cube").id
        jid = int(m.body_jntadr[self.cube_bid])
        if jid < 0 or m.jnt_type[jid] != mujoco.mjtJoint.mjJNT_FREE:
            raise ValueError("抓取物体 cube 必须使用 freejoint")
        qadr = int(m.jnt_qposadr[jid])
        rand_xy = float(cfg.get("randomize_xy", 0.0))
        if rand_xy > 0:
            d.qpos[qadr:qadr + 2] += np.random.uniform(-rand_xy, rand_xy, 2)

        finger_jids = [m.joint(name).id for name in cfg["finger_joints"]]
        self.finger_bids = tuple(int(m.jnt_bodyid[j]) for j in finger_jids)
        if len(self.finger_bids) != 2 or len(set(self.finger_bids)) != 2:
            raise ValueError("finger_joints 必须指定两个不同手指上的关节")
        self.gripper_ids = [m.actuator(name).id for name in cfg["gripper_actuators"]]
        if not self.gripper_ids or any(a < robot.n_arm for a in self.gripper_ids):
            raise ValueError("gripper_actuators 必须指定夹爪执行器，不能覆盖机械臂执行器")
        if not all(m.actuator_ctrllimited[a] for a in self.gripper_ids):
            raise ValueError("夹爪位置执行器必须设置 ctrlrange")
        self._gripper_ctrl_min = max(m.actuator_ctrlrange[a, 0] for a in self.gripper_ids)
        self._gripper_ctrl_max = min(m.actuator_ctrlrange[a, 1] for a in self.gripper_ids)
        if not self._gripper_ctrl_min < self.g_close < self.g_open <= self._gripper_ctrl_max:
            raise ValueError("夹爪 ctrlrange 必须包含开闭位置，并留出闭合预紧余量")
        self.ground_gid = m.geom(cfg.get("support_geom", "ground")).id
        self.cube_gids = set(np.flatnonzero(m.geom_bodyid == self.cube_bid))
        self._contact_force = np.zeros(6)
        self._cube_velocity = np.zeros(6)
        self._set_gripper(self.g_open)
        mujoco.mj_forward(m, d)

        self.phase = self.MOVE_TO_INIT
        self.step_in_phase = 0
        self.retries = 0
        self.failure_reason = None
        self._pos = self.init_pos.copy()
        self._quat = self.target_quat.copy()
        self._anchor = None
        self._grasp_ref = None
        self._pickup_offset = None
        self._vision_missing_since = None
        self._carried_observation = None
        self._visual_slip_since = None
        self._visual_slip_confirmed = False
        self._visual_tray_offset = None
        self._visual_tray_offset_time = -math.inf
        self._reacquire_pos = None
        self._released_at = math.inf
        self._visual_placement_confirmed = False
        self._twist_feedforward = None
        self._image_reference = None
        self._lift_expected_z = None
        self._lift_start_z = None
        self._lift_slide_xy = None
        self._lift_xy = None
        self._lift_clearance = 0.0
        self._stable = self._lost = 0
        self._support_seen = False

    def _visual_estimate(self, track):
        t = self.robot.data.time
        observation = track.estimate(t, self.vision.max_age)
        if observation is None:
            return None
        pos, vel = observation
        stamp = track.samples[-1][0]
        return (pos - max(0.0, t - stamp - self.vision.predict_age) * vel, vel)

    def _scene_cube(self):
        return self._visual_estimate(self.vision.cube)

    def _tcp_rotation(self):
        return self.robot.data.site_xmat[self.robot.ee_site_id].reshape(3, 3)

    def _cube_pos(self):
        if self.vision is not None:
            if self.phase in (self.LIFT_CUBE, self.MOVE_TO_PLACE_ABOVE, self.MOVE_TO_PLACE_HEIGHT):
                # Align pixels with the TCP at capture time. Between frames and during
                # occlusion propagate the last reliable cube-to-gripper transform by FK.
                rel = self._grasp_ref
                if self._carried_observation is not None:
                    stamp, measured = self._carried_observation
                    if self.robot.data.time - stamp <= self.vision.max_age:
                        rel = measured
                return self.robot.data.site_xpos[self.robot.ee_site_id] + self._tcp_rotation() @ rel
            observed = self._scene_cube()
            if observed is not None:
                return observed[0]
            if self._pickup_offset is not None:
                tray = self._visual_estimate(self.vision.slide)
                if tray is not None:
                    return tray[0] + self._pickup_offset
            return None
        return self.robot.data.xpos[self.cube_bid]

    def _cube_linear_velocity(self):
        if self.vision is not None:
            if self.phase in (self.LIFT_CUBE, self.MOVE_TO_PLACE_ABOVE, self.MOVE_TO_PLACE_HEIGHT):
                return self.robot.ee_twist()[:3]
            observed = self._scene_cube()
            return observed[1] if observed is not None else np.zeros(3)
        r = self.robot
        mujoco.mj_objectVelocity(r.model, r.data, mujoco.mjtObj.mjOBJ_BODY,
                                 self.cube_bid, self._cube_velocity, 0)
        return self._cube_velocity[3:]

    def _update_carried_vision(self, p_cur):
        samples = self.vision.cube.samples
        stamp = self.vision.frame_time
        if not samples or samples[-1][0] != stamp:
            return
        relative = self._tcp_rotation().T @ (samples[-1][1] - p_cur)
        slip = np.linalg.norm(relative - self._grasp_ref)
        if slip <= self.max_slip:
            self._carried_observation = (stamp, relative)
            self._visual_slip_since = None
            self._visual_slip_confirmed = False
        else:
            if self._carried_observation is not None and stamp - self._carried_observation[0] > self.vision.max_age:
                self._carried_observation = None
            if self._visual_slip_since is None or stamp - self._last_slip_frame > self.vision.max_age:
                self._visual_slip_since = stamp
            self._last_slip_frame = stamp
            self._visual_slip_confirmed = stamp - self._visual_slip_since >= 2 * self.vision.period - self.robot.dt

    def _slide_motion(self):
        if self.vision is not None:
            return self._visual_estimate(self.vision.slide)
        return self.pickup.position, self.pickup.velocity

    def _pickup_motion(self):
        cube = self._scene_cube()
        slide = self._slide_motion() if self.pickup is not None else None
        if self._pickup_offset is not None and slide is not None:
            return slide[0] + self._pickup_offset, slide[1]
        if cube is None:
            if (slide is not None and self._visual_tray_offset is not None
                    and self.robot.data.time - self._visual_tray_offset_time <= self.vision.occlusion_age):
                return slide[0] + self._visual_tray_offset, slide[1]
            return None
        pos, vel = cube
        # Reduce depth/pixel velocity noise when both observed objects move together.
        if slide is not None and np.linalg.norm(vel[:2] - slide[1][:2]) < 0.035:
            vel = .2 * vel + .8 * slide[1]
        return pos.copy(), vel

    def _track_pickup(self, height, *, finger_contact=False):
        if self.vision is not None:
            slide = self._slide_motion() if self.pickup is not None else None
            if self._pickup_offset is None and finger_contact and slide is not None:
                cube = self._scene_cube()
                if self._visual_tray_offset is not None and (
                        self.robot.data.time - self._visual_tray_offset_time <= self.vision.occlusion_age):
                    self._pickup_offset = self._visual_tray_offset.copy()
                elif cube is not None:
                    self._pickup_offset = cube[0] - slide[0]
            motion = self._pickup_motion()
            if motion is None:
                return
            target, velocity = motion
            if self.vision.servo_mode == 'ibvs':
                if slide is not None and (self._pickup_offset is not None or self._scene_cube() is None):
                    offset = self._pickup_offset
                    if offset is None:
                        offset = self._visual_tray_offset
                    obs = self.vision.image_observations.get('slide')
                    if offset is not None and obs is not None:
                        self._set_image_reference('slide', obs.marker_from_target - offset - [0, 0, height], velocity)
                else:
                    obs = self.vision.image_observations.get('cube')
                    if obs is not None:
                        self._set_image_reference('cube', obs.marker_from_target - [0, 0, height], velocity)
            target[2] += height
            self._pos = target
            if self.pickup is not None:
                self._twist_feedforward = np.r_[velocity[:2], np.zeros(4)]
            return
        if self._pickup_offset is None and finger_contact:
            # Follow the slide after contact instead of letting the fingers move their own target.
            self._pickup_offset = self._cube_pos() - self.pickup.position
        if self._pickup_offset is None:
            target = self._cube_pos().copy()
            velocity = self._cube_linear_velocity()
        else:
            target = self.pickup.position + self._pickup_offset
            velocity = self.pickup.velocity
        target[2] += height
        self._pos = target
        self._twist_feedforward = np.r_[velocity[:2], np.zeros(4)]

    def _lift_with_pickup(self, p_cur):
        """Match slide velocity during liftoff, then freeze XY as the cube clears it."""
        slide = self._slide_motion()
        if slide is None:
            # Arm and tactile feedback still lift vertically when the tray is occluded.
            if self._lift_xy is not None:
                self._pos[:2] = self._lift_xy
            return
        slide_xy = slide[0][:2]
        if self._lift_slide_xy is None:
            self._lift_xy = p_cur[:2].copy()
            self._lift_slide_xy = slide_xy.copy()
        self._lift_clearance = max(self._lift_clearance, self._cube_pos()[2] - self._lift_start_z)
        s = min(1.0, self._lift_clearance / self._LIFT_TRACK_FADE_M)
        follow = 1.0 - s * s * (3.0 - 2.0 * s)
        self._lift_xy += follow * (slide_xy - self._lift_slide_xy)
        self._lift_slide_xy[:] = slide_xy
        self._pos[:2] = self._lift_xy
        if follow > 0.0:
            self._twist_feedforward = np.r_[follow * slide[1][:2], np.zeros(4)]

    def _pickup_synchronized(self, p_cur):
        if self.pickup is None:
            return True
        position_error = self._pos[:2] - p_cur[:2]
        if self.vision is not None:
            motion = self._pickup_motion()
            if motion is None:
                return False
            cube_velocity = motion[1][:2]
        else:
            cube_velocity = self._cube_linear_velocity()[:2]
        velocity_error = cube_velocity - self.robot.ee_twist()[:2]
        return (np.linalg.norm(position_error) <= self.track_xy_tol
                and np.linalg.norm(velocity_error) <= self.track_speed_tol
                and np.linalg.norm(cube_velocity) >= self.min_pickup_speed)

    def _cube_relative_pos(self, p_cur):
        rotation = self._tcp_rotation()
        return rotation.T @ (self._cube_pos() - p_cur)

    @property
    def cube_weight(self):
        m = self.robot.model
        return float(m.body_mass[self.cube_bid] * np.linalg.norm(m.opt.gravity))

    @property
    def grip_force_target(self):
        """对称侧夹：两侧的切向摩擦力需要共同承担物体重量。"""
        return max(self.grip_min_force, self.grip_safety_factor * self.cube_weight
                   / (2 * self.grip_friction))

    @property
    def min_support_force(self):
        return self.min_support_ratio * self.cube_weight

    @property
    def max_support_force(self):
        return self.max_support_ratio * self.cube_weight

    def _set_gripper(self, val):
        self._gripper_ref = float(np.clip(val, self._gripper_ctrl_min, self._gripper_ctrl_max))
        self.robot.data.ctrl[self.gripper_ids] = self._gripper_ref

    def _regulate_grip(self, left_force, right_force, target):
        # 调整位置伺服的预紧指令，不改关节行程。两指机械耦合时仍取较弱一侧。
        error = target - min(left_force, right_force)
        # 接触明显不对称时，如果强侧已超限就卸力，不继续压弱侧。
        strong_side_margin = self.grip_max_force - max(left_force, right_force)
        rate = np.clip(0.010 * min(error, strong_side_margin), -0.12, 0.12)
        self._set_gripper(self._gripper_ref - self.robot.dt * rate)

    def _reached(self, p_cur, q_cur):
        if np.linalg.norm(p_cur - self._pos) > self.pos_tol:
            return False
        err = np.zeros(3)
        mujoco.mju_subQuat(err, self._quat, q_cur)
        return np.linalg.norm(err) < self.quat_tol

    def _contact_loads(self):
        """分别返回两指对方块的法向力，以及支撑面对方块的向上法向力。"""
        m, d = self.robot.model, self.robot.data
        left, right = self.finger_bids
        forces = [0.0, 0.0, 0.0]
        for i, contact in enumerate(d.contact):
            if contact.geom1 in self.cube_gids:
                other, normal_sign = contact.geom2, -1
            elif contact.geom2 in self.cube_gids:
                other, normal_sign = contact.geom1, 1
            else:
                continue
            body = m.geom_bodyid[other]
            if body == left or body == right:
                mujoco.mj_contactForce(m, d, i, self._contact_force)
                forces[int(body == right)] += self._contact_force[0]
            elif other == self.ground_gid:
                mujoco.mj_contactForce(m, d, i, self._contact_force)
                forces[2] += self._contact_force[0] * max(0.0, normal_sign * contact.frame[2])
        return forces

    def _next(self, phase=None):
        self.phase = self.phase + 1 if phase is None else phase
        self.step_in_phase = 0
        self._anchor = None
        self._stable = 0
        self._support_seen = False

    def _fail(self, reason, p_cur, q_cur, holding):
        self._image_reference = None
        self.failure_reason = reason
        self._twist_feedforward = None
        self._pos, self._quat = p_cur.copy(), q_cur.copy()
        if not holding:
            self._set_gripper(self.g_open)  # 中止时保留最后的夹持命令，避免自动卸力。
        self._next(self.FAILED)
        print(f"[GraspTask] 任务中止：{reason}；原位保持，停止搬运")

    def _retry(self, p_cur, q_cur, reason):
        self.retries += 1
        if self.retries >= self.max_retry:
            # 可能还有单侧接触，保持现场，不移动或自动松爪。
            self._fail(reason, p_cur, q_cur, holding=True)
        else:
            self._set_gripper(self.g_open)
            self._pickup_offset = None
            self._visual_tray_offset = None
            self._visual_tray_offset_time = -math.inf
            self._next(self.MOVE_TO_CUBE_ABOVE)
            print(f"[GraspTask] {reason}，重新定位 ({self.retries}/{self.max_retry})")

    def _supported_at_place(self, support):
        """方块中心在目标范围内，且由支撑面稳定承托。"""
        if not self.min_support_force <= support <= self.max_support_force:
            return False
        cube = self._cube_pos()
        if cube is None or self.place_pos is None:
            return False
        xy_error = np.linalg.norm(cube[:2] - self.place_pos[:2])
        if not xy_error <= self.place_xy_tol:
            return False
        return bool(np.linalg.norm(self._cube_linear_velocity()) <= self.place_still_speed)

    @property
    def placement_confirmed(self) -> bool:
        """记录本轮落点验收；腕部返回后可能看不到已放下的方块。"""
        if self.vision is not None:
            return self._visual_placement_confirmed
        return (self.phase in (self.RETREAT, self.MOVE_BACK_TO_INIT, self.FINISHED)
                and self._supported_at_place(self._contact_loads()[2]))

    def _place_tcp_xy(self):
        if self.vision is None or self._grasp_ref is None:
            return self.place_pos[:2]
        return self.place_pos[:2] - (self._tcp_rotation() @ self._grasp_ref)[:2]

    def _set_image_reference(self, name, marker_from_tcp, velocity):
        obs = self.vision.image_observations.get(name)
        if obs is not None and self.robot.data.time - obs.time <= self.vision.max_age:
            velocity = np.r_[velocity[:2], 0.] if self.pickup is not None else np.zeros(3)
            self._image_reference = ImageReference(obs, marker_from_tcp, velocity, self.vision.predict_age)

    def _track_place_image(self):
        if self.vision is not None and self.vision.servo_mode == 'ibvs':
            obs = self.vision.image_observations.get('place')
            if obs is not None:
                # Convert the designed marker-to-goal and held cube-to-TCP offsets
                # into a desired image feature; absolute target location cancels.
                self._set_image_reference('place', obs.marker_from_target + self.place_pos - self._pos,
                                          np.zeros(3))

    def _place(self, p_cur, q_cur, support):
        """逐步下降；触地后用承托反馈调整高度，不靠位置到位松爪。"""
        r = self.robot
        if self._anchor is None:
            self._anchor = p_cur.copy()
        z_min = self.place_pos[2] - self.max_place_depth
        z = self._anchor[2]
        if not self._support_seen and support >= max(0.05, 0.05 * self.cube_weight):
            self._support_seen = True
            # 跟踪存在滞后，先把期望高度改成当前实测高度，撤掉积累的下压指令。
            z = p_cur[2]
        if self._support_seen:
            # 接触后让支撑面逐步承担物体全重；力过大时向上卸载。
            goal = self.cube_weight
            relative_error = (support - goal) / max(1.0, self.cube_weight)
            z += r.dt * np.clip(0.004 * relative_error, -0.003, 0.015)
        else:
            # 接近预计的放置高度时减速，避免撞击支撑面。
            speed = self.place_speed if p_cur[2] > self.place_pos[2] + 0.025 else min(self.place_speed, 0.006)
            z -= r.dt * speed
        self._anchor[2] = max(z_min, z)
        self._pos = np.r_[self._place_tcp_xy(), self._anchor[2]]
        if not self._support_seen:
            self._track_place_image()

        if support < self.min_support_force and z < z_min and (p_cur[2] <= z_min + 0.001 or self._support_seen):
            self._fail("达到放置下降限制，但承托力不足", p_cur, q_cur, holding=True)
            return
        self._stable = self._stable + 1 if self._supported_at_place(support) else 0
        if self._stable >= self.stable_steps:
            print(f"[GraspTask] 放置面已承托方块 ({support:.2f} N)，开始松爪")
            self._release_ref = self._gripper_ref
            self._next(self.RELEASE_CUBE)

    def update(self, t, p_cur, q_cur) -> TrajState:
        self._twist_feedforward = None
        self._image_reference = None
        ph = self.phase
        carrying = ph in (self.LIFT_CUBE, self.MOVE_TO_PLACE_ABOVE, self.MOVE_TO_PLACE_HEIGHT)
        if self.vision is not None:
            new_frame = self.vision.update()
            if new_frame and carrying:
                self._update_carried_vision(p_cur)
            if new_frame and self.MOVE_TO_CUBE_ABOVE <= ph <= self.CLOSE_GRIPPER:
                cube, slide = self.vision.cube.samples, self.vision.slide.samples
                if cube and slide and cube[-1][0] == slide[-1][0] == self.vision.frame_time:
                    offset = cube[-1][1] - slide[-1][1]
                    if self._visual_tray_offset is None:
                        self._visual_tray_offset = offset
                    elif np.linalg.norm(offset - self._visual_tray_offset) < .012:
                        self._visual_tray_offset = .7 * self._visual_tray_offset + .3 * offset
                    else:
                        offset = None  # A partial detection must not refresh the occlusion timer.
                    if offset is not None:
                        self._visual_tray_offset_time = self.vision.frame_time
            if self.vision.place is not None and ph <= self.MOVE_TO_PLACE_ABOVE:
                self.place_pos = self.vision.place.copy()
            if new_frame and ph == self.RETREAT and self.vision.frame_time >= self._released_at:
                samples = self.vision.cube.samples
                if samples and samples[-1][0] == self.vision.frame_time:
                    self._visual_placement_confirmed = self._supported_at_place(self._contact_loads()[2])
        if ph in (self.FINISHED, self.FAILED):
            return self._trajectory()
        self.step_in_phase += 1
        phase_limit = self.place_timeout if ph == self.MOVE_TO_PLACE_HEIGHT else self.max_phase
        if self.step_in_phase > phase_limit:
            self._fail(f"{self._PHASE_NAMES[ph]}超时", p_cur, q_cur,
                       holding=carrying or ph in (self.CLOSE_GRIPPER, self.VERIFY_GRASP, self.RELEASE_CUBE))
            return self._trajectory()

        if self.vision is not None:
            if ph == self.MOVE_TO_CUBE_ABOVE and self._reacquire_pos is not None:
                self._pos = self._reacquire_pos
                if self._reached(p_cur, q_cur):
                    self._reacquire_pos = None
                return self._trajectory()
            needs_pickup = self.MOVE_TO_CUBE_ABOVE <= ph <= self.VERIFY_GRASP
            needs_place = ph == self.MOVE_TO_PLACE_ABOVE
            missing = ((needs_pickup and self._pickup_motion() is None) or
                       (needs_place and self.place_pos is None and self.vision.place_search_xy is None))
            if missing:
                self._pos = p_cur.copy()
                if self._vision_missing_since is None:
                    self._vision_missing_since = t
                if t - self._vision_missing_since >= self.vision.loss_timeout:
                    if (needs_pickup and ph >= self.MOVE_TO_GRAB_HEIGHT
                            and max(self._contact_loads()[:2]) < self.min_finger_force):
                        self._vision_missing_since = None
                        self._reacquire_pos = self.init_pos.copy()
                        self._reacquire_pos[:2] = p_cur[:2]
                        self._retry(p_cur, q_cur, "视觉目标丢失，抬高夹爪")
                    else:
                        self._fail("视觉目标丢失", p_cur, q_cur,
                                   holding=carrying or ph in (self.CLOSE_GRIPPER, self.VERIFY_GRASP))
                elif self.step_in_phase > 0:
                    self.step_in_phase -= 1
                return self._trajectory()
            self._vision_missing_since = None

        if carrying or ph in (self.CLOSE_GRIPPER, self.VERIFY_GRASP):
            left_force, right_force, support = self._contact_loads()
            min_force = min(left_force, right_force)
            target_force = self.grip_force_target
            if target_force > self.grip_max_force:
                self._fail(f"所需单指夹持力 {target_force:.2f} N 超过上限 {self.grip_max_force:.2f} N",
                           p_cur, q_cur, holding=ph != self.CLOSE_GRIPPER)
                return self._trajectory()
            if carrying:
                slip = np.linalg.norm(self._cube_relative_pos(p_cur) - self._grasp_ref)
                insufficient = min_force < max(self.min_finger_force, 0.5 * target_force)
                self._lost = self._lost + 1 if insufficient or slip > self.max_slip else 0
                if self._lost >= self.loss_steps or self._visual_slip_confirmed:
                    detail = "视觉持续检测到滑移" if self._visual_slip_confirmed else f"滑移 {1000 * slip:.1f} mm"
                    self._fail(f"夹持不稳（双指 {left_force:.2f}/{right_force:.2f} N，{detail}）",
                               p_cur, q_cur, holding=True)
                    return self._trajectory()
                self._regulate_grip(left_force, right_force, target_force)

        if ph == self.MOVE_TO_INIT:
            self._set_gripper(self.g_open)
            self._pos = self.init_pos.copy()
            if self._reached(p_cur, q_cur):
                self._next()

        elif ph == self.MOVE_TO_CUBE_ABOVE:
            self._set_gripper(self.g_open)
            if self.pickup is not None or self.vision is not None:
                self._track_pickup(self.lift_h)
            else:
                if self._anchor is None:
                    self._anchor = self._cube_pos() + np.array([0, 0, self.lift_h])
                self._pos = self._anchor
            if self._reached(p_cur, q_cur):
                self._next()

        elif ph == self.OPEN_GRIPPER:
            self._set_gripper(self.g_open)
            if self.pickup is not None or self.vision is not None:
                self._track_pickup(self.lift_h)
            if self.step_in_phase * self.robot.dt >= 0.1:
                self._next()

        elif ph == self.MOVE_TO_GRAB_HEIGHT:
            if self.pickup is not None or self.vision is not None:
                self._track_pickup(self.grab_h)
            else:
                if self._anchor is None:
                    self._anchor = self._cube_pos() + np.array([0, 0, self.grab_h])
                self._pos = self._anchor
            if self._reached(p_cur, q_cur) and self._pickup_synchronized(p_cur):
                self._next()

        elif ph == self.CLOSE_GRIPPER:
            if self.pickup is not None or self.vision is not None:
                self._track_pickup(self.grab_h,
                                   finger_contact=max(left_force, right_force) >= self.min_finger_force)
            blend = min(1.0, self.step_in_phase / self.wait_steps)
            self._set_gripper(self.g_open + (self.g_close - self.g_open) * blend)
            if min_force >= self.min_finger_force or self.step_in_phase >= self.wait_steps:
                self._next()

        elif ph == self.VERIFY_GRASP:
            if self.pickup is not None or self.vision is not None:
                self._track_pickup(self.grab_h,
                                   finger_contact=max(left_force, right_force) >= self.min_finger_force)
            force_ready = (min_force >= self._GRIP_READY_RATIO * target_force
                           and max(left_force, right_force) <= self.grip_max_force)
            self._stable = self._stable + 1 if force_ready else 0
            if self._stable >= self.stable_steps and self._cube_pos() is not None:
                self._grasp_ref = self._cube_relative_pos(p_cur)
                self._lift_start_z = self._cube_pos()[2]
                self._lift_expected_z = self._lift_start_z + 0.7 * self.lift_h
                self._lost = 0
                print(f"[GraspTask] 双指夹稳（{left_force:.2f}/{right_force:.2f} N，"
                      f"单指目标 {target_force:.2f} N），开始抬升")
                self._next()
            elif self.step_in_phase >= self.verify_timeout:
                self._retry(p_cur, q_cur, f"夹持力未稳定达标（双指 {left_force:.2f}/{right_force:.2f} N，"
                                         f"单指目标 {target_force:.2f} N）")
            else:
                self._regulate_grip(left_force, right_force, target_force)

        elif ph == self.LIFT_CUBE:
            if self._anchor is None:
                self._anchor = p_cur.copy()
            s = min(1.0, self.step_in_phase / self.lift_duration_steps)
            self._pos = self._anchor + np.array([0, 0, self.lift_h * (10*s**3 - 15*s**4 + 6*s**5)])
            if self.pickup is not None:
                self._lift_with_pickup(p_cur)
            if s >= 1.0 and self._reached(p_cur, q_cur):
                if self._cube_pos()[2] >= self._lift_expected_z and self._lost == 0:
                    self._next()
                elif self._cube_pos()[2] < self._lift_expected_z:
                    self._fail("夹爪升高，但方块未随动", p_cur, q_cur, holding=True)

        elif ph == self.MOVE_TO_PLACE_ABOVE:
            if self.place_pos is None:
                # Keep monitoring grip while moving the wrist to observe the placement marker.
                # The normal phase timeout bounds this search; a waypoint cannot trigger descent.
                self._pos = np.r_[self.vision.place_search_xy, self.init_pos[2]]
                return self._trajectory()
            self._pos = np.r_[self._place_tcp_xy(), self.place_pos[2] + self.lift_h]
            self._track_place_image()
            if self._reached(p_cur, q_cur):
                self._next()

        elif ph == self.MOVE_TO_PLACE_HEIGHT:
            self._place(p_cur, q_cur, support)

        elif ph == self.RELEASE_CUBE:
            blend = min(1.0, self.step_in_phase / self.release_steps)
            self._set_gripper(self._release_ref + (self.g_open - self._release_ref) * blend)
            if self.step_in_phase >= self.release_steps + self.release_settle_steps:
                self._released_at = t
                self._next()

        elif ph == self.RETREAT:
            self._set_gripper(self.g_open)
            self._pos = np.r_[self._place_tcp_xy(), self.place_pos[2] + self.lift_h]
            if self._reached(p_cur, q_cur):
                if self.vision is None or self.placement_confirmed:
                    self._next()
                elif self.step_in_phase * self.robot.dt >= self.vision.loss_timeout + self.lift_h / .065:
                    self._fail("撤离后相机未确认方块落在目标区", p_cur, q_cur, holding=False)

        elif ph == self.MOVE_BACK_TO_INIT:
            self._set_gripper(self.g_open)
            self._pos = self.init_pos.copy()
            if self._reached(p_cur, q_cur):
                print("[GraspTask] 抓放完成，已返回初始位姿")
                self._next()

        return self._trajectory()

    def _trajectory(self):
        return TrajState(self._pos.copy(), self._quat.copy(), None, None, None,
                         twist_feedforward=self._twist_feedforward, image_reference=self._image_reference)

    @property
    def payload_compensation_active(self) -> bool:
        # 夹稳后抬升、搬运时补偿；一进入下降放置就退出。
        return self.phase in (self.LIFT_CUBE, self.MOVE_TO_PLACE_ABOVE)

    @property
    def arm_integral_mode(self) -> str:
        if self.phase in (self.LIFT_CUBE, self.MOVE_TO_PLACE_ABOVE, self.MOVE_TO_PLACE_HEIGHT):
            return "track"
        if self.phase in (self.RELEASE_CUBE, self.RETREAT, self.MOVE_BACK_TO_INIT):
            # 仅在承托确认、进入 RELEASE_CUBE 后才逐渐卸掉积分力矩。
            return "decay"
        if self.phase == self.FAILED:
            return "hold"  # 原地保持时，不继续积累，也不突然撤掉承重力矩。
        return "reset"

    @property
    def done(self):
        return self.phase in (self.FINISHED, self.FAILED)

    @property
    def succeeded(self):
        return self.phase == self.FINISHED
