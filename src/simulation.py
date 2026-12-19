"""仿真调度器: 组装组件并运行主循环。

每步流程:
  1. 抓放状态机 -> pos_des, quat_des，并更新夹爪指令
  2. 移动抓取速度前馈（若无则用观测器） -> twist_ref = [v_ref; w_ref]
  3. 运动学控制器: twist_ref + Kp·误差 -> 末端速度限幅 -> dq_des
  4. 动力学控制器: dq_des -> tau
  5. 更新滑台指令，写入力矩并步进
"""
from contextlib import nullcontext
import copy

import mujoco
import mujoco.viewer
import numpy as np

from .registry import (
    robot_registry, observer_registry,
    kinematic_registry, dynamic_registry, task_registry
)
from .utils import quat_to_euler
from .visualization import draw_scene
from .analysis import Recorder
from .pickup import MovingPickup
from .vision import WorkspaceVision
from .camera_preview import CameraPreview
from .visual_servo import CornerIBVS, servo_mode


class Simulator:
    """按配置从注册表创建各组件并驱动仿真主循环。"""

    def __init__(self, cfg: dict):
        self.cfg = cfg
        self.duration = cfg["simulation"].get("duration")

        robot_cfg = copy.deepcopy(cfg["robot"])
        robot_cfg["model_path"] = cfg["simulation"]["model_path"]
        self.robot = robot_registry.create(robot_cfg.pop("type"), cfg=robot_cfg)
        self.pickup = MovingPickup(self.robot, cfg["simulation"].get("moving_pickup", {}))

        vision_cfg = cfg.get("vision", {})
        self.servo_mode = servo_mode(vision_cfg)
        if self.servo_mode == 'ibvs' and not vision_cfg.get('enabled', False):
            raise ValueError('vision.servo_mode: ibvs requires vision.enabled: true')
        self.vision = WorkspaceVision(self.robot, vision_cfg) if vision_cfg.get("enabled", False) else None
        self.show_camera_preview = self.vision is not None and vision_cfg.get("show_preview", False)

        task_cfg = copy.deepcopy(cfg["task"])
        self.task = task_registry.create(
            task_cfg.pop("type"), robot=self.robot, cfg=task_cfg, pickup=self.pickup, vision=self.vision)

        obs_cfg = copy.deepcopy(cfg["observer"])
        self.observer = observer_registry.create(
            obs_cfg.pop("type"), cfg=obs_cfg, dt=self.robot.dt)

        kin_cfg = copy.deepcopy(cfg["kinematic_controller"])
        self.kin_ctrl = kinematic_registry.create(
            kin_cfg.pop("type"), cfg=kin_cfg, robot=self.robot)
        if self.servo_mode == 'ibvs':
            if not hasattr(self.kin_ctrl, 'image_servo'):
                raise ValueError('Selected kinematic controller does not support IBVS')
            self.kin_ctrl.image_servo = CornerIBVS(self.robot, self.vision)

        dyn_cfg = copy.deepcopy(cfg["dynamic_controller"])
        self.dyn_ctrl = dynamic_registry.create(
            dyn_cfg.pop("type"), cfg=dyn_cfg, robot=self.robot)

        log_cfg = cfg.get("logging", {})
        self.recorder = Recorder(log_cfg.get("sample_every", 10))
        self.plot_enabled = log_cfg.get("plot", True)

    def compute_arm_torque(self, dq_des):
        """按本步更新后的任务状态调度积分和可选的负载重力前馈。"""
        payload_enabled = self.task.payload_compensation_active
        integral_mode = self.task.arm_integral_mode
        return self.dyn_ctrl.compute(dq_des, payload_enabled=payload_enabled, integral_mode=integral_mode)

    def reference_twist(self, traj):
        """移动抓取时优先用任务速度，避免与观测器重复计入目标运动。"""
        truth = None
        if traj.vel_true is not None and traj.omega_true is not None:
            truth = np.concatenate([traj.vel_true, traj.omega_true])
        estimate = self.observer.update(traj.pos, traj.quat, truth)
        reference = estimate if traj.twist_feedforward is None else traj.twist_feedforward
        return reference, truth

    def step(self, tau):
        """在同一步推进滑台、机械臂执行器与自由方块的接触动力学。"""
        self.pickup.command()
        self.robot.step(tau)

    def run(self):
        try:
            self._run_viewer()
        finally:
            if self.vision is not None:
                self.vision.close()

    def _run_viewer(self):
        robot = self.robot

        camera_name = self.cfg['simulation'].get('viewer_camera', 'free')
        camera_id = None
        if camera_name not in (None, 'free'):
            camera_id = mujoco.mj_name2id(robot.model, mujoco.mjtObj.mjOBJ_CAMERA, camera_name)
            if camera_id < 0:
                raise ValueError(f'simulation.viewer_camera: 模型中没有相机 {camera_name!r}')

        preview_window = (CameraPreview(self.vision.name, self.servo_mode)
                          if self.show_camera_preview else nullcontext())
        with mujoco.viewer.launch_passive(robot.model, robot.data) as viewer, preview_window as preview:
            if camera_id is not None:
                with viewer.lock():
                    viewer.cam.fixedcamid = camera_id
                    viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FIXED

            t, step = 0.0, 0
            dt = robot.dt
            shown_frame = None

            while viewer.is_running():
                if self.duration is not None and t >= self.duration:
                    break

                robot.forward()
                p_cur, q_cur = robot.ee_pose()

                traj = self.task.update(t, p_cur, q_cur)
                twist_ref, twist_true = self.reference_twist(traj)
                kin_out   = self.kin_ctrl.compute(traj, twist_ref)
                if preview is not None and preview.is_open and shown_frame != self.vision.frame_time:
                    # Match feature diagnostics from this control step to its RGB exposure.
                    preview.show(self.vision.rgb, self.vision.frame_markers,
                                 getattr(self.kin_ctrl, 'image_feedback', None),
                                 frame_time=self.vision.frame_time, fovy=self.vision.fovy)
                    shown_frame = self.vision.frame_time
                tau       = self.compute_arm_torque(kin_out["dq"])

                self.recorder.maybe_record(
                    step, t, traj, p_cur, quat_to_euler(q_cur),
                    kin_out["err_p"], twist_ref, twist_true)   # ← 直接用 twist_true

                draw_scene(viewer, self.task, traj.pos)
                self.step(tau)
                viewer.sync()
                t += dt
                step += 1

        print("仿真已停止。")
        if self.plot_enabled and not self.recorder.empty:
            print("正在生成分析图表...")
            self.recorder.plot()
