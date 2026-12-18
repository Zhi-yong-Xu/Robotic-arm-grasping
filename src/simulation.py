"""仿真调度器: 组装组件并运行主循环。

每步流程:
  1. 抓放状态机 -> pos_des, quat_des，并更新夹爪指令
  2. 观测器 -> twist_ref = [v_ref; w_ref]（抓放配置使用零参考速度）
  3. 运动学控制器: twist_ref + Kp·误差 -> dq_des (含关节限速)
  4. 动力学控制器: dq_des -> tau
  5. 步进
"""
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


class Simulator:
    """按配置从注册表创建各组件并驱动仿真主循环。"""

    def __init__(self, cfg: dict):
        self.cfg = cfg
        self.duration = cfg["simulation"].get("duration")

        robot_cfg = copy.deepcopy(cfg["robot"])
        robot_cfg["model_path"] = cfg["simulation"]["model_path"]
        self.robot = robot_registry.create(robot_cfg.pop("type"), cfg=robot_cfg)

        task_cfg = copy.deepcopy(cfg["task"])
        self.task = task_registry.create(
            task_cfg.pop("type"), robot=self.robot, cfg=task_cfg)

        obs_cfg = copy.deepcopy(cfg["observer"])
        self.observer = observer_registry.create(
            obs_cfg.pop("type"), cfg=obs_cfg, dt=self.robot.dt)

        kin_cfg = copy.deepcopy(cfg["kinematic_controller"])
        self.kin_ctrl = kinematic_registry.create(
            kin_cfg.pop("type"), cfg=kin_cfg, robot=self.robot)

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

    def run(self):
        robot = self.robot

        with mujoco.viewer.launch_passive(robot.model, robot.data) as viewer:
            t, step = 0.0, 0
            dt = robot.dt

            while viewer.is_running():
                if self.duration is not None and t >= self.duration:
                    break

                robot.forward()
                p_cur, q_cur = robot.ee_pose()

                traj = self.task.update(t, p_cur, q_cur)

                if traj.vel_true is not None and traj.omega_true is not None:
                    twist_true = np.concatenate([traj.vel_true, traj.omega_true])
                else:
                    twist_true = None

                twist_ref = self.observer.update(traj.pos, traj.quat, twist_true)
                kin_out   = self.kin_ctrl.compute(traj, twist_ref)
                tau       = self.compute_arm_torque(kin_out["dq"])

                self.recorder.maybe_record(
                    step, t, traj, p_cur, quat_to_euler(q_cur),
                    kin_out["err_p"], twist_ref, twist_true)   # ← 直接用 twist_true

                draw_scene(viewer, self.task, traj.pos)
                robot.step(tau)
                viewer.sync()
                t += dt
                step += 1

        print("仿真已停止。")
        if self.plot_enabled and not self.recorder.empty:
            print("正在生成分析图表...")
            self.recorder.plot()
