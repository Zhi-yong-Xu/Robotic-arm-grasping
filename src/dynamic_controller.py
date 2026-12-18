"""动力学控制器: 关节速度/加速度 -> 关节力矩, 提供 PD / DSC / 纯补偿三种实现。"""
import numpy as np

from .registry import dynamic_registry


class BaseDynamicController:
    """动力学控制器基类, compute 输入期望关节速度, 输出关节力矩。"""

    def __init__(self, robot, cfg: dict):
        self.robot = robot
        self.cfg = cfg
        # 配置负载质量，具体哪一步应用补偿由调用方决定。
        self.payload_mass = float(cfg.get("payload_mass", 0.0))
        self.g_vec = np.array([0.0, 0.0, -9.81])
        limit = cfg.get("tau_limit")
        self.tau_limit = None if limit is None else np.asarray(limit, dtype=float)
        if self.tau_limit is not None:
            if self.tau_limit.shape == () and self.tau_limit == 0:
                self.tau_limit = None  # 兼容原来用标量 0 表示不限幅的配置。
            elif (self.tau_limit.shape not in ((), (robot.n_arm,))
                  or not np.all(np.isfinite(self.tau_limit) & (self.tau_limit > 0))):
                raise ValueError("tau_limit 必须是正标量或每个机械臂关节的正力矩上限")

    def _limit_torque(self, tau):
        if self.tau_limit is not None:
            return np.clip(tau, -self.tau_limit, self.tau_limit)
        return tau

    def _calc_payload_torque(self, *, payload_enabled: bool) -> np.ndarray:
        """计算抓取物体重力在关节空间产生的力矩。
        
        公式: tau_payload = -J_linear^T * F_gravity
        """
        if not payload_enabled or self.payload_mass <= 0.0:
            return np.zeros(self.robot.n_arm)
            
        # 获取末端 site 的线速度雅可比矩阵 (3 x n_arm)
        J_lin = self.robot.ee_jacobian()[:3, :]
        
        # 物体受到的重力 (在世界坐标系下)
        F_gravity = self.payload_mass * self.g_vec
        
        # 映射到关节空间
        return -(J_lin.T @ F_gravity)

    def compute(self, dq_des, *, payload_enabled: bool = True, integral_mode: str = "track") -> np.ndarray:
        raise NotImplementedError


@dynamic_registry.register("pd")
class JointPDController(BaseDynamicController):
    """关节速度 PD 伺服: tau = Kp(dq_des - dq) + bias - passive, 无加速度前馈。"""

    def __init__(self, robot, cfg: dict):
        super().__init__(robot, cfg)
        self.kp = cfg["kp"]

    def compute(self, dq_des, *, payload_enabled: bool = True, integral_mode: str = "track") -> np.ndarray:
        """PD 速度误差项 + 重力/阻尼补偿 + 负载补偿, 可选力矩限幅。"""
        r = self.robot
        tau = self.kp * (dq_des - r.qvel_arm) + r.bias_torque - r.passive_torque
        
        # ★ 加上负载重力补偿
        tau += self._calc_payload_torque(payload_enabled=payload_enabled)
        
        return self._limit_torque(tau)


@dynamic_registry.register("dsc")
class DSCController(BaseDynamicController):
    """动态面速度反馈，可选关节速度误差积分和负载重力前馈。

    积分存储在关节力矩空间。用惯性矩阵缩放速度误差再累加，使积分增益
    与速度反馈增益的比例决定各关节大致相同的校正时间尺度。
    """

    def __init__(self, robot, cfg: dict):
        super().__init__(robot, cfg)
        self.dt = robot.dt
        self.filter_gain = cfg["filter_gain"]
        self.kd = cfg["kd"]
        self.alpha = np.zeros(robot.n_arm)
        self.ki = float(cfg.get("ki", 0.0))
        if not np.isfinite(self.ki) or self.ki < 0:
            raise ValueError("ki 必须是有限的非负数")
        self.integral_torque_limit = np.asarray(cfg.get("integral_torque_limit", 40.0), dtype=float)
        if (self.integral_torque_limit.shape not in ((), (robot.n_arm,))
                or not np.all(np.isfinite(self.integral_torque_limit) & (self.integral_torque_limit > 0))):
            raise ValueError("integral_torque_limit 必须是正标量或各关节的正力矩上限")
        release_time = float(cfg.get("integral_release_time_constant", 0.15))
        if not np.isfinite(release_time) or release_time <= 0:
            raise ValueError("integral_release_time_constant 必须为正的有限秒数")
        self._integral_decay = np.exp(-self.dt / release_time)
        self.integral_torque = np.zeros(robot.n_arm)

    def _update_integral(self, tau_base, scaled_velocity_error, mode):
        if self.ki == 0 or mode == "reset":
            self.integral_torque.fill(0.0)
        elif mode == "decay":
            self.integral_torque *= self._integral_decay
        elif mode == "track":
            increment = self.dt * self.ki * scaled_velocity_error
            if self.tau_limit is not None:
                # 只积分到总力矩余量；饱和时仍允许反向积分解除饱和。
                tau = tau_base + self.integral_torque
                increment = np.clip(increment, np.minimum(0.0, -self.tau_limit - tau),
                                    np.maximum(0.0, self.tau_limit - tau))
            self.integral_torque[:] = np.clip(self.integral_torque + increment,
                                              -self.integral_torque_limit, self.integral_torque_limit)
        elif mode != "hold":
            raise ValueError(f"未知的积分模式：{mode}")

    def compute(self, dq_des, *, payload_enabled: bool = True, integral_mode: str = "track") -> np.ndarray:
        """滤波加速度前馈、速度反馈、积分力矩及可选的负载重力前馈。"""
        r = self.robot
        dq_des = np.asarray(dq_des)
        d_alpha = self.filter_gain * (dq_des - self.alpha)
        self.alpha += d_alpha * self.dt

        mass_matrix = r.arm_mass_matrix()
        velocity_error = dq_des - r.qvel_arm
        tau = r.bias_torque - r.passive_torque
        tau += mass_matrix @ (d_alpha + self.kd * velocity_error)
        tau += self._calc_payload_torque(payload_enabled=payload_enabled)

        if self.ki:
            scaled_error = mass_matrix @ velocity_error if integral_mode == "track" else None
            self._update_integral(tau, scaled_error, integral_mode)
            tau += self.integral_torque
        return self._limit_torque(tau)
