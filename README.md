# MuJoCo 双指抓取与放置

**Franka Panda · KUKA iiwa14 · UR3 · 双指抓放仿真**

Panda、KUKA iiwa14 和 UR3 共用一套抓放状态机，在 MuJoCo 中完成夹取、抬升、搬运、放置与回位。Panda 和 KUKA 默认抓放 5 kg 方块，UR3 默认抓放 100 g 方块。夹爪根据方块重量计算目标夹持力，机械臂以微分逆运动学跟踪末端位姿，并通过关节速度误差积分校正负载造成的偏差。演示中开启积分，关闭物体重力前馈（`payload_mass: 0.0`）。

[视频演示](#视频演示) · [快速启动](#快速启动) · [放置区与判定](#放置区与判定) · [代码架构](#代码架构) · [参数配置](#参数配置) · [抓放状态机](#抓放状态机) · [控制公式](#控制公式) · [仿真验证](#仿真验证)

## 视频演示

| 机械臂 | 方块质量 | 时长 | 视频 |
| --- | --- | --- | --- |
| Franka Panda | 5 kg | 25.7 秒 | [观看完整视频（MP4）](docs/videos/panda-grasp-simulation.mp4) |
| KUKA iiwa14 | 5 kg | 27.2 秒 | [观看完整视频（MP4）](docs/videos/kuka-grasp-simulation.mp4) |
| UR3 | 100 g | 21.7 秒 | [观看完整视频（MP4）](docs/videos/ur3-grasp-simulation.mp4) |

三段视频均用当前配置在 MuJoCo 中录制（1280 × 720，30 fps）。画面同步显示全景、夹爪特写、任务阶段、双指法向力与地面承托力。放置方框在松爪后确认放置成功时由青色变为亮绿色，片尾保留放置结果。

## 快速启动

以下命令在项目根目录的 PowerShell 中执行。演示已在 Python 3.10 和 MuJoCo 3.11.0 环境验证，图形运行需要能打开 MuJoCo Viewer 的桌面环境。

```powershell
python -m pip install mujoco==3.11.0 numpy scipy pyyaml matplotlib

# Panda：5 kg 方块抓放
python main.py --config config/panda.yaml

# KUKA iiwa14：5 kg 方块抓放
python main.py --config config/kuka.yaml

# UR3：100 g 方块抓放
python main.py --config config/ur3.yaml
```

每次启动自动执行一轮抓放，控制台会报告夹稳、承托确认、回位完成或任务中止。`simulation.duration` 设置 Viewer 的仿真运行时长；设为 `null` 则一直运行到关闭窗口。

直接运行 `python main.py` 默认启动 Panda 抓放。仅用 MuJoCo Viewer 打开 XML 不会执行项目的抓放状态机；请用上述 `main.py` 命令。

```powershell
# 无需打开 Viewer，运行抓放回归测试
python -m unittest discover -s tests -v
```

## 放置区与判定

Panda、KUKA iiwa14 和 UR3 启动后，Viewer 会在地面上绘制目标方框。方框中心取各自 YAML 的 `task.place_pos` 的 X、Y 坐标；修改这两个值，放置点与方框会一起移动。

| 方框颜色 | 含义 |
| --- | --- |
| **青色** | 标出目标区域，当前尚未确认放置成功。 |
| **亮绿色** | 已松爪，方块中心与目标的水平距离不超过 `place_xy_tol`（默认 12 mm）、方块速度足够低，且地面承托力达标。 |

绿色表示当前状态：如果方块被抬离地面或被推到容差外，方框会恢复青色。方框只用于显示，不参与碰撞；是否放置成功以状态机的中心距离、速度和承托力判定为准，而不是只看方块是否落在方框内。

## 代码架构

```mermaid
flowchart LR
    C["YAML"] --> S["Simulator"]
    S --> T["抓放状态机"]
    T -->|末端目标位姿| K["微分逆运动学"]
    K -->|期望关节速度| D["DSC 与速度误差积分"]
    T -->|积分模式| D
    D -->|关节力矩| M["MuJoCo"]
    T -->|夹爪位置指令| M
    M -->|方块位姿与接触力| T
    M -->|末端位姿与雅可比| K
    M -->|关节速度与动力学量| D
```

| 入口与模块 | 职责 |
| --- | --- |
| [main.py](main.py)、[src/config.py](src/config.py)、[src/registry.py](src/registry.py) | 读取命令行和 YAML，按 `type` 从注册表选用组件。 |
| [src/simulation.py](src/simulation.py)、[src/robot.py](src/robot.py) | 调度仿真循环，读取状态与动力学量，将指令写入执行器并推进仿真。 |
| [src/task.py](src/task.py) | 生成末端位姿目标、调节夹爪、检测滑移和支撑承托、调度积分状态。 |
| [src/visualization.py](src/visualization.py) | 绘制放置方框和末端目标点，并根据状态机的放置判定更新颜色。 |
| [src/kinematic_controller.py](src/kinematic_controller.py)、[src/dynamic_controller.py](src/dynamic_controller.py) | 解算期望关节速度，计算关节力矩。 |
| [src/observer.py](src/observer.py)、[src/trajectory.py](src/trajectory.py) | 定义末端目标状态和参考速度接口。抓放配置用 `observer.type: none`，参考速度为零。 |
| [model/](model/)、[tests/](tests/)、[docs/videos/](docs/videos/) | 机器人及场景模型、无界面回归测试、抓放录屏。 |

每个仿真步先更新 MuJoCo 的位姿与接触量，再由状态机和控制器生成指令。夹爪指令由状态机写入位置执行器，机械臂指令由动力学控制器写入关节力矩执行器。

## 参数配置

`config/` 按机械臂命名：

| 配置 | 运行内容 |
| --- | --- |
| [`panda.yaml`](config/panda.yaml) | Panda 方块抓放 |
| [`kuka.yaml`](config/kuka.yaml) | KUKA iiwa14 方块抓放 |
| [`ur3.yaml`](config/ur3.yaml) | UR3 方块抓放 |

三套抓放配置共享 `task.type: panda_grasp`。`config/` 下的 `simulation.model_path` 可以写成相对于项目根目录的路径。

| YAML 区块 | 主要参数 |
| --- | --- |
| `simulation` | `model_path` 指定 MJCF 场景，`duration: null` 由 Viewer 窗口控制退出。 |
| `robot` | `type` 指定机器人，`joint_names` 的顺序与机械臂执行器一致，`ee_site` 为末端控制点，`initial_qpos` 为初始关节角（rad）。 |
| `task` | 指定初始与放置位姿、手指关节和执行器、抓稳与承托阈值。 |
| `observer` | `type: none` 提供零参考末端速度，运动学控制仍使用位姿误差。 |
| `kinematic_controller` | `type: velocity_pd`，`kp: 5.0`，`ee_vel_limit: [0.1, 1.5]` 分别限制线速度和角速度范数（m/s、rad/s）。`dls_lambda: 0.01`、`dls_eps: 0.001` 用于近奇异阻尼，`k_manip: 0.0` 关闭可操作度优化。 |
| `dynamic_controller` | `type: dsc`，`filter_gain`、`kd`、`ki` 分别控制滤波、速度反馈和积分。`tau_limit` 与 `integral_torque_limit` 可用标量或按关节顺序的列表表示（N·m）。 |
| `logging` | `sample_every` 设置记录间隔（仿真步），`plot: true` 在退出后显示诊断图。 |

| 参数 | Panda | KUKA iiwa14 | UR3 |
| --- | --- | --- | --- |
| MJCF 场景 | [panda.xml](model/panda/panda.xml) | [iiwa14.xml](model/kuka/iiwa14.xml) | [ur3.xml](model/ur3/ur3.xml) |
| 方块质量 | `5.0` kg | `5.0` kg | `0.1` kg |
| `robot.ee_site` | `gripper` | `tool0` | `grasp_tcp` |
| `task.finger_joints` | `finger_joint1`, `finger_joint2` | `gripper_joint1`, `gripper_joint2` | `joint7`, `joint8` |
| `task.gripper_actuators` | `finger1_act`, `finger2_act` | `gripper`，两指联动 | `gripper`，两指联动 |
| `task.place_pos`（m） | `[0.6, -0.3, 0.01]` | `[0.74, -0.3, 0.01]` | `[-0.10, -0.34, 0.01]` |
| `task.randomize_xy`（m） | `0.03` | `0.02` | `0.012` |
| `dynamic_controller.kd` / `ki` | `250` / `500` | `100` / `250` | `100` / `250` |
| `dynamic_controller.tau_limit`（N·m） | 每关节 `100` | 第二关节 `150`，其余 `100` | 每关节 `50` |

三套配置均使用 `filter_gain: 20.0`、`integral_release_time_constant: 0.15` 和 `payload_mass: 0.0`。`integral_torque_limit` 在 Panda 和 KUKA 上为 `40.0` N·m，在 UR3 上为 `10.0` N·m。改变方块实际质量时，修改 MJCF 中 `cube` 的 `<geom mass="…">`，保留 `freejoint`。夹持目标按模型质量与重力计算，并受各自配置的单指力上限限制。UR3 的默认力上限为 `8.0` N/指，不使用 Panda 和 KUKA 的 5 kg 设置。

### 常用任务参数

以下参数写在 `task:` 下，表中数值以 Panda 和 KUKA 为例。只在源码中提供的字段可省略，省略时取 [src/task.py](src/task.py) 的默认值。

| 用途 | 参数与当前值 |
| --- | --- |
| 目标位姿 | `init_pos` 为末端初始位置，`place_pos` 为放置参考位置，`target_quat` 按 `[w, x, y, z]` 排列。修改 `place_pos` 的 X/Y 可改变搬运距离。 |
| 抓取与抬升 | `grab_height: 0.0` m 是相对方块中心的偏置，`safe_lift_height: 0.15` m，`lift_duration_steps: 250`。 |
| 到位与超时 | `pos_tol: 0.008` m，`quat_tol: 0.08` rad，`max_steps_per_phase: 5000` 步，放置下降单独使用 `place_timeout_s: 15.0` s。 |
| 夹爪行程指令 | `gripper_open` 为 Panda `0.04` m、KUKA `0.044` m，`gripper_close: 0.0` m，`gripper_wait_steps: 200` 为闭合斜坡步数。 |
| 夹持力 | `grip_friction: 0.75`、`grip_safety_factor: 1.5`、`grip_min_force: 2.0` N、`grip_max_force: 80.0` N、`min_finger_force: 0.5` N。 |
| 夹稳和滑移 | `grasp_stable_s: 0.05` s，`grasp_loss_s: 0.05` s，`max_grasp_slip: 0.008` m，`max_grasp_retries: 3` 为确认抓取失败的累计上限。 |
| 放置承托 | `support_geom: ground`，`place_speed: 0.02` m/s，`max_place_depth: 0.010` m，`min_support_ratio: 0.9`，`max_support_ratio: 1.2`，`place_xy_tol: 0.012` m，`place_still_speed: 0.01` m/s。 |

## 抓放状态机

| 状态 | 动作与切换条件 |
| --- | --- |
| `MOVE_TO_INIT` → `MOVE_TO_CUBE_ABOVE` | 到达初始位姿后，将末端移到方块上方的安全高度，两段运动各自检查末端位置和姿态误差。 |
| `OPEN_GRIPPER` → `MOVE_TO_GRAB_HEIGHT` | 张爪保持 0.1 s，再下降到方块中心加 `grab_height`，到位后开始闭爪。 |
| `CLOSE_GRIPPER` | 逐步闭爪。双指均接触到阈值，或闭合斜坡结束，进入抓取确认。 |
| `VERIFY_GRASP` | 调节夹持力。双指力都达到单指目标的 90%，且均未超过上限，持续 `grasp_stable_s` 后抬升。确认超时会重定位，达到失败上限则中止。 |
| `LIFT_CUBE` | 用五次曲线 $10s^3-15s^4+6s^5$ 生成抬升参考。曲线结束、末端到位、方块抬高至少 `0.7 × safe_lift_height`，且无待确认的夹持丢失时，进入搬运。 |
| `MOVE_TO_PLACE_ABOVE` | 移动到 `place_pos + [0, 0, safe_lift_height]`，到位后下降。 |
| `MOVE_TO_PLACE_HEIGHT` | 减速下降。触地后按支撑力调整高度。承托力处在方块重量的 90%–120% 之间，方块速度和 XY 位置偏差同时达标，连续保持 `grasp_stable_s` 后松爪。 |
| `RELEASE_CUBE` → `RETREAT` → `MOVE_BACK_TO_INIT` | 约 0.2 s 内逐步松爪，等待约 0.1 s，再垂直撤离并返回初始位姿。 |
| `FINISHED` / `FAILED` | 到达初始位姿后结束。所需夹持力超限、阶段超时、持续滑移或夹持不足时可进入 `FAILED`，已持物时保持当时的夹爪指令。 |

搬运期间持续检查方块在夹爪坐标系中的相对位移。滑移超限，或较弱一指的力低于 `max(min_finger_force, 0.5 × 单指目标力)`，连续达到 `grasp_loss_s` 时中止搬运。末端位姿容差用于决定是否进入下一阶段，反馈控制在到位前持续工作。

## 控制公式

### 微分逆运动学

记末端当前位置和四元数为 $p,Q$，期望值为 $p_d,Q_d$。世界坐标系下的位置与姿态误差为

$$
e_p=p_d-p,\qquad Q_e=Q_d\otimes Q^{-1},\qquad e_R=\operatorname{rotvec}(Q_e).
$$

误差四元数从左侧作用，满足 $Q_e\otimes Q=Q_d$。几何雅可比 $J$ 以线速度、角速度为行序。先分别限制指令的线速度和角速度范数，再解出期望关节速度

$$
\xi_{\mathrm{cmd}}=\operatorname{limit}\!\left(\xi_{\mathrm{ref}}+K_p\begin{bmatrix}e_p\\e_R\end{bmatrix}\right),\qquad
\dot q_d=J^\top\left(JJ^\top+\lambda^2 I\right)^{-1}\xi_{\mathrm{cmd}}.
$$

在当前抓放配置中 $\xi_{\mathrm{ref}}=0$。设 $\sigma_{\min}$ 为最小奇异值，$\epsilon$ 对应 `dls_eps`。当启用阻尼且 $\sigma_{\min}<\epsilon$ 时，$\lambda^2=\lambda_0^2[1-(\sigma_{\min}/\epsilon)^2]$，$\lambda_0$ 对应 `dls_lambda`。离开近奇异区时 $\lambda^2=0$。`dls_lambda: 0.0` 使用 NumPy 伪逆。

### 动态面控制与关节速度积分

记 $e_v=\dot q_d-\dot q$，$M_a$ 为 MuJoCo 质量矩阵的机械臂子块，$h_a$ 为机械臂的偏置力矩，$\tau_{\mathrm{passive}}$ 为机械臂的被动力矩。滤波器、基准力矩和总输出为

$$
\begin{aligned}
\dot\alpha_k &= k_f(\dot q_{d,k}-\alpha_k), & \alpha_{k+1} &= \alpha_k+\Delta t\,\dot\alpha_k,\\
\tau_{\mathrm{base},k} &= h_{a,k}-\tau_{\mathrm{passive},k}+M_{a,k}(\dot\alpha_k+K_d e_{v,k})+\tau_{\mathrm{payload},k},\\
\tau_{\mathrm{cmd},k} &= \operatorname{clip}_{\pm\tau_{\max}}\!\left(\tau_{\mathrm{base},k}+\tau_{I,k+1}\right).
\end{aligned}
$$

两套抓放配置均令 $\tau_{\mathrm{payload},k}=0$。可选的负载前馈为 $-J_v^\top(m_{\mathrm{ff}}\mathbf g)$，配置正的 `payload_mass` 后仅在抬升、搬运状态生效。偏置项 $h_a$ 仍含机械臂自身的重力、科氏和离心项。

积分的状态量 $\tau_I$ 以关节力矩表示，按实际关节速度误差累计

$$
\begin{aligned}
\Delta\tau_{I,k} &= \Delta t\,K_i M_{a,k}e_{v,k},\\
\tau_{I,k+1} &= \operatorname{clip}_{\pm\tau_{I,\max}}\!\left(\tau_{I,k}+\Delta\tau_{I,k}^{\mathrm{allowed}}\right).
\end{aligned}
$$

$\Delta\tau_{I,k}^{\mathrm{allowed}}$ 根据每个关节的总力矩余量限制。总力矩饱和时，积分仍可以向退出饱和的方向更新。夹稳前积分清零，抬升、搬运和下降时持续积分。确认支撑面承托后，积分力矩每步乘以 $\exp(-\Delta t/T_{\mathrm{release}})$ 逐步卸载。任务失败时冻结积分。

### 重量驱动的夹持力

双指侧夹用对称摩擦模型估算所需的单指法向力。设方块重量为 $W$、有效摩擦系数为 $\mu_{\mathrm{eff}}$、安全系数为 $S$，目标为

$$
W=m_{\mathrm{cube}}\lVert\mathbf g\rVert,\qquad
F_{\mathrm{target}}=\max\!\left(F_{\min},\frac{S\,W}{2\mu_{\mathrm{eff}}}\right).
$$

方块质量和重力取自 MuJoCo。默认 $S=1.5$、$\mu_{\mathrm{eff}}=0.75$，5 kg 方块的**单指目标为 49.05 N**，夹稳判定下限约为 44.15 N/指。控制器使用双指法向力反馈调节位置执行器的预紧指令，以较弱的一指为跟踪依据，同时限制较强一指的力。

## 仿真验证

在 MuJoCo 3.11.0 中固定随机种子为 `0`，保持 5 kg 方块与 `payload_mass: 0.0`，只切换关节速度积分。下表的抬升耗时从进入抬升状态算到进入搬运状态，放置偏差为结束时方块中心到目标的水平距离。

| 机器人 | 关闭积分（`ki: 0.0`） | 开启积分（当前配置） |
| --- | --- | --- |
| Panda | 方块抬高 14.24 cm，末端位置误差 11.23 mm，抬升超时 | 1.79 s 后进入搬运，完成抓放，最终放置偏差 0.78 mm |
| KUKA iiwa14 | 方块抬高 13.36 cm，末端位置误差 16.73 mm，抬升超时 | 1.94 s 后进入搬运，完成抓放，最终放置偏差 0.20 mm |

复现对照时，可在 `config/` 下复制一份待测配置，将副本的 `ki` 改为 `0.0`，并对两套配置使用同一个随机种子。下例运行 Panda 原始配置，将最后一个参数换成配置副本即可重跑。

```powershell
python -c "import numpy as np, main; np.random.seed(0); main.main()" --config config/panda.yaml
```

七项无界面回归测试覆盖 Panda 和 KUKA 的 100 g 轻载与 5 kg 重载、UR3 的 100 g 轻载，以及多组初始位置、夹持力设定与不足保护、滑移、超时、抗积分饱和和承托后松爪。放置方框的检查覆盖三台机械臂，验证了方框跟随配置目标、正确放置后变绿，以及方块离地或超出位置容差后取消确认。

Panda 指垫与方块使用独立接触对，缩小重载时的接触穿透。固定种子 `0`、5 kg 方块的完整抓放中，手指与方块最大接触穿透约为 0.70 mm。回归测试要求 Panda 在上述载荷和初始位置下的最大穿透小于 1 mm。表中数据来自固定初始条件下的仿真对照。双指接触力、位置精度与控制增益均为当前仿真设置；真机实拍和硬件性能数据待补充。
