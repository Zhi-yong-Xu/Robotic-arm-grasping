# MuJoCo 双指抓放：Franka Panda、KUKA iiwa14、UR3

三台机械臂共用同一套抓放状态机：从静止的自由方块取件，夹稳后抬升和搬运，确认地面承托后松爪。控制分为三层：**状态机给末端目标，微分逆运动学给关节速度，动态面控制给关节力矩**。夹爪由独立的双指接触力反馈控制。

[快速启动](#快速启动) · [演示视频](#演示视频) · [状态机切换图](#抓放状态机切换图) · [控制闭环框图](#控制闭环框图) · [如何修改 YAML](#如何修改-yaml) · [调试建议](#调试建议)

## 快速启动

在仓库根目录运行。示例环境为 Python 3.10、MuJoCo 3.11.0，图形界面需要可用的桌面环境。

```powershell
python -m pip install mujoco==3.11.0 numpy scipy pyyaml matplotlib

python main.py --config config/panda.yaml   # Panda：5 kg
python main.py --config config/kuka.yaml    # KUKA iiwa14：5 kg
python main.py --config config/ur3.yaml     # UR3：100 g
```

`python main.py` 默认运行 Panda。每次启动执行一轮抓放；`simulation.duration: null` 时窗口会保留，关闭窗口即可退出。直接打开模型 XML 不会启动项目控制器。

## 演示视频

| 机械臂 | 仿真方块质量 | 完整视频 |
| --- | ---: | --- |
| Franka Panda | 5 kg | [MP4 · 25.7 秒](docs/videos/panda-grasp-simulation.mp4) |
| KUKA iiwa14 | 5 kg | [MP4 · 27.2 秒](docs/videos/kuka-grasp-simulation.mp4) |
| UR3 | 100 g | [MP4 · 21.7 秒](docs/videos/ur3-grasp-simulation.mp4) |

视频显示任务阶段、双指法向力和地面承托力。青色方框是目标区域；松爪后，方块仍在目标容差内并由地面稳定承托时变为亮绿色。方块移出容差或离地会恢复青色。方框不参与碰撞。重量与性能数据仅代表本仿真，不是真机负载额定值。

## 理论与代码入口

**执行顺序：** [main.py](main.py) 解析 `--config` → [`load_config()`](src/config.py#L6) 加载 YAML → [Simulator.run()](src/simulation.py#L62) 更新 MuJoCo 状态 → 状态机输出末端目标及夹爪指令 → 运动学求期望关节速度 → 动力学求力矩 → [BaseRobot.step()](src/robot.py#L58) 写入执行器并步进。

### 抓放状态机切换图

**代码入口：** [`PandaGraspTask.update()`](src/task.py#L270)。`panda_grasp` 是历史注册名，Panda、KUKA 和 UR3 都用它。实线是正常抓放流程，虚线是重试或异常中止，框内英文与源码状态名一致。

```mermaid
flowchart TD
    INIT["MOVE_TO_INIT<br/>移动到初始位姿"]
    ABOVE["MOVE_TO_CUBE_ABOVE<br/>移动到方块上方"]
    OPEN["OPEN_GRIPPER<br/>张爪等待"]
    LOWER["MOVE_TO_GRAB_HEIGHT<br/>下降到抓取高度"]
    CLOSE["CLOSE_GRIPPER<br/>逐步闭爪"]
    VERIFY["VERIFY_GRASP<br/>用法向力反馈夹稳"]
    LIFT["LIFT_CUBE<br/>抬升方块"]
    CARRY["MOVE_TO_PLACE_ABOVE<br/>搬到放置点上方"]
    PLACE["MOVE_TO_PLACE_HEIGHT<br/>下降并确认承托"]
    RELEASE["RELEASE_CUBE<br/>逐步松爪"]
    RETREAT["RETREAT<br/>垂直撤离"]
    RETURN["MOVE_BACK_TO_INIT<br/>返回初始位姿"]
    DONE(["FINISHED · 完成"])
    FAIL(["FAILED · 中止"])

    INIT -->|初始位姿到位| ABOVE
    ABOVE -->|方块上方目标到位| OPEN
    OPEN -->|等待 0.1 s| LOWER
    LOWER -->|抓取位姿到位| CLOSE
    CLOSE -->|双指接触达阈值或闭爪斜坡结束| VERIFY
    VERIFY -->|双指法向力连续达标| LIFT
    LIFT -->|抬升完成且方块随动| CARRY
    CARRY -->|放置点上方目标到位| PLACE
    PLACE -->|位置、速度、承托连续达标| RELEASE
    RELEASE -->|松爪后等待稳定| RETREAT
    RETREAT -->|撤离位姿到位| RETURN
    RETURN -->|初始位姿到位| DONE

    VERIFY -.->|确认超时，仍可重试| ABOVE
    VERIFY -.->|确认失败次数达到上限| FAIL
    LIFT -.->|夹爪升到位但方块未随动| FAIL
    CARRY -.->|持续滑移或夹持力不足| FAIL
    PLACE -.->|已到下降限位但承托不足| FAIL
```

为便于读图，通用异常没有逐状态画出：**任一运行阶段超时**都会中止；抬升、搬运、下降放置三段都监测持续滑移或夹持力不足。闭爪、抓取确认及持物阶段若计算出的单指夹持力超过上限，也会中止；已持物时保留最后的夹爪指令。

| 阶段 | 切换依据 |
| --- | --- |
| `MOVE_TO_INIT` → `MOVE_TO_CUBE_ABOVE` → `OPEN_GRIPPER` | 到达初始位姿，再到方块上方；张爪等待 0.1 秒。 |
| `MOVE_TO_GRAB_HEIGHT` → `CLOSE_GRIPPER` → `VERIFY_GRASP` | 下降到抓取高度并满足位姿容差；闭爪指令按步线性变化。双指初步接触或闭合斜坡走完后，转入力反馈确认。 |
| `VERIFY_GRASP` → `LIFT_CUBE` | 双指法向力连续达标才抬升。确认超时会尝试重新定位，达到失败次数上限则中止。 |
| `LIFT_CUBE` → `MOVE_TO_PLACE_ABOVE` → `MOVE_TO_PLACE_HEIGHT` | 确认方块随夹爪升高，再横向搬运；监测夹持力与物体相对夹爪的滑移。 |
| `MOVE_TO_PLACE_HEIGHT` → `RELEASE_CUBE` | 下降到承托面，位置、速度和承托力连续达标才松爪，不靠末端 Z 到位直接松爪。 |
| `RELEASE_CUBE` → `RETREAT` → `MOVE_BACK_TO_INIT` → `FINISHED` | 逐步张爪，垂直撤离并回到初始位姿。抬升或搬运异常时进入 `FAILED`，保持最后的夹爪指令，不自动松爪。 |

当前抓取阶段进入时记录方块位置，不做移动目标跟踪。位姿到达由 [`_reached()`](src/task.py#L167) 判定；要修改状态切换规则，先看 `update()`，而不是修改力矩控制器。

### 控制闭环框图

机械臂走**位姿外环 → 关节速度内环 → 力矩执行器**；夹爪另走**双指法向力反馈 → 位置执行器**。状态机同时根据末端位姿、物体状态、夹持力和地面承托力决定何时切换阶段。

```mermaid
flowchart TD
    TASK["抓放状态机 + 夹持力反馈"]
    REF["NullObserver"]
    IK["位姿误差反馈 → 末端限速 → 阻尼最小二乘"]
    DSC["DSC 关节速度内环 + 积分"]
    ARM["机械臂力矩执行器"]
    GRIP["夹爪位置执行器"]
    SIM["MuJoCo · 机械臂、夹爪与自由方块"]

    TASK -->|末端目标位姿| IK
    REF -->|参考末端速度为零| IK
    IK -->|期望关节速度 dq_des| DSC
    DSC -->|关节力矩 tau_cmd| ARM
    TASK -->|夹爪位置参考| GRIP
    ARM --> SIM
    GRIP --> SIM
    TASK -.->|积分模式、可选负载前馈开关| DSC
    SIM -.->|当前末端位姿、雅可比| IK
    SIM -.->|实际关节速度、惯性与偏置等| DSC
    SIM -.->|末端位姿、方块状态、双指与地面接触力| TASK
```

实线是指令链，虚线是反馈和模式调度。调度入口是 [`Simulator.run()`](src/simulation.py#L62)，夹爪力反馈见 [`_regulate_grip()`](src/task.py#L159)，机械臂控制器的内部计算如下。公式用纯文本表示：`^T` 表示转置，`norm()` 表示欧氏范数，`clip(x, lo, hi)` 表示限幅；`dt` 是仿真步长，`k` 是当前步。

### 微分逆运动学：从末端位姿误差求关节速度

**代码入口：** [`VelocityPDController.compute()`](src/kinematic_controller.py#L89)；世界系姿态误差见 [`orientation_error_world()`](src/kinematic_controller.py#L20)，雅可比见 [`BaseRobot.ee_jacobian()`](src/robot.py#L71)。

```text
e_p = p_des - p_ee
e_R = rotvec(Q_des * inverse(Q_ee))
xi_cmd = limit_twist(xi_ref + kp * [e_p; e_R])
J_inv = J^T * solve(J * J^T + lambda_sq * I, I)
dq_des = J_inv * xi_cmd
```

`Q` 是 `[w, x, y, z]` 四元数，`*` 在姿态误差式中表示四元数乘法。将误差四元数从左侧乘到当前姿态可得到目标姿态；将其转成世界系旋转向量后，与世界系几何雅可比 `J` 一起使用。末端速度向量按 `[线速度; 角速度]` 排列。`limit_twist` 分别限制这两部分的范数，**不是关节限速**。三套抓放配置均用 [`NullObserver`](src/observer.py#L89)，所以 `xi_ref = 0`，运动仍由位姿误差驱动。

阻尼最小二乘用于减轻奇异位姿附近的速度放大。令 `sigma_min` 为 `J` 的最小奇异值：当 `sigma_min < dls_eps` 时，`lambda_sq = dls_lambda^2 * (1 - (sigma_min / dls_eps)^2)`；否则阻尼为零。设 `dls_lambda: 0.0` 会改用 NumPy 伪逆。当前 `k_manip: 0.0`，未启用可操作度零空间项。

### 动态面控制：从期望关节速度求关节力矩

**代码入口：** [`DSCController.compute()`](src/dynamic_controller.py#L114)；[`BaseRobot.arm_mass_matrix()`](src/robot.py#L84) 提供质量矩阵，[`BaseRobot.bias_torque`](src/robot.py#L45) 提供偏置力矩。

```mermaid
flowchart TD
    DES["期望关节速度 dq_des"]
    ACT["实际关节速度 dq"]
    FILT["一阶滤波器 · 取导数 d_alpha"]
    ERR["速度误差 e_v = dq_des - dq"]
    FB["速度比例反馈 kd * e_v"]
    MASS["相加后乘惯性矩阵 M_arm"]
    BIAS["机械臂偏置补偿 bias - passive"]
    PAY["物体重力前馈 tau_payload<br/>默认关闭"]
    BASE["合成基准力矩 tau_base"]
    ITERM["惯性加权速度误差积分 tau_I<br/>受模式和抗饱和约束"]
    MODE["状态机的积分模式"]
    LIMIT["基准力矩 + 积分力矩 → 总力矩限幅"]
    OUT["关节力矩指令 tau_cmd"]

    DES --> FILT --> MASS
    DES --> ERR
    ACT --> ERR
    ERR --> FB --> MASS --> BASE
    BIAS --> BASE
    PAY --> BASE
    ERR --> ITERM
    MODE -.->|清零、积分、衰减或冻结| ITERM
    BASE -.->|计算积分余量| ITERM
    BASE --> LIMIT --> OUT
    ITERM --> LIMIT
```

把接触等未单独建模的影响归入 `tau_ext`，机械臂侧的动力学可写为 `M_arm * ddq + bias = tau + passive + tau_ext`。控制器用 `bias - passive` 抵消已知项，再用 `M_arm` 把期望的加速度修正换算成力矩：

```text
e_v        = dq_des - dq
d_alpha    = filter_gain * (dq_des - alpha[k])
alpha[k+1] = alpha[k] + dt * d_alpha

tau_base   = bias - passive + M_arm * (d_alpha + kd * e_v) + tau_payload
tau_cmd    = clip(tau_base + tau_I[k+1], -tau_limit, tau_limit)
```

`dq` 是实际关节速度，`M_arm` 是 MuJoCo 质量矩阵的机械臂子块。`bias` 仍包含机械臂自身的重力、科氏和离心项，`passive` 是被动力矩。`d_alpha` 是速度指令一阶滤波器的导数，用作加速度项。

**物体重力、负载前馈和积分是三回事：** 方块质量在 XML 中，始终参与仿真；`payload_mass: 0.0` 只关闭额外的物体重力前馈。若设为正值，[`_calc_payload_torque()`](src/dynamic_controller.py#L30) 按 `tau_payload = -J_linear^T * (payload_mass * g_ff)` 计算，代码中的 `g_ff = [0, 0, -9.81]`。状态机只在抬升和横向搬运阶段允许这一前馈，下降放置时关闭。

**积分入口：** [`DSCController._update_integral()`](src/dynamic_controller.py#L97)；积分模式由 [`PandaGraspTask.arm_integral_mode`](src/task.py#L398) 通过 [`Simulator.compute_arm_torque()`](src/simulation.py#L56) 传入。

```text
delta_tau_I = dt * ki * M_arm * e_v
tau_I[k+1]  = clip(tau_I[k] + allowed(delta_tau_I), -I_limit, I_limit)
```

积分状态 `tau_I` 的单位是 N·m，`I_limit` 对应 `integral_torque_limit`。`allowed()` 是上式对抗饱和逻辑的简写：它按各关节剩余力矩限制增量，但允许反向积分退出饱和。夹稳前清零，抬升、搬运、下降放置时积分。松爪及回位阶段按 `exp(-dt / integral_release_time_constant)` 逐步卸载；任务中止时冻结。它校正负载造成的速度跟踪偏差，**不是**直接给末端位置误差加积分。

### 夹持与承托：分开确认“夹稳”和“放稳”

**夹持代码入口：** [`grip_force_target`](src/task.py#L142)、[`_contact_loads()`](src/task.py#L174) 和 [`_regulate_grip()`](src/task.py#L159)。理想对称侧夹由两指的摩擦力共同承担重量，力目标按每一指计算：

```text
W        = mass_cube * norm(gravity)
F_target = max(grip_min_force, grip_safety_factor * W / (2 * grip_friction))
```

Panda/KUKA 的 5 kg 方块目标为 **49.05 N/指**；UR3 的 100 g 方块受下限约束，目标为 **2 N/指**。若计算值超过 `grip_max_force`，任务中止而不是把目标截断后强行抬升。夹稳要求较弱一指至少达到目标的 90%、较强一指不超过上限，并持续 `grasp_stable_s`。力反馈调节的是位置执行器的预紧指令，`grip_friction` 用于估算夹持力，不会改变 MJCF 的物理接触摩擦系数。

**放置代码入口：** [`_place()`](src/task.py#L238) 先逐步下降，接触后用承托力微调高度；[`_supported_at_place()`](src/task.py#L220) 检查以下三项。

```text
norm(cube_xy - place_xy) <= place_xy_tol
norm(cube_linear_velocity) <= place_still_speed
min_support_ratio * W <= support_force <= max_support_ratio * W
```

三项连续达标 `grasp_stable_s` 后才进入松爪状态。松爪完成后，[`placement_confirmed`](src/task.py#L233) 继续检查实际状态，[`draw_scene()`](src/visualization.py#L35) 根据结果更新方框颜色。这不是简单地判断“方块是否在方框内”。

## 如何修改 YAML

先复制对应配置到 `config/` 再修改，例如 `Copy-Item config/panda.yaml config/panda-custom.yaml`，用 `python main.py --config config/panda-custom.yaml` 启动。例如，想让 Panda 每次从同一位置取件，并把放置点移到 Y = -0.25 m，只需在副本中修改已有的 `task` 区块：

```yaml
task:
  # 保留 task 下的其他字段，只替换以下两项
  randomize_xy: 0.0
  place_pos: [0.60, -0.25, 0.01]
```

不要把片段当成完整配置，也不要另建第二个 `task:`。要改其他机械臂，先从各自的配置复制；三台机器人的末端 site、关节顺序和安全高度不同。

| 配置 | 控制点 `ee_site` | 初始末端 `init_pos`（m） | `place_pos`（m） | `safe_lift_height`（m） |
| --- | --- | --- | --- | ---: |
| [Panda](config/panda.yaml) | `gripper` | `[0.60, 0.00, 0.25]` | `[0.60, -0.30, 0.01]` | 0.15 |
| [KUKA](config/kuka.yaml) | `tool0` | `[0.74, 0.00, 0.25]` | `[0.74, -0.30, 0.01]` | 0.15 |
| [UR3](config/ur3.yaml) | `grasp_tcp` | `[0.10, -0.34, 0.21]` | `[-0.10, -0.34, 0.01]` | 0.12 |

### 先改位置、重量或摆放容差

| 想改变什么 | 改哪里 | 注意事项 |
| --- | --- | --- |
| 放置位置 | `task.place_pos` | 前两项是世界系 X、Y；末项是名义放置高度，不是地面标高。平地上优先只改 X、Y，例如 Panda 从 `[0.60, -0.30, 0.01]` 改为 `[0.60, -0.25, 0.01]`。放置点和方框会一起移动。 |
| 方块起点与随机范围 | MJCF 中 `body name="cube"` 的 `pos`；`task.randomize_xy` | `randomize_xy` 是 X、Y 各自的初始随机偏移上限（m）；设为 `0` 固定开局位置，但方块仍可自由运动。 |
| 抬升或取件高度 | `task.safe_lift_height`、`task.grab_height` | 前者决定安全高度与抬升量，后者是抓取时相对方块中心的 Z 偏置（m）。增高前检查机械臂可达性。 |
| 初始位姿与抓取朝向 | `task.init_pos`、`task.target_quat`、`robot.initial_qpos` | `target_quat` 是非零的 `[w, x, y, z]`，代码会归一化。`initial_qpos` 是各关节初始角（rad），需与 `joint_names` 顺序及初始末端位姿匹配。不要在机器人之间直接复制初始角或四元数。 |
| 物体实际质量 | [Panda XML](model/panda/panda.xml#L257)、[KUKA XML](model/kuka/iiwa14.xml#L161) 或 [UR3 XML](model/ur3/ur3.xml#L208) 中 `cube` 的 `<geom mass="...">`（kg） | 保留 `<freejoint/>`。若要做对照，可在模型原目录复制 XML 并在 YAML 改 `simulation.model_path`，以保留相对的网格和 include 路径。不要用 `payload_mass` 代替真实质量。 |

### 再调抓取、放置或控制参数

| YAML 区块与参数 | 含义和修改建议 |
| --- | --- |
| `simulation.model_path`、`duration` | 配置放在 `config/` 时，相对模型路径以仓库根目录为基准。`duration` 为仿真秒数，设得太短会在放置前结束。 |
| `robot` 与 `task.type` | `robot.type`、`joint_names` 和 `ee_site` 需与模型匹配；前 `len(joint_names)` 个执行器必须是机械臂的力矩执行器，且顺序与 `joint_names` 一致；夹爪执行器排在其后。`task.type` 保留 `panda_grasp`。 |
| `task.finger_joints`、`gripper_actuators`、`gripper_open`、`gripper_close` | 指定两个手指关节和夹爪位置执行器。开闭参考值以 m 为单位；必须满足执行器 `ctrlrange` 下限 < `gripper_close` < `gripper_open` <= 上限，以保留闭合预紧余量。KUKA 和 UR3 各用一个执行器带动联动双指。 |
| `task.pos_tol`、`quat_tol`、`gripper_wait_steps`、`max_steps_per_phase` | 末端到位的距离（m）及角误差（rad）；闭合斜坡和普通阶段超时用步数。缩小容差可能导致到位超时。夹爪抓不住时，不要先放宽容差。 |
| `task.lift_duration_steps` | 抬升目标使用五次多项式过渡，默认持续 250 步；这是目标的过渡时间，实际抬升还需等待末端到位并确认方块随动。 |
| `task.grip_friction`、`grip_safety_factor`、`grip_min_force`、`grip_max_force` | 定义单指目标的摩擦估计、安全系数和力范围（N）。默认 `grip_friction: 0.75`、`grip_safety_factor: 1.5`、下限 `2.0` N；Panda/KUKA 上限 `80.0` N，UR3 为 `8.0` N。不能只提高上限就假定执行器有足够力。 |
| `task.grasp_stable_s`、`grasp_loss_s`、`max_grasp_slip`、`max_grasp_retries` | 源码缺省值依次为 `0.05` s、`0.05` s、`0.008` m、`3`。用于连续达标、防掉落和失败重试；可显式加到 `task`。 |
| `task.place_xy_tol`、`place_still_speed`、`min_support_ratio`、`max_support_ratio` | 源码缺省值依次为 `0.012` m、`0.01` m/s、`0.9`、`1.2`。调整放置验收条件，而不仅是方框大小。 |
| `task.place_speed`、`place_timeout_s`、`max_place_depth`、`support_geom` | 源码缺省值依次为 `0.02` m/s、`15` s、`0.010` m、`ground`。下降更慢时要留足放置超时；`support_geom` 必须是 XML 中承担放置承托的几何体名称。 |
| `observer.type` | 当前保持 `none`，即参考末端速度为零。改观测器并不会把静态抓放变成移动抓取。 |
| `kinematic_controller.kp`、`ee_vel_limit`、`dls_lambda`、`dls_eps` | `kp` 决定位姿误差转成末端速度的比例；速度上限按 `[m/s, rad/s]` 填写。接近奇异时优先检查可达性与初始姿态，再调阻尼。保留 `type: velocity_pd`、`k_manip: 0.0` 可复现默认控制设置；`damping` 是遗留键，当前控制器不读取。 |
| `dynamic_controller.filter_gain`、`kd`、`ki` | 分别控制滤波、关节速度反馈和积分。`ki: 0.0` 可用于无积分对照；默认使用 `type: dsc`。不要用积分增益解决目标不可达或夹爪打滑。 |
| `dynamic_controller.tau_limit`、`integral_torque_limit`、`integral_release_time_constant`、`payload_mass` | 总力矩和积分力矩上限都可用正标量或按关节顺序的列表（N·m）；卸载时间常数以秒计，前馈质量以 kg 计。保持 `payload_mass: 0.0` 可复现默认的物体重力前馈关闭策略。 |
| `logging.sample_every`、`plot` | 每隔指定仿真步数采样；设 `plot: true` 可在 Viewer 关闭后查看跟踪诊断图。 |

## 调试建议

1. **先固定起点。** 设 `task.randomize_xy: 0.0`，保留其余默认参数跑一轮。再一次只改一个参数或一组 X、Y 坐标。
2. **未夹稳就中止：** 先看控制台的双指法向力，确认抓取高度、双侧接触与物体质量；检查执行器的 `forcerange` 以及目标是否超过 `grip_max_force`。
3. **抬升或搬运超时：** 先检查目标是否可达，以及是否触碰环境或触发力矩限幅。对比积分前后时保持质量、物体起点、前馈和其余增益不变。
4. **方块落地但方框没变绿：** 查看是否已完成松爪，核对物体中心距离、速度和对应 `support_geom` 的承托力。不要为变色单独放宽判定。
