# MuJoCo 视觉抓放：PBVS 与 IBVS

用安装在机械臂末端的**单目 RGB 相机**跟踪往复滑台上的方块，在方块仍在运动时抓取，再运送到由相机定位的放置区。项目支持 **Franka Panda、KUKA iiwa14 和 UR3**。两种视觉伺服共用相机、标记、状态机和机械臂控制器，只需修改一个 YAML 字段即可切换。

## 演示：同一场景，两种视觉伺服

| 机械臂 | 仿真方块质量 | PBVS（左）与 IBVS（右） |
| --- | ---: | --- |
| Franka Panda | 5 kg | [观看并排对比](docs/videos/panda-pbvs-vs-ibvs.mp4) |
| KUKA iiwa14 | 5 kg | [观看并排对比](docs/videos/kuka-pbvs-vs-ibvs.mp4) |
| Universal Robots UR3 | 100 g | [观看并排对比](docs/videos/ur3-pbvs-vs-ibvs.mp4) |

每段视频都是两次完整的 MuJoCo 仿真。两侧使用相同模型、滑台配置和初始随机种子；**上半部分是供观看的场景视角，下半部分是控制器实际收到的腕部 RGB 画面**。PBVS 侧可看参与定位的标记；IBVS 侧还显示四角误差、当前角点（白色菱形／橙色方框）和目标角点（青色十字）。旁栏同时显示闭爪时的物块速度和地面承托力。放置框由青色变绿，表示松爪后的落点已经通过验收。视频中的质量是仿真参数，不代表真机额定负载。

## 快速启动

在仓库根目录安装依赖并启动。录制与验证环境使用 Python 3.10、MuJoCo 3.11.0；运行图形窗口需要支持 OpenGL 的桌面环境。

```shell
python -m pip install mujoco==3.11.0 numpy scipy pyyaml matplotlib "opencv-python>=4.8"

python main.py --config config/panda.yaml   # Panda：默认 IBVS
python main.py --config config/kuka.yaml    # KUKA：默认 IBVS
python main.py --config config/ur3.yaml     # UR3：默认 PBVS
```

要在同一台机械臂上比较两种方法，只修改对应 `config/<机械臂>.yaml` 里已有的 `vision.servo_mode`，保留其他字段，保存后用相同命令重启：

```yaml
vision:
  enabled: true
  servo_mode: pbvs  # 改为 ibvs 可运行四角图像伺服
  show_preview: true
```

MuJoCo 主窗口可自由转动，独立的 OpenCV 窗口显示真实用于控制的 `wrist_cam` 画面。关闭预览不会停止任务；关闭 MuJoCo 主窗口退出。直接打开模型 XML 不会运行抓放控制器。

## PBVS 与 IBVS 的区别

| | PBVS：基于位置的视觉伺服 | IBVS：基于图像的视觉伺服 |
| --- | --- | --- |
| 反馈量 | 从 ArUco 和标定几何恢复目标位置，与末端在世界系中的位置相减 | 将实测四角与目标四角比较，用交互矩阵把像素误差换算为三轴线速度 |
| 怎样靠近 | 按三维位置误差接近由状态机给出的目标 | 四角整体偏移用于对准；即使中心已对齐，角点间距不符也会驱动靠近或远离 |
| 放置时 | 到达落点上方后，按锁定的三维目标下降，不要求持续看到放置标记 | 接触前用 ID 13 的四角继续修正线速度（含竖直方向）；观测过期后回退到锁定落点的笛卡尔控制 |

**两种方法都不渲染深度图。** 已知标记边长、相机内参与腕部安装关系提供单目几何尺度。PBVS 用它恢复位置；IBVS 用它估计交互矩阵所需的角点深度，但闭环误差仍然是图像坐标，不是独立的测距误差。两种方法的状态机都使用视觉估计的位置和速度，末端期望姿态由配置给定。

运行时标记采用 `DICT_4X4_50`：**10 / 11** 为方块顶面／侧面，**12 / 14** 为滑台主标记／KUKA 备用标记，**13** 为放置区参考标记。视频的外部观察相机不参与控制。[检测与单目测量](src/aruco_markers.py#L50) · [观测更新](src/vision.py#L126) · [标记资源](model/markers/)

## 从跟踪到放置

```mermaid
flowchart TD
    INIT["MOVE_TO_INIT · 回到初始位姿"] --> TRACK["MOVE_TO_CUBE_ABOVE · 跟踪移动方块"]
    TRACK --> OPEN["OPEN_GRIPPER · 随动中张爪"]
    OPEN --> LOWER["MOVE_TO_GRAB_HEIGHT · 边跟踪边下降"]
    LOWER -->|已对准、水平速度匹配、物块仍在动| CLOSE["CLOSE_GRIPPER · 随动闭爪"]
    CLOSE --> VERIFY["VERIFY_GRASP · 确认双指夹持力"]
    VERIFY -->|夹稳| LIFT["LIFT_CUBE · 平滑退出滑台跟踪"]
    LIFT --> CARRY["MOVE_TO_PLACE_ABOVE · 识别 ID 13 并对准落点上方"]
    CARRY -->|到位并锁定落点| PLACE["MOVE_TO_PLACE_HEIGHT · 下降、触地并调节承托"]
    PLACE -->|承托、位置、速度连续达标| RELEASE["RELEASE_CUBE · 松爪"]
    RELEASE --> RETREAT["RETREAT · 垂直撤离并复核落点"]
    RETREAT -->|新图像与承托均通过| HOME["MOVE_BACK_TO_INIT · 回位"]
    HOME --> DONE(["FINISHED"])
    LOWER -.->|未夹住时失视| TRACK
    VERIFY -.->|未夹稳且仍可重试| TRACK
    LIFT -.->|持物异常| FAIL(["FAILED · 持物时不自动松爪"])
    CARRY -.->|持物异常或超时| FAIL
    PLACE -.->|下降限位内仍未获得承托| FAIL
```

- **抓移动方块。** 方块是受重力的自由刚体，靠滑台摩擦移动。状态机从腕部图像估计水平位置和速度，把视觉估计的速度加到末端指令上；初步接触后用滑台观测和锁存的相对偏移继续随动，避免夹爪推着方块改变抓取参考。[滑台](src/pickup.py#L56) · [随动与闭爪判据](src/task.py#L243)
- **位姿到达不等于能松爪。** 相机测得 ID 13 的位置，再加上 `vision.marker_to_goal_xy` 等标定偏移得到方块中心目标；`place_search_xy` 只是观察点。下降时目标已锁定。触地后，两种模式都按 MuJoCo 接触力调节高度，只有承托力、落点误差和物块速度连续达标才松爪。撤离时再用松爪后的新图像复核。[落点计算](src/vision.py#L173) · [下降与松爪](src/task.py#L417)

## 控制框图与公式

```mermaid
flowchart LR
    SIM["MuJoCo：机械臂、滑台、自由方块"] -->|腕部 RGB| V["ArUco 四角与单目几何"]
    V -->|目标位置和速度| TASK["抓放状态机"]
    TASK -->|目标位姿、随动速度| P["PBVS：世界系位置反馈"]
    TASK -->|目标图像特征、随动速度| I["IBVS：四角误差反馈"]
    V -->|当前四角| I
    I -.->|放置失视或已承托：使用笛卡尔目标| P
    P --> IK["末端速度限幅与阻尼逆解"]
    I --> IK
    IK -->|关节速度指令| DSC["动态面控制与速度误差积分"]
    DSC -->|关节力矩| SIM
    SIM -->|关节与末端状态| IK
    SIM -->|关节状态与惯性项| DSC
    SIM -->|双指力与承托力| TASK
    TASK -->|夹爪指令| SIM
```

**视觉外环与微分逆运动学。** `p_ref`、`p_tcp` 分别为期望与当前 TCP 位置；`s`、`s_goal` 是四个归一化图像角点按顺序堆叠后的向量。`L_v`、`L_w` 是点交互矩阵的平移和旋转子块。IBVS 解算的相机线速度换算到 TCP 后，再加目标速度前馈。两种模式的角速度都来自姿态误差，合成的末端速度 `twist_cmd` 经限幅后使用同一阻尼最小二乘逆解。

```text
PBVS: v_tcp = v_ref + kp * (p_ref - p_tcp)
IBVS: v_cam = least_squares(L_v_mean, -gain * (s - s_goal) - L_w * omega_cam)
逆解:  dq_des = J^T * solve(J * J^T + lambda_sq * I, twist_cmd)
```

[四角交互矩阵与 IBVS](src/visual_servo.py#L49) · [PBVS、速度限幅和阻尼逆解](src/kinematic_controller.py#L100)

**动力学内环与夹持。** 速度误差 `e_v` 在关节力矩环积分，不在运动学层积分。`d_alpha` 是关节速度参考一阶滤波器的导数；`tau_I` 受力矩余量约束，松爪后逐步衰减。三套配置的 `payload_mass: 0.0` 只关闭物体重力前馈，**不会**去掉物体重力或机械臂自身的偏置补偿。双指目标法向力按方块真实仿真重量 `W` 计算。

```text
e_v          = dq_des - dq
Delta tau_I  = dt * ki * M_arm * e_v              # 按力矩余量限幅
tau_base     = bias - passive + M_arm * (d_alpha + kd * e_v)
tau_cmd      = clip(tau_base + tau_I, -tau_limit, tau_limit)
F_per_finger = max(grip_min_force, grip_safety_factor * W / (2 * grip_friction))
```

[状态机入口](src/task.py#L491) · [仿真调度](src/simulation.py#L93) · [力矩控制与抗饱和](src/dynamic_controller.py#L97) · [夹持力反馈](src/task.py#L334)

## 配置指南

选择 [Panda](config/panda.yaml)、[KUKA](config/kuka.yaml) 或 [UR3](config/ur3.yaml) 的配置。另存自定义版本时放在 `config/` 下，再用 `--config` 指向新文件。

| 想改什么 | 参数 | 修改建议 |
| --- | --- | --- |
| 对比视觉算法 | `vision.servo_mode` | 选 `pbvs` 或 `ibvs`。对比时让其余参数和初始条件一致。`vision.ibvs_gain` 只影响 IBVS 角点反馈。 |
| 相机预览与采样 | `vision.show_preview`、`rate_hz`、`width`、`height` | 关闭预览不影响控制。默认控制输入为 30 Hz、960×720 腕部 RGB。 |
| 滑台行程与速度 | `simulation.moving_pickup.amplitude`、`period` | 全行程为 `2 * amplitude`，默认周期 4.8 s；增大周期可降低速度。`task.randomize_xy` 只改变初始方块偏移，不影响送件。 |
| 把放置区移远 | `vision.place_marker_xy`、`marker_to_goal_xy`、`place_search_xy` | 分别设置场景标记、标记到目标中心的世界系偏移、寻找标记的观察点（单位 m）。确认目标可达，且腕部能看到 ID 13。 |
| 调抓取与落点验收 | `task.min_pickup_speed`、`track_xy_tol`、`track_speed_tol`、`place_xy_tol` | 分别控制闭爪前最小物块速度、位置／相对速度容差和落点水平容差。松爪还需要承托力和物块速度达标。 |
| 改方块重量 | 各机器人 MJCF 中方块的 `mass` | 修改真实仿真质量而不是 `payload_mass`；增重后要复核手指力上限与接触摩擦。 |

如要移植到真机，需要另外标定相机内参和手眼外参，测量标记尺寸和安装偏移，并为夹持与承托判据提供实际接触反馈。本仓库演示和测试均在 MuJoCo 中运行。

## 验证与复录

```shell
python -m unittest discover -s tests -v
# 复录视频需要可用的 OpenGL 离屏渲染，以及 PATH 中带 libx264 的 FFmpeg。
python tools/record_comparison.py
```

[视觉回归测试](tests/test_visual_grasp.py)覆盖三台机械臂的两种模式，检查动中闭爪、标记引导放置和撤离后验收，并验证两种模式都不调用深度渲染、IBVS 在抓取与放置时确实使用四角反馈。[录制脚本](tools/record_comparison.py)使用同一控制管线，仅额外渲染供观看的外部机位；可用 `--robot panda` 单独复录。

[LICENSE](LICENSE)
