# MuJoCo 眼在手上视觉抓放：PBVS 与 IBVS

仅用末端的单目 RGB 和已知尺寸 ArUco 标记，跟踪往复滑台上的自由方块，并将其放到视觉定位的目标区。**PBVS 调节世界系位置误差，IBVS 调节四角图像误差**；两者共享状态机、机械臂动力学内环和接触力判据。

支持 **Franka Panda、KUKA iiwa14、Universal Robots UR3**。

## 演示与启动

| 机械臂 | 仿真方块质量 | 完整演示 |
| --- | ---: | --- |
| Franka Panda | 5 kg | [观看 MP4](docs/videos/panda-pbvs-vs-ibvs.mp4) |
| KUKA iiwa14 | 5 kg | [观看 MP4](docs/videos/kuka-pbvs-vs-ibvs.mp4) |
| UR3 | 100 g | [观看 MP4](docs/videos/ur3-pbvs-vs-ibvs.mp4) |

视频左侧是 PBVS，右侧是 IBVS；上方为场景观察视角，下方为控制器实际收到的腕部 RGB。右侧的白色菱形／橙色方框为当前／预测角点，青色十字为目标角点。两侧使用相同模型和初始随机种子。

放置框只用于显示，不参与碰撞；变绿代表落点验收。演示质量为仿真参数，不是真机额定负载。

在仓库根目录运行（Python 3.10、MuJoCo 3.11.0；图形窗口需要 OpenGL）：

```shell
python -m pip install mujoco==3.11.0 numpy scipy pyyaml matplotlib "opencv-python>=4.8"

python main.py --config config/panda.yaml
python main.py --config config/kuka.yaml
python main.py --config config/ur3.yaml
```

`python main.py` 默认选择 Panda。直接打开 XML 只加载模型，不会运行项目控制器。

将 `vision.servo_mode` 设为 `pbvs` 或 `ibvs`，保存后按相同命令重启。Panda 和 KUKA 默认 IBVS，UR3 默认 PBVS；`vision.show_preview: true` 打开独立的腕部 OpenCV 窗口。对比两种模式时保持其余设置不变。

## 抓放状态机

```mermaid
flowchart TD
    INIT["MOVE_TO_INIT<br/>到初始位姿"] --> ABOVE["MOVE_TO_CUBE_ABOVE<br/>视觉跟踪方块上方"]
    ABOVE -->|末端位姿达标| OPEN["OPEN_GRIPPER<br/>保持张爪 0.1 s"]
    OPEN --> DOWN["MOVE_TO_GRAB_HEIGHT<br/>边跟踪边下降"]
    DOWN -->|位姿、水平位置及相对速度达标，方块仍在运动| CLOSE["CLOSE_GRIPPER<br/>逐步闭爪"]
    CLOSE -->|双指力达接触阈值或闭合斜坡结束| VERIFY["VERIFY_GRASP<br/>调节并确认夹持力"]
    VERIFY -->|夹持力连续达标| LIFT["LIFT_CUBE<br/>五次曲线抬升"]
    VERIFY -. "确认超时且仍可重试" .-> ABOVE
    DOWN -. "失视超时且未接触：抬爪重定位" .-> ABOVE
    VERIFY -. "重试耗尽" .-> FAIL(["FAILED · 中止"])
    LIFT -->|抬升到位且方块随动| ABOVE_PLACE["MOVE_TO_PLACE_ABOVE<br/>识别 ID 13，定位落点上方"]
    ABOVE_PLACE -->|到位并锁存三维落点| LOWER_PLACE["MOVE_TO_PLACE_HEIGHT<br/>下降，接触后调节承托"]
    LOWER_PLACE -->|承托、位置、速度连续达标| RELEASE["RELEASE_CUBE<br/>逐步张爪并等待稳定"]
    RELEASE --> RETREAT["RETREAT<br/>向上撤离"]
    RETREAT -->|撤离到位且新图像与承托验收通过| HOME["MOVE_BACK_TO_INIT<br/>回到初始位姿"]
    HOME -->|末端位姿达标| FIN(["FINISHED"])
    classDef grip fill:#e0f2fe,stroke:#2775a3,color:#102736
    classDef carry fill:#fef3c7,stroke:#9a6420,color:#352711
    classDef release fill:#dcfce7,stroke:#3a824f,color:#153c24
    classDef error fill:#fee2e2,stroke:#ad4949,color:#462020
    class ABOVE,OPEN,DOWN,CLOSE,VERIFY grip
    class LIFT,ABOVE_PLACE,LOWER_PLACE carry
    class RELEASE,RETREAT,HOME,FIN release
    class FAIL error
```

### 状态与切换条件

状态机由 [`update()`](src/task.py#L491) 在仿真步中更新。PBVS 与 IBVS 共用下表的切换判据；差别在于末端线速度反馈，不在于夹稳或松爪判定。下文的“末端位姿到位”指位置误差范数 ≤ `pos_tol`、姿态误差旋转向量范数 < `quat_tol`（见 [`_reached()`](src/task.py#L359)）。

| 状态（代码入口） | 当前状态执行的动作 | 切换条件与下一状态 |
| --- | --- | --- |
| [`MOVE_TO_INIT`](src/task.py#L575) | 保持张爪，移动到 `task.init_pos`。 | 末端位姿到位 → `MOVE_TO_CUBE_ABOVE`。 |
| [`MOVE_TO_CUBE_ABOVE`](src/task.py#L581) | 保持张爪，根据单目估计实时跟踪方块上方，并使用估计的水平速度前馈。 | 末端位姿到位 → `OPEN_GRIPPER`。 |
| [`OPEN_GRIPPER`](src/task.py#L592) | 保持张爪，同时继续跟踪方块上方。 | 累计 0.1 仿真秒 → `MOVE_TO_GRAB_HEIGHT`。 |
| [`MOVE_TO_GRAB_HEIGHT`](src/task.py#L599) | 将跟踪高度切换为 `grab_height`，边跟踪边下降。 | 末端位姿到位，且通过 [`_pickup_synchronized()`](src/task.py#L308) 的三项检查：水平对位误差 ≤ `track_xy_tol`、水平相对速度 ≤ `track_speed_tol`、目标水平速度 ≥ `min_pickup_speed` → `CLOSE_GRIPPER`。 |
| [`CLOSE_GRIPPER`](src/task.py#L609) | 按 `gripper_wait_steps` 从张开到闭合做线性插值。 同时继续随动；单指触及阈值后可锁存方块相对滑台的偏移，避免夹爪推动方块时追随接触扰动。 | 两指均达到 `min_finger_force`，或闭合斜坡结束 → `VERIFY_GRASP`。此时还未判定夹稳。 |
| [`VERIFY_GRASP`](src/task.py#L618) | 继续随动，用双指法向力调节夹爪位置指令。 | 弱侧力 ≥ 单指目标力的 90%，且强侧力 ≤ `grip_max_force`；连续满足 `grasp_stable_s`，且此时能取得方块位置估计 → `LIFT_CUBE`；否则继续确认，超时走下表。 |
| [`LIFT_CUBE`](src/task.py#L639) | 沿五次曲线抬升 `safe_lift_height`，继续稳力夹持。 起升时逐渐减弱水平随动；方块升高约 15 mm 后不再随滑台平移。 滑台失视时保留水平目标，继续向上抬升。 | 抬升曲线结束、末端位姿到位、方块估计升高量 ≥ 0.7 × `safe_lift_height`，且当前失稳计数为零 → `MOVE_TO_PLACE_ABOVE`。 |
| [`MOVE_TO_PLACE_ABOVE`](src/task.py#L652) | 用 ID 13 与 `vision.marker_to_goal_xy` 计算落点。尚无落点时，若配置了 `vision.place_search_xy`，只去该观察点找标记。 | 到达已识别落点的上方 → `MOVE_TO_PLACE_HEIGHT`，之后不再更新三维落点。到达观察点不会触发下降。 |
| [`MOVE_TO_PLACE_HEIGHT`](src/task.py#L457) | 按 `place_speed` 下降，接近支撑面时减速；接触后按承托力反馈调节高度。 PBVS 使用锁存落点；IBVS 在承托前还使用有效的 ID 13 四角反馈，四角失效则回退到笛卡尔反馈，检测到承托后不再使用放置四角。 | [`_supported_at_place()`](src/task.py#L417)：承托力在方块重量的 `min_support_ratio` 至 `max_support_ratio` 倍之间，方块中心水平误差 ≤ `place_xy_tol`，线速度范数 ≤ `place_still_speed`；三项连续满足 `grasp_stable_s` → `RELEASE_CUBE`。 持物下降时用末端线速度作方块速度的近似；撤离验收则使用松爪后的视觉估计。 |
| [`RELEASE_CUBE`](src/task.py#L666) | 以当前夹持指令为起点，约 0.2 仿真秒内线性张爪，再等待约 0.1 仿真秒。 | 张爪斜坡和等待均结束 → `RETREAT`。 |
| [`RETREAT`](src/task.py#L673) | 保持张爪，垂直撤到放置点上方。 | 末端位姿到位，且用松爪完成后的新图像检测到方块并通过落点、速度、承托验收 → `MOVE_BACK_TO_INIT`；否则继续等待，超时中止。 |
| [`MOVE_BACK_TO_INIT`](src/task.py#L682) | 保持张爪，回到 `task.init_pos`。 | 末端位姿到位 → `FINISHED`。 |
| [`FINISHED`](src/task.py#L518) | 本轮成功，保持回位目标。 | 终态；不自动开启下一轮。 |
| [`FAILED`](src/task.py#L394) | 停止推进任务，保持中止时的末端位姿；夹爪按下表处理。 | 终态；不自动开启下一轮。 |

闭爪结束不代表夹稳，夹爪降到目标高度也不代表可以松爪；是否抬升与是否松爪，分别由夹持力与承托条件能否连续达标来判断。

### 重试与中止

| 异常或超时 | 状态机处理 | 代码入口 |
| --- | --- | --- |
| 夹持确认超时 | 等待上限为 `grasp_stable_s` 对应步数加上 1.5 仿真秒对应步数。每次触发时计数加一；未达到 `max_grasp_retries` 则张爪回 `MOVE_TO_CUBE_ABOVE`，达到上限则 `FAILED` 并保留夹爪指令。 | [`_retry()`](src/task.py#L404) |
| 计算出的单指目标力超过 `grip_max_force` | 直接 `FAILED`。在 `CLOSE_GRIPPER` 张爪，其余触发阶段保留夹爪指令。 | [目标力检查](src/task.py#L560) |
| 持物时夹持力不足或滑移 | 弱侧力低于 `min_finger_force` 与单指目标力 50% 两者中的较大值，或方块相对夹爪的滑移大于 `max_grasp_slip`；连续达到 `grasp_loss_s` 即 `FAILED`，保留夹爪指令。 视觉单独确认持续滑移时也会中止。 | [夹持监测](src/task.py#L564)、[`_update_carried_vision()`](src/task.py#L203) |
| 抬升到位但方块未升到验收高度，或降至放置限位仍无足够承托 | 进入 `FAILED`，保留夹爪指令。放置最低指令高度由落点高度减去 `max_place_depth` 得到。 | [`LIFT_CUBE`](src/task.py#L639)、[`_place()`](src/task.py#L457) |
| 阶段超时 | 通常按 `max_steps_per_phase` 计步，下降放置改用 `place_timeout_s`；超时进入 `FAILED`。按持物处理的路径保留最后夹爪指令，否则张爪。 | [阶段超时检查](src/task.py#L521)、[`_fail()`](src/task.py#L394) |
| 取件时失去有效定位 | 方块及滑台遮挡补偿都不能提供取件位置时，末端先保持位置并等待。超过 `vision.loss_timeout_s`，若已进入下降取件、闭爪或夹持确认且两指均低于接触阈值，则走同一重试计数，允许重试时张爪抬高再寻位；否则 `FAILED`。 | [失视处理](src/task.py#L533) |
| 放置落点尚未识别或撤离验收未通过 | 搬运时找不到 ID 13 且没配置观察点，按视觉失视超时中止；配置了观察点则由阶段超时限制搜索。落点锁存后的短暂丢标不会单独中止下降。撤离验收超时则 `FAILED`，夹爪保持张开。 | [`MOVE_TO_PLACE_ABOVE`](src/task.py#L652)、[`RETREAT`](src/task.py#L673) |

进入 `FAILED` 只终止本轮抓放流程，不会让 MuJoCo 自动退出。

## 控制信号流

```mermaid
flowchart TD
    READ["MuJoCo · 读取当前步状态"]
    TASK["抓放状态机与夹爪力反馈"]
    IK["末端速度限幅 · 阻尼逆解"]
    DSC["动态面控制 · 关节速度积分"]
    WRITE["MuJoCo · 写入指令并推进一步"]
    READ -.->|RGB 与曝光位姿| VISION["ArUco 四角与单目估计"]
    VISION -.->|位置、速度、角点| TASK
    TASK -->|空间参考与速度前馈| POS["PBVS · 笛卡尔速度反馈"]
    TASK -->|图像参考与速度前馈| IMG["IBVS 四角速度反馈"]
    READ -.->|当前 TCP 位姿| POS
    POS -->|角速度与默认线速度| SELECT["线速度选择：有效 IBVS 优先"]
    IMG -->|四角线速度| SELECT
    SELECT --> IK
    READ -.->|双指法向力与承托力| TASK
    READ -.->|末端位姿与雅可比| IK
    READ -.->|关节速度与动力学项| DSC
    IK -->|期望关节速度| DSC
    TASK -.->|积分模式与前馈开关| DSC
    DSC -->|机械臂力矩| WRITE
    TASK -->|夹爪位置| WRITE
    TRAY["滑台正弦指令"] --> WRITE
    classDef sim fill:#e0f2fe,stroke:#2775a3,color:#102736
    classDef ctrl fill:#dcfce7,stroke:#3a824f,color:#153c24
    class READ,WRITE sim
    class IK,DSC ctrl
```

图按一个仿真步展开：底部推进后的状态就是下一步的输入。实线表示参考量或执行器指令，虚线表示测量反馈或阶段调度。滑台指令（若有）、机械臂力矩和夹爪位置指令在同一物理仿真中生效。

[`Simulator`：每步调用顺序](src/simulation.py#L100) · [`BaseRobot.step()`：力矩写入与物理步进](src/robot.py#L58)

## 数学过程与代码对应

本文用 p 表示世界系位置，Q 表示姿态四元数，q 表示关节角；下标 tcp 指末端控制点，ref 指状态机参考，xy 指水平分量。clip(x, a, b) 表示限幅。位置用 m、时间用 s、力用 N。独立公式以 SVG 排版；[公式源文件](docs/formulas/equations.json)保留可复制的 LaTeX。

### 1. 单目 ArUco：从四角到位置和速度

眼在手上的光学坐标轴为右、下、前。相机内参把像素 (u<sub>i</sub>, v<sub>i</sub>) 变成归一化坐标 (x<sub>i</sub>, y<sub>i</sub>)。c 是标记中心的相机系坐标，a<sub>i</sub> 是由已知标记尺寸和朝向得到的第 i 个角点相对中心的相机系位移。归一化横纵坐标分别等于角点的相机系横、纵坐标除以同一个深度。将这两条投影关系交叉相乘，对四角联立最小二乘：

![单目投影交叉相乘得到标记平移拟合方程；相机位姿将坐标映射到世界系](docs/formulas/monocular-position.svg)

R<sub>C</sub><sup>W</sup>, o<sub>C</sub><sup>W</sup> 为曝光时的相机世界姿态和位置。滑台与放置标记还约束在已知水平面上；物块面倾斜且约束拟合误差较大时，可用方形 `SOLVEPNP_IPPE_SQUARE` 并按重投影和朝向筛选。用物块表面位置减去外法向乘半边长得到物块中心。**两种控制均不读取深度图。**

![用滑窗位置拟合速度，按限制时长外推最新位置](docs/formulas/velocity-estimate.svg)

上式是对新鲜观测的滑窗速度拟合与短时预测；观测过期后不继续外推。ID 10/11 是物块顶/侧面，12/14 是主/备用滑台标记，13 是放置标记。取件短时遮挡可用滑台观测与最近的方块相对偏移；既无法测量也无法用滑台推断时，状态机等待、重试或中止，不从真值补位置。

代码：[角点解码](src/aruco_markers.py#L50) · [平移拟合与 IPPE](src/aruco_markers.py#L105) · [图像更新](src/vision.py#L126) · [速度拟合](src/vision.py#L15) · [预测与遮挡处理](src/task.py#L156)。

### 2. 送件、随动与离台

滑台位置执行器接收正弦参考 q<sub>s</sub><sup>∗</sup>（不是直接改写物块坐标）；物块靠接触摩擦被带动。A 为单侧行程，T 为周期，2π A/T 是滑台**指令**速度峰值，不等于闭爪时方块实测速度。

![滑台参考为振幅 A、周期 T 的正弦；速度峰值为 2πA 除以 T](docs/formulas/slide-trajectory.svg)

视觉模式下，方块与滑台的位置、速度都来自上一节的视觉估计。两者的水平速度接近时，代码用 20% 方块速度加 80% 滑台速度，减轻图像噪声。初步接触后锁存方块相对滑台的偏移 d<sub>0</sub>，以滑台为参考，不让夹爪推动物块后改变自己的目标。h 是当前接近或下降阶段的高度偏移；前馈只取水平分量。

![随动位置等于跟踪点加竖直偏置；速度前馈仅保留水平两轴](docs/formulas/follow-reference.svg)

闭爪除末端位姿达标外，还要求水平误差和相对速度足够小、目标本身仍在移动。ε<sub>p</sub>、ε<sub>v</sub>、v<sub>min</sub> 分别对应 `track_xy_tol`、`track_speed_tol`、`min_pickup_speed`。

![动中闭爪要求水平误差与相对速度均在容差内，且目标速度不低于阈值](docs/formulas/close-conditions.svg)

夹稳后，末端竖直参考使用五次抬升曲线 10s<sup>3</sup>−15s<sup>4</sup>+6s<sup>5</sup>（s 为抬升进度）；水平面将滑台每步位移和水平速度分别乘以随动系数 w<sub>f</sub>。c 是到目前为止观测到的最大相对初始高度增量（以 m 计）；升高约 15 mm 后不再随动。

![离台随动系数由 1 平滑降为 0；水平参考增量等于系数乘滑台位移](docs/formulas/lift-fade.svg)

代码：[滑台命令](src/pickup.py#L56) · [参考构造](src/task.py#L243) · [闭爪条件](src/task.py#L308) · [随动退出](src/task.py#L287)。

### 3. PBVS 与 IBVS：只替换线速度反馈

PBVS 用单目估计生成世界系末端目标，并用位置误差闭环。两种模式都以配置的末端姿态 Q<sub>∗</sub> 为目标。姿态误差四元数从**左侧乘**到当前四元数可得到目标；其旋转向量在世界系中使用。

![PBVS 用世界系位置误差调线速度；四元数左乘误差用于角速度反馈](docs/formulas/pbvs-orientation.svg)

IBVS 比较四组归一化角点。设 r<sub>tag</sub><sup>W</sup> 为状态机给出的目标 TCP 到标记中心的位移，r<sub>cam, ∗</sub><sup>W</sup> 为期望姿态下 TCP 到相机的位移，d<sub>i</sub><sup>W</sup> 为标记中心到角点的位移。把它们转换到期望相机光学系并透视投影（π(X, Y, Z)=(X/Z, Y/Z)），得到目标角点：

![将目标角点从世界系换算到期望相机光学系，再透视投影](docs/formulas/desired-corners.svg)

设 Z<sub>i</sub> 为角点拟合深度，按以下矩阵堆叠四个点得到 L=[L<sub>v</sub> L<sub>ω</sub>]：

![单个角点的 2×6 交互矩阵：按深度、归一化横纵坐标计算](docs/formulas/interaction-matrix.svg)

s 和 s<sup>∗</sup> 是当前与目标角点向量。固定角速度输入，只用最小二乘解相机相对目标的线速度。转换到世界系时，加视觉估计的目标运动前馈，并减去相机相对 TCP 的旋转杠杆项。r<sup>W</sup> 是相机中心减去 TCP 位置，ω<sub>C</sub> 为角速度指令换算到相机系后的结果。

![四角 IBVS 用平均平移交互矩阵解相机线速度，再变换为 TCP 速度](docs/formulas/ibvs-velocity.svg)

Z<sub>i</sub> 只为交互矩阵提供尺度，并非另设的深度误差。中心已对齐而角点间距仍不符时，图像误差仍可驱动竖直运动。无有效图像参考时，本步不替换笛卡尔线速度；取件是否允许继续则由状态机的目标有效性检查决定。

代码：[PBVS 与 IBVS 速度替换](src/kinematic_controller.py#L100) · [交互矩阵](src/visual_servo.py#L58) · [目标角点投影与最小二乘](src/visual_servo.py#L75)。

### 4. 限幅与微分逆运动学

末端指令的线速度和角速度分别按范数限幅，再使用同一个世界系几何雅可比 J 求关节速度。配置未开启可操作度零空间项。

![阻尼最小二乘逆解；阻尼随最小奇异值接近零而增大](docs/formulas/damped-inverse.svg)

ξ<sub>lim</sub> 是限幅后的六维末端速度，λ<sub>0</sub>、ε 对应 `dls_lambda`、`dls_eps`。式中的逆矩阵在实现里用线性方程求解；`dls_lambda: 0.0` 则走 `pinv(J)`。这是末端速度限幅，不是固定的逐关节速度裁剪。

代码：[世界系姿态误差](src/kinematic_controller.py#L20) · [速度限幅和阻尼逆解](src/kinematic_controller.py#L100) · [末端雅可比](src/robot.py#L71)。

### 5. 动态面内环：关节速度到力矩

外环给出 q̇<sup>∗</sup>，内环对关节速度闭环。M<sub>a</sub> 为机械臂惯性子矩阵，b 为重力、科氏与离心偏置，τ<sub>passive</sub> 为仿真被动力矩。α 是速度指令的一阶滤波状态，滤波导数作为加速度项。

![动态面内环：关节速度误差、滤波导数、基准力矩及输出力矩限幅](docs/formulas/dsc-torque.svg)

积分加在**关节力矩内环**，不是对末端位置误差积分。积分增量 Δt k<sub>i</sub> M<sub>a</sub> e<sub>v</sub> 先受总力矩余量约束（饱和时允许向反方向积分），积分状态再单独限幅。设 τ<sub>pre</sub>=τ<sub>b</sub>+τ<sub>I, k</sub>，以下向量的 `min`、`max`、`clip` 均逐关节执行：

![积分按总力矩余量约束更新，再单独限幅](docs/formulas/anti-windup.svg)

夹稳前清零，抬升／搬运／下降放置时积分，松爪及回位时按 exp(−Δt/T<sub>I</sub>) 衰减，失败时冻结。三套配置都设 `payload_mass: 0.0`，因此 τ<sub>payload</sub>=0；这不会删除机械臂的偏置补偿，也不会改变自由方块的重力。若配置正质量，现有可选项 τ<sub>payload</sub> = −J<sub>v</sub><sup>T</sup>(m<sub>ff</sub>g) 仅在抬升与搬运启用，下降放置时关闭。

代码：[`DSCController.compute()`](src/dynamic_controller.py#L114) · [抗饱和积分](src/dynamic_controller.py#L97) · [状态机积分模式](src/task.py#L701) · [可选物体前馈](src/dynamic_controller.py#L30)。

### 6. 夹稳、承托与松爪

**夹稳。** 方块实际重量 W=m‖g‖ 来自物理模型。以对称两指侧夹估算所需法向力，安全系数 s<sub>g</sub> 和等效摩擦系数 μ<sub>g</sub> 分别由 `grip_safety_factor`、`grip_friction` 配置。更新的是夹爪位置参考 u<sub>g</sub>，不是直接写入夹持力；指令还受执行器行程约束。`grip_friction` 只用于算力，不会改动模型的接触摩擦。F<sub>L</sub>, F<sub>R</sub> 为两指实测法向力。

![由重量估算单指目标力，依据双指法向力调整夹爪位置参考](docs/formulas/grip-force.svg)

若 F<sup>∗</sup> &gt; F<sub>max</sub>，任务中止；较弱一指至少达到 0.9F<sup>∗</sup>、较强一指不超 F<sub>max</sub>，并连续满足 `grasp_stable_s`，才进入抬升。持物时持续监测接触和相对滑移。

**视觉落点。** ID 13 提供坐标参考，不是承托传感器。目标是标记位置加 `marker_to_goal_xy` 等标定偏移；以估计的方块–TCP 偏移修正末端水平目标。a 为夹稳时记录的 TCP 系方块偏移，R<sub>tcp</sub> 为当前 TCP 旋转：

![标记 13 加标定偏移得到落点，再扣除物块相对 TCP 的水平偏移](docs/formulas/place-from-marker.svg)

进入下降后不再更新三维落点。PBVS 不要求持续看到 ID 13；IBVS 在接触前还可用它的角点修正三轴线速度，观测过期或失效则回退到笛卡尔控制。检测到承托后，停止放置图像反馈。代码：[标记到落点](src/vision.py#L173) · [锁存落点](src/task.py#L512) · [下降与反馈切换](src/task.py#L457)。

**承托。** 先以 `place_speed` 下降；到名义高度上方 25 mm 以内时，下降速度上限为 6 mm/s。首次满足 F<sub>s</sub>≥max(0.05 N, 0.05W) 时，将参考高度重置为当前实测值，避免累积下压；随后以实际向上承托力 F<sub>s</sub> 修正高度。最低高度为名义落点高度减去 `max_place_depth`。

![检测到接触后按承托力与物重之差调节下降高度，设有最低限位](docs/formulas/support-height.svg)

承托不足则再向下，过大则向上卸载。三项条件连续满足确认窗口才松爪，不按“末端到了 Z”或“识别到标记”直接松爪：

![松爪必须同时满足承托力范围、落点水平容差和物块速度上限](docs/formulas/release-conditions.svg)

ε<sub>xy</sub>、v<sub>still</sub> 对应 `place_xy_tol`、`place_still_speed`；r<sub>min</sub>, r<sub>max</sub> 对应 `min_support_ratio`、`max_support_ratio`。持物下降时，速度判据采用 TCP 线速度作为方块速度代理；释放并撤离后，用方块的新图像估计及承托力复核。

代码：[单指目标力](src/task.py#L334) · [夹爪反馈](src/task.py#L351) · [接触力读取](src/task.py#L366) · [下降与承托调节](src/task.py#L457) · [松爪条件](src/task.py#L417) · [最终验收](src/task.py#L430)。

## 配置指南

从 [Panda](config/panda.yaml)、[KUKA](config/kuka.yaml) 或 [UR3](config/ur3.yaml) 复制配置到 `config/`，通过 `--config` 指向副本。

| 修改目标 | YAML 字段 | 建议 |
| --- | --- | --- |
| 切换与观察视觉伺服 | `vision.servo_mode`、`ibvs_gain`、`show_preview` | 切换 PBVS / IBVS；`ibvs_gain` 只影响四角反馈。关闭预览不关闭视觉。 |
| 滑台运动 | `simulation.moving_pickup.amplitude`、`period` | 单侧行程（m）与周期（s）。三套场景默认周期均为 4.8 s。 |
| 动中闭爪 | `task.track_xy_tol`、`track_speed_tol`、`min_pickup_speed` | 同时检查位置、相对速度和是否仍在运动。 |
| 视觉落点 | `vision.place_marker_xy`、`marker_to_goal_xy`、`place_search_xy` | 分别控制可选的仿真标记位置、标记到落点的偏移和找标记的观察点。观察点不是落点。 |
| 起始位姿和抓取高度 | `task.init_pos`、`target_quat`、`grab_height`、`safe_lift_height` | 位置和高度用 m；四元数顺序为 `[w, x, y, z]`。 |
| 夹持与放置验收 | `task.grip_max_force`、`grasp_stable_s`、`place_xy_tol`、`place_speed` | 检查双指力上限、连续确认窗口、落点水平容差和接触前下降速度。 |
| 速度与积分 | `kinematic_controller.kp`、`dls_eps`、`dls_lambda`；`dynamic_controller.ki`、`integral_torque_limit` | 先确认轨迹可达与末端速度是否限幅，再调内环。不要用 `payload_mass` 代替真实方块质量。 |

## 验证与复现

```shell
python -m unittest discover -s tests -v
python tools/record_comparison.py  # 需要 FFmpeg（libx264）和离屏 OpenGL
```

[视觉回归](tests/test_visual_grasp.py)验证三台机械臂的 PBVS／IBVS 均能动中夹取并完成放置，且不调用深度渲染。仿真用模型内参和腕部相机位姿，真机部署还需要相机内参、手眼标定与实际接触反馈。

[LICENSE](LICENSE)
