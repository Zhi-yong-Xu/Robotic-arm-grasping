# MuJoCo 移动方块视觉抓放：Franka Panda、KUKA iiwa14、UR3

三台机械臂共用同一套视觉抓放状态机：用腕部相机跟踪往复滑台上的自由方块，在运动中夹取，再将方块运到相机识别的放置区。确认地面承托后松爪，并用相机复核落点。控制分为三层：**状态机给末端目标，微分逆运动学给关节速度，动态面控制给关节力矩**。夹爪由独立的双指接触力反馈控制。

[快速启动](#快速启动) · [视觉定位与相机](#视觉定位与相机) · [放置标记与下降控制](#放置标记与下降控制) · [演示视频](#演示视频) · [状态机切换图](#抓放状态机切换图) · [固定版与移动版对比](#固定版与移动版对比) · [控制闭环框图](#控制闭环框图) · [如何修改 YAML](#如何修改-yaml) · [仿真验证](#仿真验证) · [调试建议](#调试建议)

## 快速启动

在仓库根目录运行。示例环境为 Python 3.10、MuJoCo 3.11.0，图形界面需要可用的桌面环境。

```powershell
python -m pip install mujoco==3.11.0 numpy scipy pyyaml matplotlib "opencv-python>=4.8"

python main.py --config config/panda.yaml   # Panda：IBVS，5 kg
python main.py --config config/kuka.yaml    # KUKA iiwa14：IBVS，5 kg
python main.py --config config/ur3.yaml     # UR3：PBVS，100 g
```

`python main.py` 默认运行 Panda。三份配置都默认启用移动抓取。Panda、KUKA、UR3 的滑台全行程分别为 **24、20、21 cm**，往复周期均为 **4.8 s**。每次启动执行一轮抓放；`simulation.duration: null` 时窗口会保留，关闭 MuJoCo 主窗口即可退出。直接打开模型 XML 不会启动项目控制器。

在对应机械臂的 `config/<名称>.yaml` 中修改 `vision.servo_mode` 后重新启动，启动命令不变：

```yaml
vision:
  enabled: true
  servo_mode: ibvs  # 改为 pbvs 可切回原方案
```

这里只列出需要修改的项，其余 `vision` 参数保留。当前仓库的 Panda、KUKA 默认 `ibvs`，UR3 默认 `pbvs`；启动日志会显示所选模式。

## 视觉定位与相机

Panda、KUKA、UR3 都使用安装在末端的 `wrist_cam`（眼在手上）。**两个模式共用单目 RGB 和 OpenCV ArUco 检测，不渲染深度图。** PBVS 用标记恢复三维位置，按世界系位置误差控制；IBVS 用有序四角的图像误差控制，单目几何只为交互矩阵提供尺度，并为状态机提供位置和速度估计。两个模式都以视觉估计速度跟踪滑动方块，抓取姿态由 `task.target_quat` 指定，夹稳和放稳仍靠接触力确认。

不同的 `DICT_4X4_50` ID 对应不同的标记，不再根据颜色分类。下面的尺寸指**黑色方形码面边长，不含外圈白边**：

| ID | 贴在哪里 | 码面边长 | 用途 |
| --- | --- | --- | --- |
| `10` | 方块顶面 | 28.5 mm | 优先用于定位和 IBVS 对准 |
| `11` | 方块侧面 | 28.5 mm | 顶面被夹爪遮挡时补充 |
| `12` | 往复滑台 | 24 mm | 估计滑台速度；短时遮挡时用最近的方块–滑台相对偏移跟踪 |
| `13` | 放置区旁边 | 36 mm | 视觉测得标记位置后加 `vision.marker_to_goal_xy` 得到落点 |
| `14` | KUKA 滑台另一侧 | 24 mm | 主标记被物块或夹爪挡住时，通过标定偏移换算到同一滑台参考点 |

搬运时若尚未识别 ID `13`，机械臂先去 `vision.place_search_xy` 附近观察。搜索点不是落点；找不到有效放置标记就不会下降放置。标记图案与贴片在 [`model/markers/`](model/markers/)，ID 与尺寸约定见 [`src/aruco_markers.py`](src/aruco_markers.py)。若换尺寸或位置，检查贴片白边、相机视野以及下面的几何配置。这里贴的是**运行时 ArUco 定位标记**，不是 ChArUco 相机标定板。仿真由模型提供内参与相机相对腕部的安装关系；真机需先标定相机内参和手眼外参，并量准标记尺寸和偏移。

默认打开两个窗口：MuJoCo 主窗口为**自由视角**，独立的 [OpenCV 窗口](src/camera_preview.py) `RGB camera - wrist_cam [PBVS]`（或 `[IBVS]`）显示控制器收到的原始腕部 RGB 帧及叠加信息。关闭 OpenCV 窗口（或按 Esc）不会停止仿真。主窗口 **Rendering → Camera** 可手选 `workspace_cam`；这个固定相机不参与控制。

彩色四边形 `USED` 表示该标记本帧参与定位，灰色 `DECODED` 表示解码成功但本帧未用于定位（例如已有顶面观测，或几何检查未通过）；圆点标出解码角点 0。在 `ibvs` 模式下，**白色菱形**为当前四角，**橙色方形**为旧帧短时预测，**青色十字**为目标四角。底栏显示使用的 ID、`4-corner RMS` 像素误差及当前/目标平均像素边长 `size`；`no active feature` 表示当前没有启用四角闭环，即使画面中还有已读到的贴纸。

配置里 `vision.enabled: true` 时使用图像定位。设为 `false` 可运行 MuJoCo 真值对照模式，此时不打开相机预览。视觉模式需要可用的 OpenGL 图形上下文，OpenCV 窗口需要带 GUI 的 `opencv-python`（不是 `opencv-python-headless`）。

## 放置标记与下降控制

放置区旁的 ArUco **ID `13` 不只是“到达确认”，而是实际落点的坐标参考**。腕部相机测得标记位置后，加上 `vision.marker_to_goal_xy`（世界系水平偏移），并结合标记高度和方块半边长，得到方块中心的三维落点 `place_pos`。进入 `MOVE_TO_PLACE_HEIGHT` 时锁定该落点；之后的新检测不会覆盖它。状态机还用夹持时测得的方块–TCP 偏移修正末端水平目标，让**方块中心**而不是夹爪中心对准落点。

| 阶段 | PBVS | IBVS |
| --- | --- | --- |
| 到达放置点上方 | 用标记算出的世界系目标对准；未找到标记时只能去 `place_search_xy` 观察。 | 同样需要识别标记定位落点；有效四角用于图像对准。 |
| 下降、尚未承托 | 按锁定的笛卡尔目标下降，不再要求实时看到 ID `13`。 | 有新鲜且有效的 ID `13` 四角时，图像误差修正末端三轴线速度（包括竖直方向）；观测过期（默认 `0.13 s`）或不可用时，回退到锁定落点的笛卡尔控制，不因丢标立即停降。 |
| 检测到承托后 | 不再用图像控制下降；根据 MuJoCo 接触力微调高度。 | 停止使用 ID `13` 四角反馈，此时预览提示 `no active feature` 是正常的；高度同样由接触力微调。 |

**松爪依据不是读到 ID `13`。** 方块须由支撑面稳定承托、中心处于目标水平容差内、速度足够低，三项连续达标才松爪。放置标记和 Viewer 方框不承重；撤离时再用松爪后的新图像与承托状态验收，成功后方框变绿。

代码入口：[从标记计算落点](src/vision.py#L173) · [锁定落点](src/task.py#L512) · [设置放置图像参考](src/task.py#L448) · [图像反馈与笛卡尔回退](src/kinematic_controller.py#L100) · [下降、承托与松爪](src/task.py#L457)。

## 演示视频

下列视频录制于**旧版真值跟踪模式**，只用于展示滑台运动和抓放流程，不代表新版视觉闭环。

| 机械臂 | 仿真方块质量 | 完整视频 |
| --- | ---: | --- |
| Franka Panda | 5 kg | [MP4 · 25.0 秒](docs/videos/panda-grasp-simulation.mp4) |
| KUKA iiwa14 | 5 kg | [MP4 · 26.8 秒](docs/videos/kuka-grasp-simulation.mp4) |
| UR3 | 100 g | [MP4 · 21.1 秒](docs/videos/ur3-grasp-simulation.mp4) |

视频的取件特写采用固定机位，浅蓝色轨道线是静止参照；画面同步显示方块水平速度、双指法向力和地面承托力。青色方框是目标区域；松爪后，方块仍在目标容差内并由地面稳定承托时变为亮绿色。方块移出容差或离地会恢复青色。方框不参与碰撞。重量与性能数据仅代表本仿真，不是真机负载额定值。

## 理论与代码入口

**执行顺序：** [main.py](main.py) 解析 `--config` → [`load_config()`](src/config.py#L6) 加载 YAML → [Simulator.run()](src/simulation.py#L93) 更新 MuJoCo 状态 → 状态机输出末端目标及夹爪指令 → 运动学求期望关节速度 → 动力学求力矩 → [BaseRobot.step()](src/robot.py#L58) 写入机械臂执行器；[`Simulator.step()`](src/simulation.py#L88) 同步更新滑台执行器并推进物理仿真。

### 抓放状态机切换图

**代码入口：** [`PandaGraspTask.update()`](src/task.py#L491)。`panda_grasp` 是历史注册名，Panda、KUKA 和 UR3 都用它。实线是正常抓放流程，虚线是重试或异常中止，框内英文与源码状态名一致。

```mermaid
flowchart TD
    INIT["MOVE_TO_INIT<br/>移动到初始位姿"]
    ABOVE["MOVE_TO_CUBE_ABOVE<br/>跟踪到方块上方"]
    OPEN["OPEN_GRIPPER<br/>张爪等待"]
    LOWER["MOVE_TO_GRAB_HEIGHT<br/>下降到抓取高度"]
    CLOSE["CLOSE_GRIPPER<br/>逐步闭爪"]
    VERIFY["VERIFY_GRASP<br/>用法向力反馈夹稳"]
    LIFT["LIFT_CUBE<br/>抬升方块"]
    CARRY["MOVE_TO_PLACE_ABOVE<br/>腕部寻找放置标记／移到放置点上方"]
    PLACE["MOVE_TO_PLACE_HEIGHT<br/>按已锁定目标下降，接触后调节承托"]
    RELEASE["RELEASE_CUBE<br/>逐步松爪"]
    RETREAT["RETREAT<br/>垂直撤离"]
    RETURN["MOVE_BACK_TO_INIT<br/>返回初始位姿"]
    DONE(["FINISHED · 完成"])
    FAIL(["FAILED · 中止"])

    INIT -->|初始位姿到位| ABOVE
    ABOVE -->|方块上方目标到位| OPEN
    OPEN -->|等待 0.1 s| LOWER
    LOWER -->|对准、速度匹配且方块仍在移动| CLOSE
    CLOSE -->|双指接触达阈值或闭爪斜坡结束| VERIFY
    VERIFY -->|双指法向力连续达标| LIFT
    LIFT -->|抬升完成且方块随动| CARRY
    CARRY -->|到达视觉落点上方，锁定落点| PLACE
    PLACE -->|位置、速度、承托连续达标| RELEASE
    RELEASE -->|松爪后等待稳定| RETREAT
    RETREAT -->|撤离位姿到位且新图像确认落点| RETURN
    RETURN -->|初始位姿到位| DONE

    LOWER -.->|未夹住且视觉丢失，抬爪重定位| ABOVE
    VERIFY -.->|确认超时，仍可重试| ABOVE
    VERIFY -.->|确认失败次数达到上限| FAIL
    LIFT -.->|夹爪升到位但方块未随动| FAIL
    CARRY -.->|持续滑移或夹持力不足| FAIL
    PLACE -.->|已到下降限位但承托不足| FAIL
    RETREAT -.->|撤离后不能确认落点| FAIL
```

为便于读图，通用异常没有逐状态画出：**任一运行阶段超时**都会中止；抬升、搬运、下降放置三段都监测持续滑移或夹持力不足。闭爪、抓取确认及持物阶段若计算出的单指夹持力超过上限，也会中止；已持物时保留最后的夹爪指令。

| 阶段 | 切换依据 |
| --- | --- |
| `MOVE_TO_INIT` → `MOVE_TO_CUBE_ABOVE` → `OPEN_GRIPPER` | 到达初始位姿，再跟踪到方块上方；张爪等待 0.1 秒，期间继续跟踪。 |
| `MOVE_TO_GRAB_HEIGHT` → `CLOSE_GRIPPER` → `VERIFY_GRASP` | 下降期间跟随方块，末端位姿、水平对准和水平相对速度同时达标，且方块仍在移动才闭爪；闭爪指令按步线性变化。双指初步接触或闭合斜坡走完后，转入力反馈确认。 |
| `VERIFY_GRASP` → `LIFT_CUBE` | 双指法向力连续达标才抬升。确认超时会尝试重新定位，达到失败次数上限则中止。 |
| `LIFT_CUBE` → `MOVE_TO_PLACE_ABOVE` → `MOVE_TO_PLACE_HEIGHT` | 抬升初段逐渐退出滑台速度跟踪；确认方块随夹爪升高后再横向搬运；识别 ID `13` 并到达目标上方后锁定落点，进入下降。全程监测夹持力和滑移。 |
| `MOVE_TO_PLACE_HEIGHT` → `RELEASE_CUBE` | 下降到承托面，位置、速度和承托力连续达标才松爪，不靠末端 Z 到位直接松爪。 |
| `RELEASE_CUBE` → `RETREAT` → `MOVE_BACK_TO_INIT` → `FINISHED` | 逐步张爪并垂直撤离；收到松爪后的相机画面且确认方块在放置区，才允许回位完成。抬升或搬运异常时进入 `FAILED`，保持最后的夹爪指令，不自动松爪。 |

#### 移动目标如何产生、跟踪和交接

1. **送件**：[`MovingPickup.command()`](src/pickup.py#L56) 给水平滑台的滑动关节发送 `q_slide_ref = amplitude * sin(2 * pi * t / period)`。方块仍是受重力的 `freejoint`，靠滑台接触摩擦移动；没有逐步改写方块坐标，也没有把方块绑定到夹爪。
2. **追踪**：[`_track_pickup()`](src/task.py#L243) 使用视觉估计的方块世界坐标和图像帧间速度，更新状态机的空间参考和两种模式共用的线速度前馈。接触前空间参考遵循 `p_des = p_cube + [0, 0, height]`。初步接触后，锁存当时的方块相对滑台偏移并跟随滑台，避免夹爪推着物块改变自己的参考目标。
3. **闭合与离台**：[`_reached()`](src/task.py#L358) 检查位姿，[`_pickup_synchronized()`](src/task.py#L307) 再检查水平位置误差和相对速度，并要求方块视觉估计速度不低于 `min_pickup_speed`，避免在滑台折返、方块接近静止时闭爪。双指法向力达标后开始抬升；[`_lift_with_pickup()`](src/task.py#L286) 在方块开始离台时平滑减弱横向随动，抬高约 15 mm 后退出，避免滑台尚未脱离时拖拽方块。随后搬到由放置标记定位的放置区。

#### 视觉定位与失视处理

代码入口：[`WorkspaceVision.update()`](src/vision.py) 渲染一张 RGB，调用 [`ArucoTracker.detect()` 和 `measure()`](src/aruco_markers.py) 解码、细化四角并估计位置。先用已知边长与标记面的标定朝向做平移拟合；滑台和放置标记还约束在各自已知的水平高度上。方块面倾斜时可尝试方形标记的 `SOLVEPNP_IPPE_SQUARE`，利用正深度、重投影误差和面朝向筛选解。**这里的深度由 RGB 四角与标记几何算出，不是深度图。**

```text
f         = H / (2 * tan(fovy / 2))
(x_i,y_i) = ((u_i-cx)/f, (v_i-cy)/f)     # 像素坐标 → 光学归一化坐标
X_cam_i   = R_cam_tag * X_tag_i + t_cam_tag
(x_i,y_i) ≈ (X_cam_i.x / X_cam_i.z, X_cam_i.y / X_cam_i.z)
p_marker_world = R_world_optical * t_cam_tag + t_world_optical
p_cube_world   = p_face_world - outward_normal * face_distance
p_goal_xy      = p_marker13_world.xy + marker_to_goal_xy
```

光学坐标采用右、下、前；MuJoCo 相机采用右、上、后，代码用 `diag(1,-1,-1)` 转换。腕部光学位姿随机械臂运动更新，仿真读取同一帧的 `cam_xmat/cam_xpos`，但视觉路径不读取物块或滑台的真值位姿。PBVS 的 `p_des` 由上述世界系估计和任务高度生成。

- **跟踪：** 根据方块标记表面和已知半边长估计中心，多帧带时间戳的位置拟合速度。遮挡时间短且滑台标记仍可见时，用最近观测到的方块–滑台相对偏移继续跟踪。若两者都无法给出有效定位，无稳定夹持时抬爪重试，持续丢失时中止。滑台仍独立往复，不会为等夹爪而暂停。
- **持物：** 对齐图像采集时刻的末端位姿与方块中心，记录方块相对夹爪的偏移。持物期间若挡住标记，使用末端正运动学传播该偏移；恢复可见后结合双指力检查滑移。搬到放置标记附近时先对齐方块中心，再下降，用承托力决定松爪时机。
- **验收：** 松爪并撤离后，使用新图像检查方块位置和速度，同时核对地面承托。通过后放置框才会显示绿色并允许回位；腕部相机回位后可能看不到落点，方框保留本轮验收结果。

这是一套**带 ArUco 标记、已标定腕部相机**的仿真方案，默认方块近似轴对齐，抓取朝向由 `task.target_quat` 给定；不做任意物体识别或通用 6D 位姿估计。

### 固定版与移动版对比

两版共用 14 个状态。变化集中在取件到离台这一段：**状态机决定跟谁、何时闭爪、何时退出跟踪；微分逆运动学把移动参考转成关节速度。** 下图省略两版共用的中止和重试分支，完整条件见上图。

```mermaid
flowchart TD
    START["共同起点：MOVE_TO_INIT"]
    subgraph FIXED["固定物块"]
        direction TB
        F1["记录物块位置，接近并张爪"]
        F2["下降到固定抓取点"]
        F3["原位闭爪并确认夹稳"]
        F4["固定水平位置，垂直抬升"]
        F1 --> F2
        F2 -->|抓取位姿到位| F3
        F3 -->|双指法向力连续达标| F4
    end
    subgraph MOVING["移动物块"]
        direction TB
        M1["每步更新物块位置和速度，随动中张爪"]
        M2["边跟踪边下降"]
        M3["随动中闭爪并确认夹稳；接触后以滑台作参考"]
        M4["抬升初段仍随动，升高约 15 mm 后退出跟踪"]
        M1 --> M2
        M2 -->|位姿到位、速度匹配且物块仍在动| M3
        M3 -->|双指法向力连续达标| M4
    end
    START --> F1
    START --> M1
    F4 --> END_FLOW["共同流程：搬运 → 承托达标 → 松爪 → 回位"]
    M4 --> END_FLOW
```

| 开始闭爪的判定 | 固定物块 | 移动物块默认配置 |
| --- | --- | --- |
| 末端位置和姿态到位 | 要求 | 要求 |
| 夹爪与方块的水平位置误差 | 无单独判定 | ≤ 3 mm |
| 二者水平相对速度 | 无单独判定 | ≤ 1.8 cm/s |
| 观测到的目标水平速度 | 无单独判定 | ≥ 6.5 cm/s，避免在换向点附近夹取 |

位置反馈让夹爪追到方块，速度前馈则让夹爪在位置误差接近零时仍能跟着方块移动。两个模式都用标记几何和 RGB 四角做单目定位，并用多帧时间戳拟合短期速度。不同的是 PBVS 对三维位置误差闭环，IBVS 对图像误差闭环。任务将观测目标和速度前馈送给控制器。抓取朝向由 `task.target_quat` 给定。

### 控制闭环框图

机械臂走**视觉外环 → 微分逆运动学 → 关节速度内环 → 力矩执行器**；夹爪另走**双指法向力反馈 → 位置执行器**。状态机同时根据末端位姿、物体状态、夹持力和地面承托力决定何时切换阶段。

```mermaid
flowchart TD
    TASK["抓放状态机 + 夹持力反馈"]
    REF["任务速度前馈优先<br/>否则 NullObserver 输出零"]
    VISION["眼在手上 · RGB → ArUco 解码<br/>四角与单目三维定位"]
    SLIDE["滑台位置执行器"]
    MODE{"vision.servo_mode"}
    PBVS["笛卡尔位置反馈<br/>PBVS 或 IBVS 回退"]
    IBVS["IBVS：图像特征误差 → 交互矩阵"]
    IK["末端速度合成、限幅 → 阻尼最小二乘"]
    DSC["DSC 关节速度内环 + 积分"]
    ARM["机械臂力矩执行器"]
    GRIP["夹爪位置执行器"]
    SIM["MuJoCo · 机械臂、夹爪与自由方块"]

    TASK -->|目标几何与阶段| MODE
    MODE --> PBVS
    MODE --> IBVS
    VISION -->|三维目标位置| PBVS
    VISION -->|有序四角| IBVS
    PBVS -->|位置反馈| IK
    IBVS -->|有效四角：修正三轴线速度| IK
    IBVS -.->|放置阶段无有效四角或已承托| PBVS
    TASK -->|期望姿态| IK
    TASK -->|测得的水平速度| REF
    REF -->|末端参考速度| IK
    VISION -->|方块、滑台、放置标记观测| TASK
    SIM -.->|腕部图像与同帧相机位姿| VISION
    SLIDE --> SIM
    IK -->|期望关节速度 dq_des| DSC
    DSC -->|关节力矩 tau_cmd| ARM
    TASK -->|夹爪位置参考| GRIP
    ARM --> SIM
    GRIP --> SIM
    TASK -.->|积分模式、可选负载前馈开关| DSC
    SIM -.->|当前末端位姿、雅可比| IK
    SIM -.->|实际关节速度、惯性与偏置等| DSC
    SIM -.->|双指和地面接触力| TASK
```

实线是指令链，虚线是反馈和模式调度。调度入口是 [`Simulator.run()`](src/simulation.py#L93)，夹爪力反馈见 [`_regulate_grip()`](src/task.py#L350)，机械臂控制器的内部计算如下。公式用纯文本表示：`^T` 表示转置，`norm()` 表示欧氏范数，`clip(x, lo, hi)` 表示限幅；`dt` 是仿真步长，`k` 是当前步。

### 微分逆运动学：从视觉反馈求关节速度

**代码入口：** [`VelocityPDController.compute()`](src/kinematic_controller.py#L100)；世界系姿态误差见 [`orientation_error_world()`](src/kinematic_controller.py#L20)，雅可比见 [`BaseRobot.ee_jacobian()`](src/robot.py#L71)。

PBVS 与非图像引导阶段的末端速度及两种模式共用的逆解：

```text
e_p = p_des - p_ee
e_R = rotvec(Q_des * inverse(Q_ee))
xi_cmd = limit_twist(xi_ref + kp * [e_p; e_R])
J_inv = J^T * solve(J * J^T + lambda_sq * I, I)
dq_des = J_inv * xi_cmd
```

`Q` 是 `[w, x, y, z]` 四元数，`*` 在姿态误差式中表示四元数乘法。将误差四元数从左侧乘到当前姿态可得到目标姿态；将其转成世界系旋转向量后，与世界系几何雅可比 `J` 一起使用。末端速度向量按 `[线速度; 角速度]` 排列。`limit_twist` 分别限制这两部分的范数，**不是关节限速**。移动跟踪时线速度上限为 `0.24` m/s，用于同时跟上滑台并完成下降；不跟踪时仍使用普通限速，避免加快搬运和放置动作。三套配置都用 [`NullObserver`](src/observer.py#L89)。[`Simulator.reference_twist()`](src/simulation.py#L79) 优先选用任务给出的水平速度前馈 `xi_ref = [vx, vy, 0, 0, 0, 0]`；未跟踪滑台或方块时，`xi_ref = 0`。

阻尼最小二乘用于减轻奇异位姿附近的速度放大。令 `sigma_min` 为 `J` 的最小奇异值：当 `sigma_min < dls_eps` 时，`lambda_sq = dls_lambda^2 * (1 - (sigma_min / dls_eps)^2)`；否则阻尼为零。设 `dls_lambda: 0.0` 会改用 NumPy 伪逆。当前 `k_manip: 0.0`，未启用可操作度零空间项。

KUKA 的滑台零位设在世界系 `X = 0.68 m`，保持 20 cm 全行程与 4.8 s 周期，为末端朝下抓取时的伸臂姿态保留余量。`config/kuka.yaml` 提前启用奇异区阻尼（`dls_eps: 0.065`、`dls_lambda: 0.06`）。如果将滑台向外移动，别只检查末端是否能到达，还要检查整个下降过程的关节速度。KUKA 场景将 MJCF 的 `visual/map znear` 设为 `0.001`，防止腕部相机的近裁剪面切掉贴纸。

### IBVS：用四个 RGB 角点控制对准和下降

**代码入口：** [`ArucoTracker.detect()`](src/aruco_markers.py) 输出四个按 ID 对应的角点；[`CornerIBVS.compute_linear()`](src/visual_servo.py) 把四组图像误差转成 TCP 线速度。在目标姿态下，用相机内参、手眼外参、标记几何和状态机给出的目标相对位置投影四角 `s*`，无需拍参考图。抓取时目标高度来自 `task.grab_height`；放置时由锁定落点、夹持偏移和逐步更新的下降参考生成。当前点 `s` 来自实测 RGB 四角：即使标记中心已经对准，远处标记的四角仍比目标四角向内缩，控制器会继续靠近。

```text
s      = [x1, y1, x2, y2, x3, y3, x4, y4]  # 归一化像素坐标
error  = s - s*
L_i    = [ -1/Z_i      0    x_i/Z_i     x_i*y_i    -(1+x_i^2)    y_i
                0 -1/Z_i    y_i/Z_i     1+y_i^2      -x_i*y_i   -x_i ]
L      = stack(L_1, L_2, L_3, L_4) = [L_v, L_w]
L_v_mean = (L_v(current) + L_v(goal)) / 2
v_camera_relative = least_squares(L_v_mean, -ibvs_gain * error - L_w(current) * omega_camera)
```

`Z_i` 是交互矩阵的尺度系数，由相机标定、已知标记边长及角点的投影拟合估计；滑台和放置标记可用已标定的平面高度减少像素噪声。它不是从渲染深度图获取的，也不作为一个单独的闭环误差。状态机用同一组单目观测估计位置、速度和落点，未读取方块或滑台的仿真位置。控制器仍对移动目标加**速度前馈**（把视觉估计的目标速度叠加到末端速度指令），并把相机速度换算到夹爪 TCP。

抓取跟踪时，方块标记短时被挡可切换到可用的滑台标记，或使用限时的旧帧推算；取件目标完全失视时按状态机保持、重试或超时中止。放置对准与接触前下降改用 ID `13`，失视后的处理不同，见[放置标记与下降控制](#放置标记与下降控制)。抓放姿态仍由 YAML 给定。单目模式依赖标记尺寸与平面方向的标定，不能用任意未知尺寸物体替代标记。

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

**积分入口：** [`DSCController._update_integral()`](src/dynamic_controller.py#L97)；积分模式由 [`PandaGraspTask.arm_integral_mode`](src/task.py#L700) 通过 [`Simulator.compute_arm_torque()`](src/simulation.py#L73) 传入。

```text
delta_tau_I = dt * ki * M_arm * e_v
tau_I[k+1]  = clip(tau_I[k] + allowed(delta_tau_I), -I_limit, I_limit)
```

积分状态 `tau_I` 的单位是 N·m，`I_limit` 对应 `integral_torque_limit`。`allowed()` 是上式对抗饱和逻辑的简写：它按各关节剩余力矩限制增量，但允许反向积分退出饱和。夹稳前清零，抬升、搬运、下降放置时积分。松爪及回位阶段按 `exp(-dt / integral_release_time_constant)` 逐步卸载；任务中止时冻结。它校正负载造成的速度跟踪偏差，**不是**直接给末端位置误差加积分。

### 夹持与承托：分开确认“夹稳”和“放稳”

**夹持代码入口：** [`grip_force_target`](src/task.py#L333)、[`_contact_loads()`](src/task.py#L365) 和 [`_regulate_grip()`](src/task.py#L350)。理想对称侧夹由两指的摩擦力共同承担重量，力目标按每一指计算：

```text
W        = mass_cube * norm(gravity)
F_target = max(grip_min_force, grip_safety_factor * W / (2 * grip_friction))
```

Panda/KUKA 的 5 kg 方块目标为 **49.05 N/指**；UR3 的 100 g 方块受下限约束，目标为 **2 N/指**。若计算值超过 `grip_max_force`，任务中止而不是把目标截断后强行抬升。夹稳要求较弱一指至少达到目标的 90%、较强一指不超过上限，并持续 `grasp_stable_s`。力反馈调节的是位置执行器的预紧指令，`grip_friction` 用于估算夹持力，不会改变 MJCF 的物理接触摩擦系数。

**放置代码入口：** [`_place()`](src/task.py#L457) 先逐步下降，接触后用承托力微调高度；[`_supported_at_place()`](src/task.py#L417) 检查以下三项。

```text
norm(cube_xy - place_xy) <= place_xy_tol
norm(cube_linear_velocity) <= place_still_speed
min_support_ratio * W <= support_force <= max_support_ratio * W
```

三项连续达标 `grasp_stable_s` 后才进入松爪状态。松爪后撤离期间，状态机用新相机观测和承托状态验收并记录 [`placement_confirmed`](src/task.py#L429)，[`draw_scene()`](src/visualization.py#L55) 根据该记录更新方框颜色。这不是简单地判断“方块是否在方框内”。

## 如何修改 YAML

先复制对应配置到 `config/`，例如 `Copy-Item config/panda.yaml config/panda-custom.yaml`，保存后用 `python main.py --config config/panda-custom.yaml` 启动。例如，让 Panda 每次从同一初始位置送件，并将目标中心调到 `[0.60, -0.25]`（m）：

```yaml
vision:
  place_marker_xy: [0.60, -0.31]   # 场景里的放置标记位置，不是直接下达的机械臂目标
  marker_to_goal_xy: [0.00, 0.06] # 相机测到放置标记后，沿世界 Y 偏移 6 cm

task:
  randomize_xy: 0.0
```

把字段合并进现有区块，不要重复创建 `vision:` 或 `task:`。`randomize_xy: 0.0` 只禁用初始随机偏移，不会停止滑台。改放置位置后，确认腕部在观察点能看到 ID `13` 且落点可达；若希望 IBVS 在下降时继续用图像修正，还需让贴片在触地前尽量留在视野内。

| 视觉配置 | 含义和默认值 |
| --- | --- |
| `vision.enabled` | 默认 `true`。`false` 只用于真值对照，此时使用 `task.place_pos`，同时将 `vision.servo_mode` 设为 `pbvs`。 |
| `vision.servo_mode` | `pbvs` 或 `ibvs`；Panda、KUKA 默认 `ibvs`，UR3 默认 `pbvs`，修改后重新启动。 |
| `vision.ibvs_gain` | 图像误差反馈增益，单位 `1/s`，只影响 IBVS。Panda、KUKA 为 `5.0`，UR3 为 `4.5`。 |
| `vision.camera`、`rate_hz`、`width`、`height` | 默认 `wrist_cam`、`30` Hz（按仿真时间）、`960×720`（PBVS、IBVS 共用）。使用与末端刚性固定的相机。分辨率不能超过模型的离屏缓冲区大小。 |
| `vision.cube_side_normal_xy`、`slide_marker_z`、`place_marker_z` | 单目几何标定：侧面标记的水平单位法向、滑台和放置标记的表面高度（m）。改了贴片高度或侧面安装朝向时，需要同步调整。 |
| `vision.slide_aux_from_primary_xy` | 可选。备用滑台标记 ID `14` 相对主滑台标记 ID `12` 的世界系 `[dx, dy]`（m）；两片标记等高。KUKA 默认启用，移动任一标记后需要同步更新。 |
| `vision.show_preview` | 三套配置默认 `true`，另开 OpenCV 窗口；设为 `false` 只关预览，不关视觉控制。 |
| `vision.place_search_xy` | 未识别放置标记时，用此世界系 `[x, y]` 移动腕部进行观察（高度使用 `task.init_pos` 的 Z）。它只是观察点，不是目标落点。 |
| `vision.marker_to_goal_xy`、`place_marker_xy` | 放置标记到目标中心的世界系偏移、可选的场景标记位置，单位 m。未设置 `place_marker_xy` 则用模型内标记位置。 |
| `vision.cube_half_size` | 默认 `0.02` m，用于从可见面回推方块中心，也用于由放置标记估计方块落地中心高度；改尺寸时需同时调整 MJCF 中的方块和标记。 |
| `vision.predict_age_s`、`max_age_s`、`occlusion_age_s`、`loss_timeout_s` | 默认 `0.08 / 0.13 / 0.65 / 1.0` s，分别约束外推、观测新鲜度、利用滑台估计遮挡方块的最长时间，以及连续丢失后的等待时间。 |

| 运动配置 | 默认值和修改建议 |
| --- | --- |
| `simulation.moving_pickup.amplitude` | 相对零位的单侧行程（m）；Panda `0.12`、KUKA `0.10`、UR3 `0.105`，对应 **24 / 20 / 21 cm** 全行程。Panda/KUKA 沿世界 X，UR3 沿世界 Y；轴向在 MJCF 的 `pickup_slide_joint` 中。改大前先确认端点可达，且不超过执行器 `ctrlrange`。 |
| `simulation.moving_pickup.period` | 默认 **4.8 s**；峰值参考速度为 `2 * pi * amplitude / period`，Panda、KUKA、UR3 分别约 **15.7 / 13.1 / 13.7 cm/s**。这是滑台指令的峰值，不等于方块在闭爪一刻的实测速度。若跟不上，先增大周期或减小行程。 |
| `task.track_xy_tol`、`task.track_speed_tol` | 移动模式下闭爪前的水平位置和速度误差上限，默认 `0.003` m 和 `0.018` m/s。先检查跟踪误差，不要只靠放宽门槛来提高成功率。 |
| `task.min_pickup_speed` | 三份配置均设为 `0.065` m/s；方块估计速度低于此值时继续跟踪，不闭爪。若刻意把滑台调得很慢，需要同时调低这个门槛；设 `0.0` 可取消最低速度检查。 |
| `kinematic_controller.tracking_linear_vel_limit` | 有移动目标速度前馈时的末端线速度上限，默认 `0.24` m/s；其他阶段沿用 `ee_vel_limit` 的线速度 `0.10` m/s。 |

要改其他机械臂，先从各自的配置复制；三台机器人的末端 site、关节顺序和安全高度不同。

| 配置 | 控制点 `ee_site` | 初始末端 `init_pos`（m） | 默认放置中心（m，近似） | `safe_lift_height`（m） |
| --- | --- | --- | --- | ---: |
| [Panda](config/panda.yaml) | `gripper` | `[0.60, 0.00, 0.25]` | `[0.60, -0.30, 0.01]` | 0.15 |
| [KUKA](config/kuka.yaml) | `tool0` | `[0.74, 0.00, 0.25]` | `[0.74, -0.30, 0.01]` | 0.15 |
| [UR3](config/ur3.yaml) | `grasp_tcp` | `[0.10, -0.34, 0.21]` | `[-0.10, -0.34, 0.01]` | 0.12 |

### 先改位置、重量或摆放容差

| 想改变什么 | 改哪里 | 注意事项 |
| --- | --- | --- |
| 放置位置 | `vision.place_marker_xy` 或 MJCF `place_vision_marker` | 移动放置标记后，目标中心和方框随视觉观测改变。`task.place_pos` 只用于真值对照。 |
| 方块起点与随机范围 | MJCF 中 `body name="cube"` 的 `pos`；`task.randomize_xy` | `randomize_xy` 是 X、Y 各自的初始随机偏移上限（m）；设为 `0` 固定滑台上的初始偏移；移动模式下调整物块初始位置时，确保方块完整落在滑台面上。 |
| 抬升或取件高度 | `task.safe_lift_height`、`task.grab_height` | 前者决定安全高度与抬升量，后者是抓取时相对方块中心的 Z 偏置（m）。增高前检查机械臂可达性。 |
| 初始位姿与抓取朝向 | `task.init_pos`、`task.target_quat`、`robot.initial_qpos` | `target_quat` 是非零的 `[w, x, y, z]`，代码会归一化。`initial_qpos` 是各关节初始角（rad），需与 `joint_names` 顺序及初始末端位姿匹配。不要在机器人之间直接复制初始角或四元数。 |
| 物体实际质量 | [Panda XML](model/panda/panda.xml#L276)、[KUKA XML](model/kuka/iiwa14.xml#L169) 或 [UR3 XML](model/ur3/ur3.xml#L223) 中 `cube` 的 `<geom mass="...">`（kg） | 保留 `<freejoint/>`。若要做对照，可在模型原目录复制 XML 并在 YAML 改 `simulation.model_path`，以保留相对的网格和 include 路径。不要用 `payload_mass` 代替真实质量。 |

### 再调抓取、放置或控制参数

| YAML 区块与参数 | 含义和修改建议 |
| --- | --- |
| `simulation.model_path`、`duration` | 配置放在 `config/` 时，相对模型路径以仓库根目录为基准。`duration` 为仿真秒数，设得太短会在放置前结束。 |
| `simulation.viewer_camera` | MuJoCo 主窗口的初始视角。三套配置均为 `free`；配置为其他命名相机只改变主窗口显示，不改抓放取图。 |
| `robot` 与 `task.type` | `robot.type`、`joint_names` 和 `ee_site` 需与模型匹配；前 `len(joint_names)` 个执行器必须是机械臂的力矩执行器，且顺序与 `joint_names` 一致；夹爪执行器排在其后。`task.type` 保留 `panda_grasp`。 |
| `task.finger_joints`、`gripper_actuators`、`gripper_open`、`gripper_close` | 指定两个手指关节和夹爪位置执行器。开闭参考值以 m 为单位；必须满足执行器 `ctrlrange` 下限 < `gripper_close` < `gripper_open` <= 上限，以保留闭合预紧余量。KUKA 和 UR3 各用一个执行器带动联动双指。 |
| `task.pos_tol`、`quat_tol`、`gripper_wait_steps`、`max_steps_per_phase` | 末端到位的距离（m）及角误差（rad）；闭合斜坡和普通阶段超时用步数。缩小容差可能导致到位超时。夹爪抓不住时，不要先放宽容差。 |
| `task.lift_duration_steps` | 抬升目标使用五次多项式过渡，默认持续 250 步；这是目标的过渡时间，实际抬升还需等待末端到位并确认方块随动。 |
| `task.grip_friction`、`grip_safety_factor`、`grip_min_force`、`grip_max_force` | 定义单指目标的摩擦估计、安全系数和力范围（N）。默认 `grip_friction: 0.75`、`grip_safety_factor: 1.5`、下限 `2.0` N；Panda/KUKA 上限 `80.0` N，UR3 为 `8.0` N。不能只提高上限就假定执行器有足够力。 |
| `task.grasp_stable_s`、`grasp_loss_s`、`max_grasp_slip`、`max_grasp_retries` | 源码缺省值依次为 `0.05` s、`0.05` s、`0.008` m、`3`。用于连续达标、防掉落和失败重试；UR3 配置的连续夹稳窗口为 `0.03` s。 |
| `task.place_xy_tol`、`place_still_speed`、`min_support_ratio`、`max_support_ratio` | 源码缺省值依次为 `0.012` m、`0.01` m/s、`0.9`、`1.2`。调整放置验收条件，而不仅是方框大小。 |
| `task.place_speed`、`place_timeout_s`、`max_place_depth`、`support_geom` | 源码缺省值依次为 `0.02` m/s、`15` s、`0.010` m、`ground`。KUKA 配置用 `22` s 等待承托力稳定，松爪判据不变。下降更慢时要留足放置超时；`support_geom` 必须是 XML 中承担放置承托的几何体名称。 |
| `observer.type` | 保持 `none`；视觉速度由任务传给运动学控制器，非跟踪阶段继续使用零参考速度。 |
| `kinematic_controller.kp`、`ee_vel_limit`、`dls_lambda`、`dls_eps` | `kp` 决定位姿误差转成末端速度的比例；速度上限按 `[m/s, rad/s]` 填写。接近奇异时优先检查可达性与初始姿态，再调阻尼。保留 `type: velocity_pd`、`k_manip: 0.0` 可复现默认控制设置；`damping` 是遗留键，当前控制器不读取。 |
| `dynamic_controller.filter_gain`、`kd`、`ki` | 分别控制滤波、关节速度反馈和积分。`ki: 0.0` 可用于无积分对照；默认使用 `type: dsc`。不要用积分增益解决目标不可达或夹爪打滑。 |
| `dynamic_controller.tau_limit`、`integral_torque_limit`、`integral_release_time_constant`、`payload_mass` | 总力矩和积分力矩上限都可用正标量或按关节顺序的列表（N·m）；卸载时间常数以秒计，前馈质量以 kg 计。保持 `payload_mass: 0.0` 可复现默认的物体重力前馈关闭策略。 |
| `logging.sample_every`、`plot` | 每隔指定仿真步数采样；设 `plot: true` 可在 Viewer 关闭后查看跟踪诊断图。 |

## 仿真验证

无需打开 Viewer，但视觉测试需要可用的 OpenGL 离屏渲染。仓库根目录运行：

```powershell
python -m unittest discover -s tests -v
```

[视觉测试](tests/test_visual_grasp.py)验证三台机械臂在 PBVS 和 IBVS 下均完成移动抓放；检查闭爪时的实际物块速度、放置标记移位后的落点，以及初始看不见物块时不使用真值来闭爪。KUKA 额外检查下降至夹稳期间的期望关节速度和实际末端速度峰值，避免只验证任务成功而遗漏抖动。两个模式的用例都禁止调用深度渲染；IBVS 另外检查抓取和放置阶段确实执行了四角图像反馈；改变空间位置指令不会改变该步的图像控制输出。[物理回归](tests/test_grasp.py)关闭视觉以隔离图形环境与测量误差，另外检查承托、夹持力超限、滑移、超时和固定物块对照模式。

## 调试建议

1. **先复现默认送件。** 设 `task.randomize_xy: 0.0`，保留滑台开启，观察末端是否跟上方块；调试时一次只改一个参数。
2. **未夹稳就中止：** 先看控制台的双指法向力，确认抓取高度、双侧接触与物体质量；检查执行器的 `forcerange` 以及目标是否超过 `grip_max_force`。
3. **抬升或搬运超时：** 先检查目标是否可达，以及是否触碰环境或触发力矩限幅。对比积分前后时保持质量、物体起点、前馈和其余增益不变。
4. **视觉目标丢失：** 在独立预览检查目标 ID 是否出现、白边和四角是否被夹爪遮挡。移动放置区较远时，同时调整 `vision.place_search_xy`，使 ID `13` 落在腕部视野内。
5. **方块落地但方框没变绿：** 查看最新相机画面中的方块位置，并核对支撑力与速度判定。

## 许可证

见 [LICENSE](LICENSE)。
