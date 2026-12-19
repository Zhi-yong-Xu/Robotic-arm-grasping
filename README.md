# MuJoCo 往复滑台移动方块抓放

让自由方块随往复滑台运动，在方块仍移动时完成夹取，最后搬到给定落点。跟踪使用 MuJoCo 的方块与滑台状态；没有相机参与闭环。区别不只是逆解多了一项前馈：状态机还需判断速度匹配，并在离台时平滑退出跟踪。

支持 **Franka Panda、KUKA iiwa14、Universal Robots UR3**。

## 演示与启动

| 机械臂 | 仿真方块质量 | 完整演示 |
| --- | ---: | --- |
| Franka Panda | 5 kg | [观看 MP4](docs/videos/panda-grasp-simulation.mp4) |
| KUKA iiwa14 | 5 kg | [观看 MP4](docs/videos/kuka-grasp-simulation.mp4) |
| UR3 | 100 g | [观看 MP4](docs/videos/ur3-grasp-simulation.mp4) |

观察滑台相对轨道线的往复运动，以及闭爪时屏幕上的实测方块水平速度。

放置框只用于显示，不参与碰撞；变绿代表落点验收。演示质量为仿真参数，不是真机额定负载。

在仓库根目录运行（Python 3.10、MuJoCo 3.11.0；图形窗口需要 OpenGL）：

```shell
python -m pip install mujoco==3.11.0 numpy scipy pyyaml matplotlib

python main.py --config config/panda.yaml
python main.py --config config/kuka.yaml
python main.py --config config/ur3.yaml
```

`python main.py` 默认选择 Panda。直接打开 XML 只加载模型，不会运行项目控制器。

## 抓放状态机

```mermaid
flowchart TD
    INIT["MOVE_TO_INIT<br/>到初始位姿"] --> ABOVE["MOVE_TO_CUBE_ABOVE<br/>读取位姿并跟踪方块上方"]
    ABOVE -->|末端位姿达标| OPEN["OPEN_GRIPPER<br/>保持张爪 0.1 s"]
    OPEN --> DOWN["MOVE_TO_GRAB_HEIGHT<br/>边跟踪边下降"]
    DOWN -->|位姿、水平位置及相对速度达标，方块仍在运动| CLOSE["CLOSE_GRIPPER<br/>逐步闭爪"]
    CLOSE -->|双指力达接触阈值或闭合斜坡结束| VERIFY["VERIFY_GRASP<br/>调节并确认夹持力"]
    VERIFY -->|夹持力连续达标| LIFT["LIFT_CUBE<br/>五次曲线抬升"]
    VERIFY -. "确认超时且仍可重试" .-> ABOVE
    VERIFY -. "重试耗尽" .-> FAIL(["FAILED · 中止"])
    LIFT -->|抬升到位且方块随动| ABOVE_PLACE["MOVE_TO_PLACE_ABOVE<br/>移动到配置的落点上方"]
    ABOVE_PLACE -->|末端位姿达标| LOWER_PLACE["MOVE_TO_PLACE_HEIGHT<br/>下降，接触后调节承托"]
    LOWER_PLACE -->|承托、位置、速度连续达标| RELEASE["RELEASE_CUBE<br/>逐步张爪并等待稳定"]
    RELEASE --> RETREAT["RETREAT<br/>向上撤离"]
    RETREAT -->|撤离位姿达标| HOME["MOVE_BACK_TO_INIT<br/>回到初始位姿"]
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

**切换规则：** 箭头表示允许转移的条件，不是定时播放。任一活动阶段超时可进入 `FAILED`；双指力持续不足、持物滑移、抬升后方块未随动、或下降限位内仍得不到承托，也会中止。持物异常时保持最后的夹爪指令，不强制张爪。撤离切换仅检查末端位姿；绿色方框另按方块状态和承托力计算，不是回位状态的触发条件。

[`PandaGraspTask.update()`：完整状态与异常路径](src/task.py#L329)

## 控制信号流

```mermaid
flowchart TD
    READ["MuJoCo · 读取当前步状态"]
    TASK["抓放状态机与夹爪力反馈"]
    IK["末端速度限幅 · 阻尼逆解"]
    DSC["动态面控制 · 关节速度积分"]
    WRITE["MuJoCo · 写入指令并推进一步"]
    READ -.->|方块与滑台的位置、速度| TASK
    TASK -->|位姿与水平速度前馈| IK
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

[`Simulator`：每步调用顺序](src/simulation.py#L78) · [`BaseRobot.step()`：力矩写入与物理步进](src/robot.py#L58)

## 数学过程与代码对应

本文用 $p$ 表示世界系位置，$Q$ 表示姿态四元数，$q$ 表示关节角；下标 $\mathrm{tcp}$ 指末端控制点，$\mathrm{ref}$ 指状态机参考，$\mathrm{xy}$ 指水平分量。$\mathrm{clip}(x,a,b)$ 表示限幅。位置用 m、时间用 s、力用 N。

### 1. 送件、随动与离台

滑台位置执行器接收正弦参考 $q_s^*$（不是直接改写物块坐标）；物块靠接触摩擦被带动。$A$ 为单侧行程，$T$ 为周期，$2\pi A/T$ 是滑台**指令**速度峰值，不等于闭爪时方块实测速度。

$$
q_s^*(t)=A\sin(2\pi t/T),\qquad \max_t|\dot q_s^*|=2\pi A/T
$$

方块位置来自 `data.xpos`，速度来自 `mj_objectVelocity`；滑台速度由滑动轴乘关节速度得到。 初步接触后锁存方块相对滑台的偏移 $d_0$，以滑台为参考，不让夹爪推动物块后改变自己的目标。$h$ 是当前接近或下降阶段的高度偏移；前馈只取水平分量。

$$
p_{\mathrm{ref}}=p_{\mathrm{track}}+h e_z,\qquad
p_{\mathrm{track}}=p_c \;\text{or}\; p_s+d_0,\qquad
\xi_{\mathrm{ref}}=[v_{\mathrm{track},x},v_{\mathrm{track},y},0,0,0,0]^{\mathsf T}
$$

闭爪除末端位姿达标外，还要求水平误差和相对速度足够小、目标本身仍在移动。$\epsilon_p$、$\epsilon_v$、$v_{\min}$ 分别对应 `track_xy_tol`、`track_speed_tol`、`min_pickup_speed`。

$$
\begin{aligned}
\|p_{\mathrm{ref},xy}-p_{\mathrm{tcp},xy}\| &\le \epsilon_p,\\
\|v_{\mathrm{track},xy}-v_{\mathrm{tcp},xy}\| &\le \epsilon_v,\\
\|v_{\mathrm{track},xy}\| &\ge v_{\min}.
\end{aligned}
$$

夹稳后，末端竖直参考使用五次抬升曲线 $10s^3-15s^4+6s^5$（$s$ 为抬升进度）；水平面将滑台每步位移和水平速度分别乘以随动系数 $w_f$。$c$ 是到目前为止观测到的最大相对初始高度增量（以 m 计）；升高约 15 mm 后不再随动。

$$
u=\min(1,c/0.015),\qquad w_f=1-(3u^2-2u^3),\qquad
\Delta p_{\mathrm{ref},xy}=w_f\Delta p_{s,xy}
$$

代码：[滑台命令](src/pickup.py#L56) · [参考构造](src/task.py#L153) · [闭爪条件](src/task.py#L182) · [随动退出](src/task.py#L167)。

### 2. 限幅与微分逆运动学

世界系位置误差为 $p_{\mathrm{ref}}-p_{\mathrm{tcp}}$，姿态误差为 $\operatorname{rotvec}(Q_*\otimes Q^{-1})$。误差四元数左乘当前姿态得到目标；两部分乘增益 $k_p$ 后叠加参考速度。随动时优先使用状态机的水平速度前馈，而不是再用观测器重复计算。

$$
\xi_{\mathrm{cmd}} = \xi_{\mathrm{ref}}+k_p\begin{bmatrix}p_{\mathrm{ref}}-p_{\mathrm{tcp}}\\\operatorname{rotvec}(Q_*\otimes Q^{-1})\end{bmatrix}.
$$

末端指令的线速度和角速度分别按范数限幅，再使用同一个世界系几何雅可比 $J$ 求关节速度。配置未开启可操作度零空间项。

$$
\dot q^* = J^{\mathsf T}(JJ^{\mathsf T}+\lambda^2 I_6)^{-1}\xi_{\mathrm{lim}},\qquad
\lambda^2=\lambda_0^2\max\left(0,1-\frac{\sigma_{\min}(J)^2}{\epsilon^2}\right).
$$

$\xi_{\mathrm{lim}}$ 是限幅后的六维末端速度，$\lambda_0$、$\epsilon$ 对应 `dls_lambda`、`dls_eps`。式中的逆矩阵在实现里用线性方程求解；`dls_lambda: 0.0` 则走 `pinv(J)`。这是末端速度限幅，不是固定的逐关节速度裁剪。

代码：[世界系姿态误差](src/kinematic_controller.py#L20) · [速度限幅和阻尼逆解](src/kinematic_controller.py#L94) · [末端雅可比](src/robot.py#L71)。

### 3. 动态面内环：关节速度到力矩

外环给出 $\dot q^*$，内环对关节速度闭环。$M_a$ 为机械臂惯性子矩阵，$b$ 为重力、科氏与离心偏置，$\tau_{\mathrm{passive}}$ 为仿真被动力矩。$\alpha$ 是速度指令的一阶滤波状态，滤波导数作为加速度项。

$$
\begin{aligned}
e_v&=\dot q^*-\dot q,\\
\dot\alpha_k&=g_f(\dot q^*-\alpha_k),\qquad \alpha_{k+1}=\alpha_k+\Delta t\,\dot\alpha_k,\\
\tau_b&=b-\tau_{\mathrm{passive}}+M_a(\dot\alpha_k+K_d e_v)+\tau_{\mathrm{payload}},\\
\tau_{\mathrm{cmd}}&=\mathrm{clip}(\tau_b+\tau_{I,k+1},-\tau_{\mathrm{lim}},\tau_{\mathrm{lim}}).
\end{aligned}
$$

积分加在**关节力矩内环**，不是对末端位置误差积分。积分增量 $\Delta t\,k_i M_a e_v$ 先受总力矩余量约束（饱和时允许向反方向积分），积分状态再单独限幅。设 $\tau_{\mathrm{pre}}=\tau_b+\tau_{I,k}$，以下向量的 `min`、`max`、`clip` 均逐关节执行：

$$
\begin{aligned}
a_-&=\min(0,-\tau_{\mathrm{lim}}-\tau_{\mathrm{pre}}),\qquad
 a_+=\max(0,\tau_{\mathrm{lim}}-\tau_{\mathrm{pre}}),\\
\Delta\tau_I&=\mathrm{clip}(\Delta t\,k_i M_a e_v,a_-,a_+),\\
\tau_{I,k+1}&=\mathrm{clip}(\tau_{I,k}+\Delta\tau_I,-I_{\mathrm{lim}},I_{\mathrm{lim}}).
\end{aligned}
$$

夹稳前清零，抬升／搬运／下降放置时积分，松爪及回位时按 $\exp(-\Delta t/T_I)$ 衰减，失败时冻结。三套配置都设 `payload_mass: 0.0`，因此 $\tau_{\mathrm{payload}}=0$；这不会删除机械臂的偏置补偿，也不会改变自由方块的重力。若配置正质量，现有可选项 $\tau_{\mathrm{payload}}=-J_v^{\mathsf T}(m_{\mathrm{ff}}g)$ 仅在抬升与搬运启用，下降放置时关闭。

代码：[`DSCController.compute()`](src/dynamic_controller.py#L114) · [抗饱和积分](src/dynamic_controller.py#L97) · [状态机积分模式](src/task.py#L476) · [可选物体前馈](src/dynamic_controller.py#L30)。

### 4. 夹稳、承托与松爪

**夹稳。** 方块实际重量 $W=m\|g\|$ 来自物理模型。以对称两指侧夹估算所需法向力，安全系数 $s_g$ 和等效摩擦系数 $\mu_g$ 分别由 `grip_safety_factor`、`grip_friction` 配置。更新的是夹爪位置参考 $u_g$，不是直接写入夹持力；指令还受执行器行程约束。`grip_friction` 只用于算力，不会改动模型的接触摩擦。$F_L,F_R$ 为两指实测法向力。

$$
\begin{aligned}
F^*&=\max\left(F_{\min},\frac{s_g W}{2\mu_g}\right),\\
e_g&=\min\big(F^*-\min(F_L,F_R),\,F_{\max}-\max(F_L,F_R)\big),\\
u_g^+&=u_g-\Delta t\,\mathrm{clip}(0.010e_g,-0.12,0.12).
\end{aligned}
$$

若 $F^*>F_{\max}$，任务中止；较弱一指至少达到 $0.9F^*$、较强一指不超 $F_{\max}$，并连续满足 `grasp_stable_s`，才进入抬升。持物时持续监测接触和相对滑移。

**承托。** 先以 `place_speed` 下降；到名义高度上方 25 mm 以内时，下降速度上限为 6 mm/s。首次满足 $F_s\ge\max(0.05\,\mathrm{N},0.05W)$ 时，将参考高度重置为当前实测值，避免累积下压；随后以实际向上承托力 $F_s$ 修正高度。$z_{\min}=z_{\mathrm{place}}-\texttt{max\_place\_depth}$。

$$
z_{\mathrm{ref}}^+=\max\left(z_{\min},z_{\mathrm{ref}}+\Delta t\,\mathrm{clip}\left(0.004\frac{F_s-W}{\max(1,W)},-0.003,0.015\right)\right).
$$

承托不足则再向下，过大则向上卸载。三项条件连续满足确认窗口才松爪，不按“末端到了 Z”或“识别到标记”直接松爪：

$$
r_{\min} W\le F_s\le r_{\max} W,\qquad
\|p_{c,xy}-p_{\mathrm{place},xy}\|\le\epsilon_{\mathrm{xy}},\qquad
\|v_c\|\le v_{\mathrm{still}}.
$$

$\epsilon_{\mathrm{xy}}$、$v_{\mathrm{still}}$ 对应 `place_xy_tol`、`place_still_speed`；$r_{\min},r_{\max}$ 对应 `min_support_ratio`、`max_support_ratio`。方块位置、速度与承托力都从 MuJoCo 得到；松爪后绿色方框会随验收结果重新计算。

代码：[单指目标力](src/task.py#L202) · [夹爪反馈](src/task.py#L219) · [接触力读取](src/task.py#L234) · [下降与承托调节](src/task.py#L297) · [松爪条件](src/task.py#L282) · [最终验收](src/task.py#L292)。

## 配置指南

从 [Panda](config/panda.yaml)、[KUKA](config/kuka.yaml) 或 [UR3](config/ur3.yaml) 复制配置到 `config/`，通过 `--config` 指向副本。

| 修改目标 | YAML 字段 | 建议 |
| --- | --- | --- |
| 滑台运动 | `simulation.moving_pickup.amplitude`、`period` | 单侧行程（m）与周期（s）。三套场景默认周期均为 4.8 s。 |
| 动中闭爪 | `task.track_xy_tol`、`track_speed_tol`、`min_pickup_speed` | 同时检查位置、相对速度和是否仍在运动。 |
| 放置位置 | `task.place_pos` | 世界系位置（m）。落点必须可达且位于承托面上；修改后重新启动。 |
| 起始位姿和抓取高度 | `task.init_pos`、`target_quat`、`grab_height`、`safe_lift_height` | 位置和高度用 m；四元数顺序为 `[w, x, y, z]`。 |
| 夹持与放置验收 | `task.grip_max_force`、`grasp_stable_s`、`place_xy_tol`、`place_speed` | 检查双指力上限、连续确认窗口、落点水平容差和接触前下降速度。 |
| 速度与积分 | `kinematic_controller.kp`、`dls_eps`、`dls_lambda`；`dynamic_controller.ki`、`integral_torque_limit` | 先确认轨迹可达与末端速度是否限幅，再调内环。不要用 `payload_mass` 代替真实方块质量。 |

## 验证与复现

```shell
python -m unittest discover -s tests -v
```

[回归测试](tests/test_grasp.py)检查动中夹取、夹持力、抗饱和和落点验收。

[LICENSE](LICENSE)
