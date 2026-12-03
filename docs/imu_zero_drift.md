# IMU 零点漂移：原因分析与修复

> 结论先行：剧烈运动手柄后“回到同一姿态、J4-J6 却不回零”，首要原因不是
> IMU 硬件漂移，而是 `teleop_piperx.py` 把**每一帧的旋转向量直接相加**。
> SO(3) 不可交换，绕一圈回到同一姿态后 `Σ so3_log(...)` 一般不为 0；摇得
> 越猛、路径越不接近原路返回，残留越大。已改为“启动锚点相对旋转”，并新增
> 只读探针 `tools/imu_drift_probe.py` 用来区分真正的传感器漂移和算法漂移。
>
> 实测（2026-12-03，can_lh）：静止 60 s 锚点法 `rel` 始终 0.00°，陀螺均值
> 0.005°/s；同一次剧烈摇动回位后 `rel ≈ 5.9°`，旧累加法 `inc ≈ 175°`。
> 传感器静止漂移被排除，算法是主因；剩余约 6° 需要进一步区分“人手回位
> 误差”还是“剧烈运动后的融合回差”。

## 1. 旧代码做了什么

`teleop_piperx.py` 原来的 IMU 更新（50 Hz）：

```python
step = so3_log(R_prev.T @ R_now)   # 这一帧的相对旋转，表达在上一帧坐标系
self.rot_acc[i] += step[i]         # 直接把旋转向量相加
self.rot_filt[i] = filter_axis(self.rot_filt[i], self.rot_acc[i], ...)
```

`so3_log` 返回的是旋转向量（axis-angle），不是普通的三维向量。旋转向量处在
不同的、随动的坐标系里，**不能直接相加**。正确的复合是矩阵/四元数相乘：

```text
R_now = R_anchor · exp(ω1) · exp(ω2) · … · exp(ωn)
```

而代码做的是 `ω1 + ω2 + … + ωn`。两者只在每步很小、且旋转近似可交换时接近；
一旦剧烈运动，BCH（Baker–Campbell–Hausdorff）公式里的交换子项不可忽略。
对于一条闭合姿态路径（起点=终点），矩阵乘积是单位阵，但旋转向量之和通常
不是零——这部分就是“零点漂移”。

### 1.1 数值验证（无需硬件）

`uv run python tools/imu_drift_probe.py --simulate` 生成一条 2 秒、50 Hz 的
光滑闭合姿态路径，起点和终点都是同一姿态：

| 摇动幅度 (x/y/z) | 单帧最大步长 | 旧算法 `Σlog` 残留 | 锚点法 `log(R0ᵀRN)` |
| --- | ---: | ---: | ---: |
| 30° / 30° / 15° | 3.26° | **6.29°** | 0.00° |
| 60° / 60° / 30° | 6.52° | **46.81°** | 0.00° |
| 90° / 45° / 45° | 8.47° | **94.46°** | 0.00° |
| 120° / 90° / 60° | 12.05° | **236.78°** | 0.00° |

对照实验：随机 40 步再**原路返回**，旧算法的残差是 0.000000°。这说明误差
不是浮点噪声，而是路径相关性——原路返回时每一步的逆恰好抵消；换一条路
回到同一姿态就会留下残差。

另一条更极端的闭环（40° 幅度、连续摇 10 圈）在 `docs/imu_drift_sources.md`
的复现里残差可达 **824°**，且随圈数近似线性增长；随机 25° 晃动的中位残差
约 10°。量级与上面的表一致：**越晃越偏**。

### 1.2 次要放大因素

1. **`MAX_IMU_STEP = 45°` 直接丢弃整帧**：CAN 短暂断流 + 快速甩动时，单帧
   相对旋转可能超过 45°，这一帧的角度被永久丢掉。多次发生就会累积成明显的
   零点偏移。
2. **超时 `resync` 丢弃 IMU 增量**：旧代码在数据恢复时把 `quat_prev` 设为
   当前四元数，中断期间手柄转过的角度被当作“没发生”，但 `rot_acc` 和锚点
   还是旧的——恢复后零点就偏了。日志里出现过多次“手柄数据超时”。新代码
   同样不追赶中断期间的运动，但会把当前手柄姿态和当前机械臂姿态一起设为
   新零位（clutch），输出保持连续。
3. **死区滤波**：`IMU_DEADBAND=0.2°` 会冻结很小的变化。它不会造成几十度的
   偏移，但会掩盖缓慢的真实传感器漂移。
4. **主入口与只读工具不一致**：`tools/show_handle.py` 一直用的是
   `R_rel = R0.T @ R_now` 的锚点法，所以用 `show_handle` 看可能不漂，而
   主遥操作会漂——这不是传感器的问题，是两套算法不一致。
5. **厂商自己的遥操也不是累加**：`3rdparty/UMA_Control` 的
   `teleop_single_arm_node.py` 在开启遥操时保存 `start_pose_matrix` 和
   `zero_matrix`，每帧用 `inv(start_pose_matrix) @ current_matrix` 求相对
   位姿，再作用到 `zero_matrix`。ROS bridge 也一样：
   `imu_callback` 里 `imu_diff = inv(imu_base) * cur_imu`，
   `publish_remote_pose` 里 `dt = inv(base_pose) * cur_pose`。都是“锚点
   相对变换”，没有逐帧累加。

## 2. 先判断：真传感器漂移，还是算法漂移？

新增的只读探针 `tools/imu_drift_probe.py` 不连接、不使能、不发送任何机械臂
指令，只读 UMA 示教器。

```bash
# 1) 无硬件，证明旧算法的路径相关性
uv run python tools/imu_drift_probe.py --simulate

# 2) 手柄放稳 60 s：测陀螺零偏 + 姿态漂移率
uv run python tools/imu_drift_probe.py --static --can can_lh --seconds 60

# 3) 边摇边看：rel=锚点法，inc=旧累加法
uv run python tools/imu_drift_probe.py --live --can can_lh
```

`--static` 会输出：

- 三轴陀螺均值/标准差/峰峰值（静止时均值应接近 0）；
- 三轴姿态漂移斜率（°/min）和合矢量最大偏移；
- IMU 姿态帧率（0 表示没有收到新帧，下面的数据不可信）。

`--live` 会同时显示：

- `rel`：`log(R_anchor^T @ R_now)`，锚点法，回到起始姿态应回到 0；
- `inc`：旧 `Σlog` 累加法，摇几下再回位会留下明显残差；
- 两者之差、陀螺合速度、IMU 帧率。

快速对照：`tools/show_handle.py` 默认就是锚点法，按 `r` 可重新锚点；如果
`show_handle` 里 J4-J6 回位正常、主遥操作不正常，基本可以确定是算法问题。

判读：

| 现象 | 结论 |
| --- | --- |
| 静止时 `rel` 基本不单调漂（几十秒内 < 1°），摇动回位后 `rel → 0`，但旧 `inc` 很大 | **算法漂移**，用第 3.1 节的锚点法 |
| 静止时 `rel` 就持续单调漂（几十秒内 > 几度），陀螺均值明显非零 | **手柄内部融合/零偏**，看 3.3–3.5 |
| 两者都有 | 先修算法，再用静止重锚处理剩余慢漂 |

参考：用户手册给出的姿态重复定位精度是 Rx 1.2°、Ry 2.1°、Rz 1.1°
（“返回同一位置的稳定性”）。**个位数度**属于正常回差；**几十度**不是硬件
指标能解释的。

## 3. 修复方案（按优先级）

### 3.1 主修复：锚点相对旋转（已应用到 `teleop_piperx.py`）

不再逐帧累加，而是保存启动时的锚点四元数，每次直接求相对旋转：

```python
# anchor()
self.quat_anchor = handle_quat(state)
self.rot_filt = [0.0, 0.0, 0.0]

# poll()
R_anchor = quat_to_mat(*self.quat_anchor)
R_now = quat_to_mat(*quat)
rel = so3_log(R_anchor.T @ R_now)   # 只算一次，路径无关
for i in range(3):
    self.rot_filt[i] = filter_axis(
        self.rot_filt[i], float(rel[i]), dt, IMU_TAU, IMU_DEADBAND
    )
```

优点：

- **路径无关**：同一姿态永远得到同一个 `rel`，回位就是 0；
- **小角度手感不变**：小步时 `log(R0ᵀR)` 与 `Σlog` 一阶等价；
- **超时不再留下永久零点偏移**：恢复时按 clutch 语义把当前手柄姿态和当前
  机械臂姿态一起设为新锚点，输出保持连续；不会像旧代码那样“丢一半增量、
  还继续用旧锚点”；
- 不需要再用 45° 阈值丢帧；姿态异常由 EMA 和 `MAX_STEP`/`MAX_FOLLOW`
  限速兜底。

乘法顺序要选对：这里用 `R_anchor.T @ R_now`，相对旋转表达在**锚点/手柄
本体系**，与旧代码 `R_prev.T @ R_now` 的小步极限一致，也符合“IMU 局部轴 ->
J4/J5/J6”的映射。官方 ROS bridge 的 `imu_diff = inv(imu_base) * cur_imu`
就是这个顺序；而 `teleop_state.py` 的 `build_horizontal_target` 用的是
`R_cur @ R_start.T`（世界系）再作用到末端位姿，那是给笛卡尔遥操用的，不要
直接照搬到关节映射上。

副作用/注意：

- 数据中断恢复时采用 **clutch 重锚**：机械臂保持不动，当前手柄姿态成为新的
  零位，中断期间的运动被有意丢弃。这样不会出现“人手还握着手柄、机械臂却
  按限速追赶几十度”的危险动作；代价是中断后零点会跟着当前姿态走，需要
  操作者知道这一点（界面会提示 3 秒）。如果更希望“保留绝对零点”，可以
  改成冻结输出、等手柄回到中断前姿态再恢复。
- `so3_log` 在 180° 附近有轴向跳变；J4–J6 限位是 ±135°，正常操作不应靠近
  死点（手册也写明“存在死点，不可多圈旋转”）。如果确实需要跨 180°，要做
  旋转向量分支连续性处理，而不是简单取 log。
- 不建议直接改成 ZYX 欧拉角：`show_handle.py` 用欧拉角是为了显示，但 J5
  可到 ±135°，欧拉角在 pitch ±90° 有万向锁；锚点旋转向量没有这个问题。

### 3.2 如果还有几度的慢漂：静止重锚（clutch）

传感器/融合仍有慢漂时，最实用的办法是“重新锚点”，而不是补偿：

- 在遥操作里增加 `r` 键：操作者把手柄放回想要的中间姿态，按 `r`；
- 同时执行：
  ```python
  self.quat_anchor = handle_quat(state)
  self.enc_prev = handle_enc(state)
  self.enc_acc = [0, 0, 0]
  self.enc_filt = [0, 0, 0]
  self.q_anchor = list(self.q)      # 当前机械臂姿态成为新的中位
  self.q_cmd = list(self.q)
  self.rot_filt = [0, 0, 0]
  ```
- 机械臂不会因为重锚而运动；它只是把“当前姿态”定义为新的零点。
- 这相当于遥操作里的 clutch/re-center，是处理残余漂移最可靠的手段。
- 也可以做“静止 N 秒自动重锚”，但自动重锚可能在操作者不知情时改变零点，
  更推荐手动按键。
- 厂商文档明确要求“会话中保持底座稳定，不要重置 IMU”，更严格的做法是
  数据中断/异常时先停止遥操，再重新使能并重锚；当前实现是在中断恢复时自动
  clutch 一次，输出连续但零点会跟着当前姿态走。

### 3.3 如果陀螺零偏/融合确实差：零偏校准或改用角速度

先用 `--static` 确认。若静止时陀螺均值明显非零，或 `rel` 持续漂：

- **启动零偏校准**：保持静止 1–2 s，取三轴角速度均值作为零偏 `b`，之后用
  `ω - b`。UMA SDK 的 0x288 角速度是 0.1°/s/LSB，量程足够。
- **ZUPT（零速修正）**：当 `|ω|` 小于阈值、`|a|≈g` 持续 N 帧时，更新零偏，
  并可选择重锚。
- **温度漂移**：剧烈运动后芯片温度变化会改变零偏。如果静止几分钟后漂移才
  稳定，先预热再标定；必要时做温度补偿（需要厂商提供温度-零偏曲线）。
- **自己积分角速度**：`R = R @ exp((ω-b)·dt)`，然后仍然用
  `log(R_anchor^T R_now)` 映射；**不要**再把每帧 log 相加。只有在确认手柄
  自带四元数比原始陀螺更差时才值得这么做。
- 注意：6 轴 IMU（无磁力计）的 yaw 不可观测，零偏/积分误差必然导致 yaw
  慢漂；这种情况下静止重锚是唯一实用的软件修复。

### 3.4 磁干扰 / 手柄内部融合

如果手柄内部用了磁力计，附近电机、金属、磁铁会造成 yaw 跳变；目前 UMA_SDK
公开的命令里没有专门的 IMU 校准命令（`MtResetCmd` 的文档用途是编码器
reset/calibration request，`ResetMode.ZERO/FACTORY`）。需要向 AgileX 确认：

- 手柄 IMU 是 6 轴还是 9 轴；
- 是否有固件层的 IMU 零偏/磁校准流程或升级；
- 剧烈运动后融合发散的已知问题。

注意：手册里的“长按内侧按键”是**手柄关节复位并使机械臂回零**，不是 IMU
校准，而且会让机械臂运动，不能当作漂移修复手段。白色/绿色指示灯的校准模式
针对摇杆和扳机，也不是 IMU。

### 3.5 不建议的做法

- **不要用“加一个固定补偿量”**：漂移随路径/温度/姿态变化，固定补偿会引入
  新的偏差。
- **不要用“把 45° 阈值调大”**：那只是少丢几帧，路径相关性还在。
- **不要用低通滤掉零点**：低通会让回位更慢，且无法消除闭合路径的残差。

## 4. 验证步骤

1. 离线：
   ```bash
   uv run python tools/imu_drift_probe.py --simulate
   ```
   确认旧算法在闭合路径上有大残差，锚点法为 0。

2. 只读实测（手柄，不接机械臂）：
   ```bash
   uv run python tools/imu_drift_probe.py --static --can can_lh --seconds 60
   uv run python tools/imu_drift_probe.py --live --can can_lh
   ```
   记录 `rel` 静止漂移率、陀螺零偏、IMU 帧率；摇动回位后 `rel` 应回到 0。

3. 主入口 dry-run：观察 J4–J6 显示，确认摇动回位后不再残留几十度。

4. 实机低速：清空工作空间，先 `--speed` 很小、`--live`，用同一套“摇动—
   回位”动作对比修复前后；确认断流恢复时输出保持、不追赶。

## 5. 实测记录（2026-12-03，can_lh）

设备：左示教器 `can_lh`，IMU 姿态帧率约 200 Hz。

### 5.1 静止 60 s

```text
陀螺均值：x +0.000, y +0.005, z -0.001 °/s
陀螺标准差：0.26 / 0.21 / 0.15 °/s
姿态漂移：三轴起止 0.00 -> 0.00°，斜率 0.00 °/min，合矢量最大偏移 0.00°
加速度模长均值：9.777 m/s²
```

结论：**静止时没有可测到的零点漂移**，陀螺零偏也接近 0。手柄内部融合在
静止状态下是健康的。

### 5.2 剧烈摇动后回到起始姿态

同一次 `--live` 运行，摇动后回到起始姿态：

```text
rel = [ -0.94, -5.79, +0.15 ]°   |rel| ≈ 5.87°
inc = [+147.67, -83.92, +49.04]° |inc| ≈ 174.9°
```

结论：

- 旧累加法残留 **175°**，与新遥操作代码无关（探针只做对照）；
- 锚点法残留 **约 5.9°**，其中 J5（对应 IMU pitch）约 5.8°，J4/J6 < 1°；
- 175° -> 5.9°，说明算法是主因，修复去掉了约 97% 的误差。

### 5.3 剩余 5.9° 怎么继续分

这 5.9° 还不能直接归因于传感器，因为“回到起始姿态”是手动的，人手回位本身
就有几度误差。建议做一次**可重复姿态**测试：

1. 把手柄放在桌面/夹具上，记下位置和朝向；
2. 启动 `--live`，此时锚点就在这个姿态；
3. 剧烈摇动后，把手柄放回**同一个桌面位置/夹具**，不要用手悬空保持；
4. 等 5 s，读 `rel`。

- 如果回到 < 1°：5.9° 主要是人手回位误差，修复已经足够；
- 如果仍稳定在 5–6°：是剧烈运动后的融合回差/姿态回差，建议加“静止重锚”
  或等融合收敛后再操作；
- 如果多次测试的残差方向/大小随机：更像人手/夹具重复性，而不是固定零偏。

## 6. 参考来源

更完整的资料核查、公式出处和逐条引用见同目录 `docs/imu_drift_sources.md`。

- Solà, Deray, Atchuthan, *A micro Lie theory for state estimation in robotics*,
  arXiv:1812.01537 — 指数/对数映射与 BCH 公式，说明 `log(exp(a)exp(b)) ≠ a+b`。
- Madgwick, *An efficient orientation filter for inertial and inertial/magnetic
  sensor arrays*, 2010 — 6 轴/9 轴姿态融合与增益。
- Mahony, Hamel, Pflimlin, *Nonlinear Complementary Filters on the Special
  Orthogonal Group*, IEEE TAC 2008 — 互补滤波与陀螺零偏。
- ROS `imu_filter_madgwick` 文档 — 实际工程中的增益、磁干扰处理。
- Laidig & Seel, *VQF: Highly Accurate IMU Orientation Estimation with Bias
  Estimation*, 2023 — 带零偏估计的现代融合方法。
- UMA_SDK `README.md`、`python/model/commands.py`、`python/core/uma_base.py`
  — `MtResetCmd` 的用途与编码器置零/复位；公开 API 未见专门的 IMU 校准命令。
- UMA_Control `uma_kinematics/agx_arm_ctrl/agx_arm_ctrl/teleop_single_arm_node.py`
  与 `teleop_state.py` — 厂商遥操用 `inv(start_pose) @ current` 的锚点相对
  变换（`build_horizontal_target`），不是逐帧累加。
- UMA_Control `uma_ros/scripts/uma_ros_py_node.py` — `imu_diff =
  inv(imu_base) * cur_imu`、`dt = inv(base_pose) * cur_pose`，同样是锚点法。
- 《六轴示教机械臂用户手册》2.6 节 — 姿态重复定位精度 Rx 1.2°、Ry 2.1°、
  Rz 1.1°，以及“存在死点、不可多圈旋转”的说明。
