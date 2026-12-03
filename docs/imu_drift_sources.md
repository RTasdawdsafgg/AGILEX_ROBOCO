# UMA 示教器 IMU 姿态“零漂”来源分析

本文只做资料核查与离线数值复现。证据分三类：本仓库 `teleop_piperx.py` 与
`3rdparty/UMA_SDK`、`3rdparty/UMA_Control` 的源码；SO(3) 与惯导的公开教材/论文；
IMU 姿态估计文献与厂商文档。实现改动与离线探针见同目录 `docs/imu_zero_drift.md`。

## 摘要

- **“晃动后回不到零”主要不是 IMU 漂移，而是把路径相关的量当成了可加量。**
  `rot_acc += log(R_prevᵀ R_now)` 在闭环上一般不为零：`Σlog ≠ log(Π)`。用同一套 `so3_log`、
  50 Hz 采样复现：40° 幅度晃一圈残差 **82°**，10 圈 **824°**；25° 随机晃动 2 s 中位 **10.3°**。
- **第二个独立成因**：修复前，单帧 >45° 被丢弃、CAN 超时后 `quat_prev` 重同步，两者都
  **永久丢掉那段旋转**，回位时正好少走那么多。
- **厂商自己的 ROS 实现就是锚点式**（`imu_base⁻¹ * imu_cur`，一次算相对旋转），且要求会话前
  “重置 IMU”、会话中**不要**重置、底座保持不动。
- **手柄 IMU 是 6 轴还是 9 轴、有无磁力计、有无硬件零位命令：公开资料查不到。** 两个仓库开放
  issue 均为 0，CHANGELOG 无 IMU 修复，SDK 只有编码器复位（`MtResetCmd`）。需实测（第 6 节）。

## 1. 数据通路与代码现状

### 1.1 手柄上报的 IMU 字段

| CAN ID | 内容 | 缩放 | 源码 |
| --- | --- | --- | --- |
| `0x488` | 融合后姿态四元数 w/x/y/z | int16 / 10000 | `UMA_SDK/python/model/update.py:102-110` |
| `0x288` | 角速度 x/y/z | 0.1 °/s per LSB | `.../update.py:92-100` |
| `0x188` | 线加速度 x/y/z | 1 mg per LSB | `.../update.py:82-90` |

`0x488` 是**已融合好的姿态**，不是原始陀螺。因此“换更好的滤波器”在这条通路上不成立，
除非放弃 `0x488`、改用 `0x288` 自己积分（见 5.4）。

### 1.2 修复前（HEAD 版本）的三处问题

```python
step = so3_log(R_prev.T @ R_now)      # 每帧增量旋转向量
self.quat_prev = quat
if norm(step) > radians(45):          # 超阈值
    warning = "IMU 单帧跳变，已忽略"   # ← 增量被永久丢弃
else:
    rot_acc[i] += step[i]             # ← 直接相加（主因）
    rot_filt[i] = EMA(rot_acc[i])     # tau=0.08 s，死区 0.2°
```

三处问题：① **增量求和路径相关**（第 2 节，主因）；② **>45° 单帧丢弃**，但 `quat_prev` 已推进，
这段旋转永久丢失；③ **`resync` 把 `quat_prev` 对齐当前四元数**，中断期间的旋转同样丢失。

`MAX_FOLLOW=0.3 rad≈17°` 会把目标限制在当前关节 ±17° 内：累积偏置到几十度时，
机械臂顶在夹紧边界上，看起来像“既不跟随、也回不到零”。

### 1.3 当前工作区

工作区已改为锚点式（`teleop_piperx.py:504-512`）：`rel = so3_log(R_anchorᵀ R_now)`，
每帧一次 `log`，`resync` 只重同步编码器、不动 IMU 锚点。第 2 节的机理因此消失；
**5.2 的“中断后追赶”已按 clutch 语义处理**（恢复时把当前手柄/机械臂姿态一起
重锚，输出保持连续）；5.3/5.5 的遗留风险仍在（±π 分支、死区与量化）。

## 2. 数学：闭环路径上 `Σ log` 一般不为零

### 2.1 结论与出处

`log` 是指数映射的逆，而指数映射**不是**群同态：

```
Exp(a)Exp(b) = Exp(a + b + ½[a,b] + …)     ⇒     log(Exp(a)Exp(b)) ≠ a + b
```

一阶修正为 `½ a×b`。Solà 等人在推导 `⊕/⊖` 时明确写“由于复合的**非交换性**，必须区分左/右版本”，
并给出 `τ^E = Ad_X τ^X`——同一物理增量在不同参考系下的切向量并不相等 [1]。Barfoot §7.1.5 专讲 BCH，
并强调指数映射只是**满射**、`|φ|<π` 才单射 [2]。于是对采样路径：

```
Σ_i log(R_iᵀ R_{i+1})  ≠  log(R_0ᵀ R_N)
```

路径闭合（`R_N=R_0`）时右边严格为 0，左边一般不为 0。这不是数值误差，是 SO(3) 的几何性质。
惯导里它的名字是 **coning error**：Savage 的降采样公式显式带 `δφ × Δα` 交叉项，说明“旋转矢量
不能直接相加”是该领域常识 [3][4]；Bortz 方程同样给出 `φ̇ = ω + ½φ×ω + …` [4]。几何上，闭环残差
等于路径在 S² 上围出的**立体角**（holonomy / 几何相位）[5]，所以随**幅度平方**增长。

### 2.2 数值复现（本机，与本仓库同一 `so3_log`）

构造严格回到单位元的光滑闭环 `r(t)=A·sin(2πt)e₁ + A·(1−cos2πt)e₂`，50 Hz 采样，
累加 `log(R_iᵀR_{i+1})`，与 `log(R_0ᵀR_N)=0` 比较（脚本 `/tmp/opencode/so3_table.py`，未入库）：

| 晃动幅度 A | 1 圈 | 3 圈 | 10 圈 |
| --- | --- | --- | --- |
| 5° | 1.4° | 4.1° | 13.7° |
| 10° | 5.4° | 16.3° | 54.5° |
| 20° | 21.5° | 64.6° | 215.5° |
| 30° | 47.6° | 142.7° | 475.7° |
| 40° | 82.4° | 247.2° | 823.9° |
| 60° | 172.1° | 516.3° | 1721.2° |

随机平滑晃动（3 个随机 Fourier 模态、25° 幅度、2 s、20 次）：中位 **10.3°**，范围 1.3°–29.4°。
对照：绕**单一轴**往返（可交换）残差 1.6e-15°，即数值零——复现方法本身无系统误差。

结论：**即使 IMU 完美无噪，修复前的代码在剧烈晃动后也会留下几十度持久偏置**，
且随晃动圈数近似线性累加（表中 N 列）——“越晃越偏”。这不是量化：`0x488` 的 1 LSB = 1e-4，
约 0.01°；即使按每帧独立误差估计，50 Hz × 10 min 的随机游走也只有 `√N·1e-4 rad ≈ 1°` 量级 [6]，
解释不了几十度。

## 3. 真实 IMU 漂移的标准修法，以及是否适用于此

### 3.1 误差来源

MEMS 陀螺的零偏（zero-rate offset）与零偏不稳定性是漂移主因，另有标度因数、轴间耦合、`g` 敏感度、
温漂；加速度计在动态加速度下会被误当作重力，磁力计会被电机/金属干扰 [7][8]。纯陀螺积分在几十秒内
即可漂到度量级，所以可用的姿态必须有重力（或磁）参考。

### 3.2 方法对照

| 方法 | 做什么 | 何时适用 | 本项目可用性 |
| --- | --- | --- | --- |
| 静态零偏标定 / ZARU | 静止时把陀螺均值当零偏减掉；ZUPT/ZARU 在检测到静止时更新 | 有明确静止段；ZARU 要求角速度显著小于零偏 [9] | 可用 `0x288` 做，但只改善自己积分的分支 |
| Mahony 互补滤波 | SO(3) 上的确定性观测器，用加计/磁修正陀螺，PI 增益在线估零偏 | 6 轴或 9 轴；对动态加速度敏感 [10] | 需原始 gyr+acc，`0x488` 拿不到 |
| Madgwick 滤波 | 四元数梯度下降，单参数 `β`；MARG 版含磁畸变与零偏补偿 `ζ` | 低算力、≥10 Hz；静态 RMS <0.6°，动态 <0.8° [8] | 同上 |
| ROS `imu_filter_madgwick` | 上述算法的 ROS 封装；`gain`(0.1)、`zeta`(0=关)、`use_mag`、`mag_bias_*` | ROS 系统默认选择 [11] | 不走 ROS，且无原始数据 |
| VQF | 准惯性系低通加速度，6D/9D 同时估计，含**静止零偏估计**与**磁干扰抑制**；统一参数、RMSE 2.9° | 想开箱即用、少调参；6D 时航向仍漂 [12][13] | 同上 |
| EKF / ESKF | 姿态与零偏入状态，IMU 传播 + 重力/磁/其他观测更新 | 有额外观测（轮速、视觉、UWB）时最优 | 无额外观测，收益有限 |
| 磁力计（9 轴） | 磁北约束航向，消 yaw 漂移；需硬铁/软铁标定与干扰检测 | 磁环境干净、需要绝对航向 [7][12] | 手柄是否有磁力计未知（第 6 节） |
| **重锚 / clutch（索引）** | 会话开始记录参考姿态，只用**相对**旋转；越界/暂停/重新使能时重记参考 | 遥操作通用做法：主手工作空间有限，靠 clutch 换手 [14][15][16] | **最适合**：不需原始数据，也不依赖绝对精度 |

关键限制：除 ZARU 只需陀螺外，其余滤波器都需要**原始 gyr+acc(/mag)**。本项目只有融合后的 `0x488`，
所以“换滤波器”不是可选项；能做的是 (a) 改相对旋转算法、(c) 静止重锚、(d) 用 `0x288` 另起一路。

## 4. UMA 手柄与厂商资料核查

### 4.1 已确认

- `UMA_SDK` 的 `MtResetCmd`（`ZERO/FACTORY`，CAN `0x100`）在 README 里明确是**“编码器复位/校准”** [17]；
  `UMA_Control` 的 `/reset_control` 同样注明“编码器复位” [18]。**没有 IMU 复位/零位命令。**
- `UMA_Control` 的 `/reset_pose` 是**软件重锚**：置 `update_imu=true`，下一帧把 `imu_base_quatd`
  设为当前四元数（`uma_ros_messenger.cpp:454-463, 551-560`）[18]。
- 同一文件里 IMU 增量是**锚点式、只做一次 log**：`imu_base_quatd.inverse() * cur_imu_quatd`（:559），
  厂商参考实现支持 5.1。
- 厂商对操作者的要求（中英文一致）[18]：“启动 bridge 前，将示教器按规定零位放平……在这个姿态重置 IMU”；
  “会话中保持底座稳定，**不要重置 IMU**”；“系统不测量重力，也不补偿示教器底座移动”；
  “会话期间映射保持不变，要换前向方向先失能再使能”。
- 产品页标称定位精度 **±1° / ±5 mm** [19]；手册表 2-6 标称重复定位精度 Rx 1.2°、Ry 2.1°、Rz 1.1° [20]。
  即厂商认为“回位误差 1–2°”正常，几十度属故障量级。

### 4.2 没有找到的（截至本次检索）

- **IMU 型号、6 轴/9 轴、有无磁力计**：手册只写“通过集成陀螺仪等传感器”，产品页与
  SDK/ROS 文档均未给出 [19][20]。CAN 协议只有姿态/角速度/线加速度，**没有磁场帧**——
  但这只说明“没有输出磁场”，不能证明“没有磁力计”。
- **任何 IMU 漂移、重标定、固件修复的 issue / commit / 论坛帖**：两个仓库开放 issue 均为 **0**；
  `UMA_SDK` 全部 7 个 commit 只有重命名与文档调整，CHANGELOG 无 IMU 条目 [21]。`UMA_Control` 唯一
  相关提交 `31aca35` 是“每次开启时对齐手柄水平前向、以实时机械臂位姿为起点、拒绝接近竖直的开启
  请求”，属**初始化/重锚**，不是漂移修复 [22]。
- **手柄固件升级途径**：README 的 `firmware_version` 是**机械臂** CAN 协议版本（pyAgxArm）[18]。

## 5. 建议（按影响排序）

### 5.1 锚点相对旋转（已实施，保持）【影响最大】

```python
R_rel = R_anchor.T @ R_now
r = so3_log(R_rel)                 # 只在这里取一次 log
r = unwrap_near(r, r_prev)         # 选离上一帧最近的等价旋转
out = r + out_offset
```

- `log(R_anchorᵀR_now)` 与路径无关，闭环必然回零（与厂商 `imu_base⁻¹*imu_cur` 一致）。
- **±π 跳变**：`log` 在 θ=π 不唯一（`|φ|<π` 才单射 [2]，四元数需对齐 `w>0` [1]）。J4/J5/J6 限位
  ±135°（2.356 rad）< π，映射后按关节限位夹紧并做“最近分支”即可不跨 π；不要依赖现在 `so3_log`
  里 `abs(theta-π)<1e-4` 的 `eig` 分支作为主路径。
- **大角度语义**：轴角分解在 90° 以上不再等于“三个关节各自积分”，手感会变；建议行程限制 ±90°，
  超出提示或自动重锚。
- **副作用（好的）**：中间帧丢失不再影响旋转，单帧跳变检测对旋转已无必要。

### 5.2 中断时不要“追赶”，让锚点跟着走【已实施】

原实现 `resync` 只重同步编码器，IMU 锚点不动 → 恢复后 `R_anchorᵀR_now` 包含
中断期间的运动，机械臂会去“追”：受 `MAX_STEP=1.15°/周期`、`MAX_FOLLOW=17°`
限制，约 57°/s 滑过去。人还握着手柄时这是危险的。现在采用 clutch 语义：
**输出保持不动，丢掉这段运动**，把当前手柄姿态和当前机械臂姿态一起设为新
零位（`Side.reanchor`）：

```python
# 恢复时
self._set_anchor(state, self.q)   # q_anchor←当前 q, quat_anchor←当前 quat
self.q_cmd = list(self.q)         # 输出不跳
self.notice_until = now + 3.0     # 界面提示
```

### 5.3 静止重锚 / 自动零位【强烈建议，成本低】

- 判据：`|ω|`（`0x288`）连续 ~0.3 s 小于阈值，且 `|Δquat|` 很小。
- 动作：`R_anchor ← R_now` 且 `out_offset ← out_current`（输出不跳）；或当 `|out| < 2°` 时把
  `out_offset` 归零（“吸附回零”，有 ≤2° 微动）。
- 等价于 ZUPT/ZARU 的“静止时把角速度约束为零” [9]，可吃掉残余零偏与量化游走，但不能替代 5.1。

### 5.4 陀螺零偏 / 角速度积分【可选，收益中，风险中】

- 静止时用 `0x288` 估零偏 `b`，之后 `R ← R·Exp((ω−b)dt)` 自积分，可做真正的 ZARU。
- 缺点：纯陀螺积分航向必漂（无磁、无其他观测）；`0.1 °/s` 量化在 50 Hz 下会累积；与 `0x488`
  混用会出现两套姿态。除非确认 `0x488` 融合有问题，不建议作主路径。
- 更有价值的用法是**交叉校验**：用 `ω·dt` 预测本帧应有的 `log` 并与实测比对，偏差大即判异常。

### 5.5 其他

- **死区**：`IMU_DEADBAND=0.2°` 作用在**累积目标**上，误差小于死区就保持不动，会留下最多 0.2°
  静态偏差；改为作用在增量或直接去掉更干净。
- **单帧阈值**：45°/帧 @50 Hz = 2250 °/s，接近常见陀螺量程上限；作为饱和/断线检测合理，但不应
  作为“丢弃”的理由（见 5.2）。
- **时间基准**：`dt` 用主循环周期而非 IMU 帧间隔；`state_sig` 只比较计数器，重复帧/乱序不会报警。
  建议记录 `imu_orientation_get` 的实际增量与时间戳。
- **双路一致性**：左右手柄同型号，可用“同一动作下两侧 `log` 的差异”做在线健康检查。
- **回归指标**：记录 `|log(R_anchorᵀR_now)|`，晃动后看回位残差，目标 <2°（对齐 [19][20]）。

### 建议汇总

| 优先级 | 改动 | 影响 | 改动量 | 主要风险 |
| --- | --- | --- | --- | --- |
| P0 | 锚点相对旋转 + 单次 log | 消除几十度路径相关偏置 | 小（已做） | ±π 分支、大角度手感 |
| P0 | 中断时锚点跟随、不追赶 | 消除中断后的错误追赶 | 小 | 丢失一段运动（可接受） |
| P1 | 静止重锚/自动零位 | 吃掉残余零偏与量化游走 | 小 | 误判静止会冻结映射 |
| P2 | 陀螺零偏估计/交叉校验 | 异常检测更可靠 | 中 | 两套姿态不一致 |
| P3 | 死区、日志、回归指标 | 可观测性与可维护性 | 小 | 无 |

## 6. 不能确认 / 需要实测

| 问题 | 现状 | 建议实验 | 判据 |
| --- | --- | --- | --- |
| 6 轴还是 9 轴、有无磁力计 | **未知** | 静止 10 min 看 yaw 是否缓慢回到同一值；旁边晃磁铁看姿态是否跳变；绕竖直轴转 360° 看回位误差 | 磁铁引起跳变 ⇒ 有磁力计且未做干扰抑制；yaw 单调漂移 ⇒ 6 轴或无磁融合 |
| 静止漂移率（°/min） | **已测（2026-12-03）**：60 s 内锚点法 `rel` 始终 0.00°，陀螺均值 0.005°/s | 可延长到 10 min 复测 | 当前结果说明静止无可见零漂 |
| 晃动残差是否与第 2 节量级一致 | **已测（2026-12-03）**：同一次摇动 `rel≈5.9°`、旧 `inc≈175°` | 用桌面/夹具做可重复回位测试 | 旧算法与第 2 节同量级 ⇒ 主因确认；`rel` 的 5.9° 需区分人手/融合 |
| `0x488` 是否用了加速度计（重力） | **未知** | 倾斜 90° 静止看 roll/pitch 是否稳定；快速平移看是否被线加速度污染 | 快速平移时姿态跳 ⇒ 用了加计且未做动态抑制 |
| 是否有硬件 IMU 零位命令 | **未找到** | 询问厂商/抓 `0x100` 反馈 | 若有，会话前硬件零位优于软件重锚 |
| IMU 帧率与丢帧率 | **未知** | 记录 `imu_orientation_get` 增速与主循环频率 | 帧率 < 2× 主循环频率则需重评采样 |

## 7. 参考资料

1. Solà, Deray, Atchuthan, *A micro Lie theory for state estimation in robotics*, arXiv:1812.01537（非交换性、左/右雅可比、四元数双覆盖）— https://arxiv.org/abs/1812.01537
2. Barfoot, *State Estimation for Robotics*, §7.1.3 指数映射（满射，`|φ|<π` 才单射）、§7.1.5 BCH — https://asrl.utias.utoronto.ca/~tdb/bib/barfoot_ser17.pdf
3. Savage, *Down-Summing Rotation Vectors for Strapdown Attitude Updating*, SAI-WBN-14019, 2017（旋转矢量合成的交叉项；检索时该 PDF 直链返回 404，内容可由 [4] 的引用与摘要确认）— https://strapdownassociates.com/Rotation%20Vector%20Down_Summing.pdf
4. Bridgman, Sparapany, *Runge-Kutta Approximations for Direct Coning Compensation Applying Lie Theory*, arXiv:2511.00412（Bortz 方程、圆锥误差）— https://arxiv.org/html/2511.00412v1
5. Berry, *Quantal phase factors accompanying adiabatic changes*, Proc. R. Soc. A 392 (1984)（几何相位/holonomy，闭合路径的立体角解释）— https://doi.org/10.1098/rspa.1984.0023
6. 四元数量化：`0x488` 为 int16/10000，见 `UMA_SDK/python/model/update.py:102-110` — https://github.com/agilexrobotics/UMA_SDK/blob/main/python/model/update.py
7. CEVA, *BNO08X Datasheet*（9 轴 SiP 组成与融合输出，用于对照 6/9 轴）— https://www.ceva-ip.com/wp-content/uploads/BNO080_085-Datasheet.pdf
8. Madgwick, *An efficient orientation filter for inertial and inertial/magnetic sensor arrays*, §3.4 磁畸变、§3.5 零偏补偿、§3.6 增益 — https://x-io.co.uk/downloads/madgwick_internal_report.pdf
9. Wahlström, Skog, *Fifteen Years of Progress at Zero Velocity: A Review*, arXiv:2008.09208（ZUPT/ZARU、零偏可观测性）— https://arxiv.org/abs/2008.09208
10. Mahony, Hamel, Pflimlin, *Nonlinear Complementary Filters on the Special Orthogonal Group*, IEEE TAC 53(5), 2008（显式互补滤波、在线零偏估计）— https://hal.science/hal-00488376/document
11. ROS `imu_filter_madgwick` 参数（`gain`、`zeta`、`use_mag`、`mag_bias_*`）— https://wiki.ros.org/imu_filter_madgwick
12. Laidig, Seel, *VQF: Highly Accurate IMU Orientation Estimation with Bias Estimation and Magnetic Disturbance Rejection*, Information Fusion 91 (2023) 187-204 — https://arxiv.org/abs/2203.17024
13. VQF 文档（`restBiasEstEnabled`、`magDistRejectionEnabled`、6D/9D 变体）— https://vqf.readthedocs.io/
14. *Disentangling Coordinate Frames for Task Specific Motion Retargeting in Teleoperation*, arXiv:2505.13054，Algorithm 1 “Relative Motion Retargeting”（clutch 时重置参考系）— https://arxiv.org/html/2505.13054v1
15. Liang et al., *Using dVRK Teleoperation to Facilitate Deep Learning…*, CASE 2017（脚踏 clutch 暂停遥操、相对位姿映射）— https://berkeleyautomation.github.io/teleop/documents/DY-Teleop-CASE-2017_final.pdf
16. Al-Mouhamed et al., *Qualitative Evaluation of Computer-Aided Teleoperation*, 2005（space indexing：冻结映射、在主手舒适区内重新定位）— https://faculty.kfupm.edu.sa/coe/mayez/Publications(pdf)/4th-IEEE-ACS-Conf.pdf
17. AgileX `UMA_SDK` README 与 `model/commands.py`（`MtResetCmd` = 编码器复位）— https://github.com/agilexrobotics/UMA_SDK
18. AgileX `UMA_Control` README / `arm_adaptance_guide.md` / `uma_ros/src/uma_ros_messenger.cpp`（`/reset_pose` 软件重锚、`/reset_control` 编码器复位、“不要重置 IMU”、“不测量重力”）— https://github.com/agilexrobotics/UMA_Control
19. 松灵 六轴通用示教器产品页（定位精度 ±1° / ±5 mm）— https://www.agilex.ai/products/universal-master-arm-teleoperation-leader-arm
20. 本仓库 `docs/六轴示教机械臂用户手册.md` 表 2-6（重复定位精度 Rx 1.2°、Ry 2.1°、Rz 1.1°）
21. `UMA_SDK` commit 历史与 CHANGELOG（7 个 commit，无 IMU 修复）— https://github.com/agilexrobotics/UMA_SDK/commits/main
22. `UMA_Control` commit `31aca35`（world frame 初始化对齐）— https://github.com/agilexrobotics/UMA_Control/commit/31aca359e5bd0909e00feb3bcd1b3c693724a175
