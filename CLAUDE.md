# AGENTS.md

UMA 遥操作示教器 + AgileX Piper 机械臂工具集。根目录 `teleop_piperx.py` 和
`tools/` 是本仓库代码，`3rdparty/` 是上游 SDK / 工作区。脚本可能连接真实硬件，
未明确要求时不要发送使能、运动、复位或失能指令。

## 环境与依赖

- 用 uv 管理环境，不要手动 `pip install` 或 `uv venv`：`uv sync` 会按 `uv.lock`
  创建/复用 `.venv`（Python >= 3.12）。
- 首次克隆后先 `git submodule update --init --recursive`；否则 `uv sync` 找不到
  editable 本地源。
- `pyagxarm` 指向 `3rdparty/pyAgxArm`，`uma-sdk` 指向 `3rdparty/UMA_SDK/python`，
  两者都是 editable 安装；改 SDK 直接改这些 submodule。
- 当前 `.gitmodules` 只有 `pyAgxArm` 和 `UMA_SDK`。`3rdparty/UMA_Control/` 目录
  存在但未纳入 git，是 ROS 2 / colcon 工作区，不是 pip 包；不要加入
  `pyproject.toml`，遥操作脚本也不依赖 ROS 2。
- 整个仓库移动位置后执行 `uv sync --reinstall`（editable 安装记录的是绝对路径）。
- `uv.lock` 需要提交。当前锁文件按清华镜像生成。
- 根 `pyproject.toml` 当前依赖：`numpy`、`scipy`、`pyagxarm`、`pyside6`、
  `scipy-stubs`、`sympy`、`uma-sdk`。`teleop_piperx.py` 的 IMU 旋转使用
  `scipy.spatial.transform.Rotation`；`show_handle.py` / `imu_drift_probe.py`
  直接使用 NumPy。`pyside6` / `sympy` / `scipy-stubs` 当前没有被遥操作脚本直接
  import，删除前先确认用途。
- `Calibration/` 是独立的 uv 项目（相机标定），有自己的 `pyproject.toml` 和
  `.venv`。运行前 `cd Calibration && uv sync`，不要把它和根环境混在一起。
- 根目录脚本用 `uv run python teleop_piperx.py ...`；`tools/` 脚本用
  `uv run python tools/<script>.py ...`。`tools/` 之间是顶层 import（例如
  `from show_handle import ensure_can_up`），所以直接执行脚本，不要用
  `python -m tools.<script>`。

## 硬件与安全

- SocketCAN，默认 1 Mbps；约定 `can_lh` = 左示教器、`can_la` = 左 Piper X、
  `can_ra` = 右 Piper X、`can_rh` = 右示教器。`tools/udev/80-agilex-can.rules`
  按 USB 序列号固定映射，安装命令为 `sudo tools/install_can_udev.sh`（需要 sudo
  密码，先停止遥操作）。接口名不能用 `can0..can3`：`gs_usb` 会先按枚举顺序占满
  这四个名字，udev 再做名字互换必然 `EEXIST`（`Failed to rename ... File exists`）
  并静默丢弃事件，映射就错位了。
- `teleop_piperx.py` 和 `tools/disable_piperx.py` 会核对实际接口的 USB 序列号与
  udev 规则；不一致直接报错。`tools/show_handle.py` 只检查指定接口是否存在、是否
  UP、波特率是否匹配，不核对 udev 序列号映射。接口未启动时会尝试
  `sudo ip link ...` 拉起；`disable_piperx.py` 只处理选中的臂，`show_handle.py`
  只处理指定的示教器。
- `teleop_piperx.py`：根目录单文件双侧遥操作入口（左 `can_lh/can_la`、右
  `can_rh/can_ra`）。默认 dry-run：会打开 CAN、连接双臂，但不使能、不发运动指令。
  `--live` 才使能双臂并以 `--home-speed` 回到固定零位（`0,0,0,0,0,0`，没有
  `--home-q`）；`--no-home` 只使能、保持当前位姿。速度硬上限 10%。扳机 >=30%
  夹爪闭合、<=10% 张开。ESC/q 退出默认保持使能停在最后姿态，
  `--disable-on-exit` 才失能。
- 固定零位落在 `piper_x` 预设的 J2 下限 / J3 上限上，这两个关节只能单向动；这是
  当前有意的默认行为。失能、回零都可能让机械臂因重力下沉，执行前确认已支撑或
  放置稳妥。
- `tools/show_handle.py`：只读显示单个示教器的 E1-E3、IMU、扳机、按键和映射后的
  J1-J6；默认 `can_lh`，位置参数可传 `can_rh`。`--once` 打印一次快照后退出。
  不使能电机、不发送运动指令、不独占 CAN 总线。
- `tools/disable_piperx.py`：默认 dry-run，只打印关节角和使能状态；`--yes` 才真正
  失能。`--sides both|left|right` 默认 both，`--can can_la` 可指定单臂。
- `tools/imu_drift_probe.py`：只读诊断工具。`--simulate` 不需要硬件，演示增量旋转
  向量求和的路径相关性；`--static` 测陀螺零偏/姿态漂移率；`--live` 对比锚点法和
  旧累加法，可写 CSV。
- 示教器 IMU 轴映射（左右臂相同，实测）：IMU yaw -> -J4、pitch -> -J5、
  roll -> -J6，详见 `docs/uma_handle_arm_mapping.md`。
- 当前只有 `teleop_piperx.py` 有速度上限 10%；不要引用不存在的 20% 左臂入口。
- 控制器报错时 `teleop_piperx.py` 会停止跟随（`following=False`）并保持当前指令，
  不会自动恢复；需要重新启动。示教器/机械臂数据中断时会按当前姿态重锚（clutch），
  不追赶中断期间的运动。
- 机械臂连接会先读固件版本、断开、再按匹配的 firmware profile 重连；这是正常流程，
  不是重复连接 bug。上游 API 的参数名就是拼写错误的 `firmeware_version=`，不要
  “修正”。

## 无需硬件的验证

```bash
uv run python -m py_compile teleop_piperx.py \
    tools/disable_piperx.py tools/imu_drift_probe.py tools/show_handle.py \
    tools/read_motor_current_torque.py
uv run python teleop_piperx.py --help
uv run python tools/imu_drift_probe.py --simulate
uv run python tools/disable_piperx.py --help
uv run python tools/show_handle.py --help
uv run python tools/read_motor_current_torque.py --help
uv lock --check
```

注意：当前没有 `--self-test` 入口；`show_handle.py` 也没有 `--simulate`，它的
`--once` 需要真实示教器。根目录没有项目级 pytest / lint / CI 配置；
`3rdparty/pyAgxArm/tests` 是上游测试，pytest 不在根依赖中。

## 工具地图

- `teleop_piperx.py`：双侧遥操作主入口。启动时核对 udev 序列号、拉起 CAN、打开
  两个 UMA 示教器和两个 Piper X；`--live` 使能并回固定零位；之后每周期读取关节角
  和示教器状态，编码器增量映射 J1-J3，IMU 锚点相对旋转映射 J4-J6，经过死区滤波、
  关节限位、单周期步长和相对实际位置超前量限制后发送 `move_js`。夹爪按扳机滞回
  控制。退出时发送当前关节角并默认保持使能。
- `tools/show_handle.py`：只读终端显示；提供 `ensure_can_up()`、`handle_ready()`、
  `draw()` 等可复用 helper，`imu_drift_probe.py` 会从这里导入。
- `tools/disable_piperx.py`：独立失能脚本，复用固件 profile 自动识别和 udev 序列号
  核对；默认 dry-run。
- `tools/imu_drift_probe.py`：IMU 漂移诊断；已直接使用 SciPy，不反向依赖
  `teleop_piperx.py`。
- `tools/read_motor_current_torque.py`：被动只读打印每个关节的电机电流和力矩
  估算。直接开 SocketCAN 套接字并只接收 `0x251~0x256`（内核过滤），不建
  pyAgxArm 会话、不发帧、不拉起接口，可与 `teleop_piperx.py --live` 并行；
  torque 按 `current × k × b × c` 本地计算（`--model` 默认 `piper_x`）。
  默认左右两臂、5 Hz，`--once` 单次、`--sides`/`--can` 选臂、`--hz` 调频率。
- `tools/install_can_udev.sh`：安装 `tools/udev/80-agilex-can.rules`，把四个 USB-CAN
  固定为 `can_lh/can_la/can_ra/can_rh` 并拉起到 1 Mbps；需要 root，先停止遥操作。
  如果报 `is still the kernel name`，拔插适配器后重跑。
- `tools/udev/80-agilex-can.rules`：CAN 接口名与 USB 序列号的绑定规则。
- `docs/`：`uma_handle_arm_mapping.md`（IMU 轴映射）、`imu_zero_drift.md` /
  `imu_drift_sources.md`（漂移分析与探针说明）、`六轴示教机械臂用户手册.md`。
- `Calibration/`：独立相机标定项目，不属于遥操作运行链路。
- 旧版 CLAUDE 提到的 `piper_common.py`、`teleop_piperx_left.py`、
  `teleop_piperx_dual.py`、`teleop_piperx_hold.py`、`teleop_piperx_direct.py`、
  `teleop_piper_test.py`、`teleop_piperx_pitch.py`、`uma_piperx_map.py`、
  `home_piperx.py`、`reset_piperx.py`、`read_*`、`check_piperx_zero.py`、
  `watch_handle_key.py` 当前都不在仓库树里，不要引用这些旧命令。

## PyCharm MCP

- 已通过 OpenCode 全局配置注册远程 MCP `pycharm`：
  `http://127.0.0.1:64462/stream`。
- 需要 PyCharm 正在运行并启用 MCP server；该地址只在本机有效，不要写进仓库的
  项目配置。
- 检查状态：`opencode mcp list`。
