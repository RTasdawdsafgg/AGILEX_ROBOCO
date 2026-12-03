# AGENTS.md

UMA 遥操作示教器 + AgileX Piper 机械臂工具集。`tools/` 是本仓库代码，`3rdparty/` 是上游 git submodule。脚本可能连接真实硬件，未明确要求时不要发送使能/运动/复位指令。

## 环境与依赖

- 用 uv 管理环境，不要手动 `pip install` 或 `uv venv`：`uv sync` 会按 `uv.lock` 创建/复用 `.venv`（Python >= 3.12）。
- 首次克隆后先 `git submodule update --init --recursive`；否则 `uv sync` 找不到 editable 本地源。
- `pyagxarm` 指向 `3rdparty/pyAgxArm`，`uma-sdk` 指向 `3rdparty/UMA_SDK/python`，两者都是 editable 安装；改 SDK 直接改这些 submodule。
- `3rdparty/UMA_Control` 是 ROS 2 / colcon 工作区，不是 pip 包，不要加入 `pyproject.toml`，`tools/` 下脚本也不依赖 ROS 2。
- 整个仓库移动位置后执行 `uv sync --reinstall`（editable 安装记录的是绝对路径）。
- `uv.lock` 需要提交。当前锁文件按清华镜像生成。
- 运行脚本用 `uv run python tools/<script>.py ...`。工具之间是顶层 import（如 `from piper_common import ...`），因此直接执行脚本，不要用 `python -m tools.<script>`。

## 硬件与安全

- SocketCAN，默认 1 Mbps；约定 `can_lh` = 左示教器、`can_la` = 左 Piper X、`can_ra` = 右 Piper X、`can_rh` = 右示教器。`tools/udev/80-agilex-can.rules` 按 USB 序列号固定这个映射，安装命令为 `sudo tools/install_can_udev.sh`（需要 sudo 密码，先停止遥操作）。接口名不能用 `can0..can3`：`gs_usb` 会先按枚举顺序占满这四个名字，udev 再做名字互换必然 `EEXIST`（`Failed to rename ... File exists`）并静默丢弃事件，映射就错位了。工具启动时会把实际接口的 USB 序列号和规则文件核对，不一致直接报错；`ensure_can_buses()` 的自动识别只在同一侧内进行（左 `can_lh/can_la`、右 `can_rh/can_ra`），不会跨侧回退到另一台机器上。接口未启动时会调用 `sudo ip link ...` 尝试拉起。
- `teleop_piperx_left.py --side right` 默认使用 `can_rh`（示教器）/ `can_ra`（臂）；左臂仍是 `can_lh/can_la`。
- 各入口的默认安全级别不同，不要一概而论：
  - `home_piperx.py`、`reset_piperx.py`、`disable_piperx.py`、`teleop_piperx_direct.py`：默认 dry-run，必须显式 `--yes` 才动作。
  - `teleop_piperx_left.py`：默认 dry-run，`--live` 才驱动；`--live` 启动即使能电机并移动到 `--ready-q`（默认中位姿，会立即运动；`--no-home` 只跳过移动）；速度硬上限 20%。
  - `teleop_piper_test.py`：默认仿真；加 `--arm-can` 只读，`--execute` 才发指令，且速度上限 10%。
  - `teleop_piperx.py`：根目录单文件双侧遥操作入口（左 `can_lh/can_la`、右 `can_rh/can_ra`）。默认 dry-run，`--live` 才使能并回 `--home-q`（默认全零）。ESC/q 退出默认保持使能停在最后姿态，`--disable-on-exit` 才失能；速度硬上限 10%。扳机 >=30% 夹爪闭合、<=10% 张开。
  - `teleop_piperx_hold.py`：`teleop_piperx.py` 的锚点保持分支，默认 dry-run、安全参数相同。运行中通信中断后不重锚，恢复后按限速追上中断期间的运动（含编码器绝对角追回）；控制器报错时暂停，故障清除后自动恢复。锚点唯一的前提是启动/使能时示教器已在磁吸底座上。
- 示教器 IMU 轴映射（左右臂相同，实测）：IMU yaw -> -J4、pitch -> -J5、roll -> -J6，详见 `docs/uma_handle_arm_mapping.md`。
- 速度上限由代码强制：回零/测试/直连脚本 10%，左臂遥操作 20%；不要绕过。
- 失能、复位、回零可能让机械臂因重力下沉，执行前确认已支撑或放置稳妥。
- 纯只读工具：`show_handle.py`、`read_handle_joints.py`、`read_arm_joints.py`、`check_piperx_zero.py`、`watch_handle_key.py`、`uma_piperx_map.py`。
- `open_piper()` 会先读固件版本、断开、再按匹配的 firmware profile 重连；这是正常流程，不是重复连接 bug。上游 API 的参数名就是拼写错误的 `firmeware_version=`，不要“修正”。

## 无需硬件的验证

```bash
uv run python tools/teleop_piperx_left.py --self-test
uv run python tools/teleop_piperx_dual.py --self-test
uv run python tools/teleop_piper_test.py --self-test
uv run python tools/show_handle.py --simulate --once
```

`uma_piperx_map.py --selftest` 目前在少量固定随机场景会报“未收敛”并以状态 1 退出，不能作为环境是否安装成功的判据。

根目录没有项目级 pytest / lint / CI 配置；`3rdparty/pyAgxArm/tests` 是上游测试，且 pytest 不在根依赖中。改本仓库工具时优先跑上述 self-test，再做只读硬件检查。

## 工具地图

- `piper_common.py`：共享连接、固件 profile 自动识别、CAN 总线发现/拉起、`KeyMonitor`。
- `show_handle.py`：终端显示；也提供 `Screen`、`iface_state`、`paint` 等共享 UI helper。`--side left|right|both`（默认 both，右=can_rh）会按 udev 序列号核对接口身份；`--can` 可指定任意接口。
- `teleop_piperx_left.py`：当前左臂主入口。`--live` 启动即使能电机、移动到启动位姿 `--ready-q`（默认 `0,0.8,-0.8,0,0.5,0` 弧度）并开始跟随（`--no-home` 可跳过；`--ready-q 0,0,0,0,0,0` 恢复旧的零位回零）。不要用全零当锚点：piper_x 预设里 J2 下限和 J3 上限都是 0°，全零锚点会让这两个关节只能单向动。E1/E2/E3 -> J1/J2/J3，IMU -> J4/J5/J6（默认 `--imu-mode joint`；`--imu-mode world` 会用 J4-J6 补偿 J1-J3，使末端朝向不随 J1 旋转），扳机控制夹爪；双击内侧按键停止/使能。
- `teleop_piperx_dual.py`：双侧主入口。默认 `--imu-mode world`，同时控制左 `can_lh/can_la` 与右 `can_rh/can_ra`；world 模式默认使用根目录 `teleop_piperx.py` 的 `--wrist-mount 90,0,90` + `--wrist-signs 1,1,1` 把 IMU 轴对齐到 J4-J6（缺这个安装旋转会导致 J4 很快顶到限位）。`--live` 启动即使能并移动到 `--ready-q`（同上，默认中位姿），速度硬上限 10%，`q`/ESC/Ctrl+C 退出时先保持再失能；编码器和 IMU 都走 `AngleFilter`；界面显示每侧 `arm_status`/`err_code`/电机使能状态和锚点行程不足提示，`--log FILE` 记录间歇错误（现在含 `限位截断` 与 `stale`）。
- `teleop_piperx_direct.py`：E1/E2/E3 -> J1/J2/J3，J4-J6 保持不动，不使用按键手势。
- `teleop_piper_test.py`：手柄位姿 -> IK 映射调试/测试，默认仿真。
- `teleop_piperx.py`：较早的完整遥操作管线（中文界面），默认真机。
- `teleop_piperx_hold.py`：`teleop_piperx.py` 的锚点保持分支。运行中永不重锚：中断恢复后继续用启动锚点并追上中断期间的运动；E1/E2/E3 用绝对编码器角 + 关节限位还原圈数，中断期间的转动也能恢复；控制器报错暂停、清除后自动恢复。
- `teleop_piperx_pitch.py`：`teleop_piperx.py` 的实验分支，IMU 改走旋转向量（`--imu-math rotvec`，安装旋转默认 `0,0,0`），无欧拉角奇异，其余行为相同。
- `uma_piperx_map.py`：只读映射/IK 可视化，不连接从臂。
- 其余为维护/诊断脚本：`home_piperx.py`、`reset_piperx.py`、`disable_piperx.py`、`check_piperx_zero.py`、`read_arm_joints.py`、`read_handle_joints.py`、`watch_handle_key.py`。

## PyCharm MCP

- 已通过 OpenCode 全局配置注册远程 MCP `pycharm`：`http://127.0.0.1:64462/stream`。
- 需要 PyCharm 正在运行并启用 MCP server；该地址只在本机有效，不要写进仓库的项目配置。
- 检查状态：`opencode mcp list`。
