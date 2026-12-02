# AGILEX_ROBOCO

UMA 遥操作示教器 + AgileX 机械臂的工具集。官方仓库以 **git submodule** 的形式放在
`3rdparty/`，本项目自己的脚本在 `tools/`。

环境用 **uv 项目管理**（`pyproject.toml` + `uv.lock`）管理，而不是手工
`pip install`。官方 SDK 通过 `[tool.uv.sources]` 以 editable path dependency
的方式直接引用 submodule 源码。

## 目录结构

```
.
├── 3rdparty/
│   ├── pyAgxArm/     # 机械臂 Python SDK（pip 可安装）
│   ├── UMA_SDK/      # 示教器 Python / C++ SDK（pip 可安装）
│   └── UMA_Control/  # 官方 ROS 2 遥操作工作区（colcon，不是 pip 包）
├── tools/            # 本项目脚本
├── pyproject.toml    # 依赖 + 本地 editable 源
├── uv.lock           # 锁定的完整依赖图（需要提交）
└── README.md
```

关键配置在 `pyproject.toml`：

```toml
[project]
requires-python = ">=3.12"
dependencies = ["numpy>=1.26", "pyagxarm", "uma-sdk"]

[tool.uv]
package = false          # 根目录不是要构建的 Python 包

[tool.uv.sources]
pyagxarm = { path = "3rdparty/pyAgxArm", editable = true }
uma-sdk = { path = "3rdparty/UMA_SDK/python", editable = true }
```

## 1. 克隆仓库（含 submodule）

`uv sync` 需要读取 `3rdparty/` 里的 SDK 源码，所以先确保 submodule 已就绪：

```bash
git clone --recurse-submodules git@github.com:RTasdawdsafgg/AGILEX_ROBOCO.git
cd AGILEX_ROBOCO
```

已经克隆过、但 `3rdparty/` 是空的时候：

```bash
git submodule update --init --recursive
```

> `.gitmodules` 里用的是 HTTPS 地址，公开仓库可直接拉取。
> 想改成 SSH 见文末「附：切换 submodule 地址」。

## 2. 一条命令安装环境

```bash
uv sync
```

`uv sync` 会：

1. 按 `requires-python = ">=3.12"` 选择合适的 Python；
2. 在项目根目录创建/复用 `.venv`；
3. 严格按 `uv.lock` 安装所有依赖；
4. 把 `3rdparty/UMA_SDK/python` 和 `3rdparty/pyAgxArm` 以 **editable** 方式装进
   `.venv`，导入时直接指向 submodule 源码。

不需要手动 `uv venv`，也不需要手动 `pip install`。

### 日常命令

```bash
uv sync                 # 按 lock 同步环境（会删除 lock 之外的包）
uv sync --inexact       # 同上，但保留你临时装的多余包
uv sync --locked        # CI 用：lock 与 pyproject 不一致就报错
uv run python tools/show_handle.py --can can_lh   # 自动 sync 后运行
```

`uv run` 是推荐运行方式，它会先保证环境同步，再执行命令。

### 改依赖

```bash
uv add numpy                 # 增加普通依赖
uv add --editable 3rdparty/UMA_SDK/python
uv add --editable 3rdparty/pyAgxArm
uv remove <package>
```

`uv add` 会自动更新 `pyproject.toml`、`uv.lock` 和 `.venv`。
改完后把 `pyproject.toml` 和 `uv.lock` 一起提交。

> `uv.lock` 记录的是当前机器配置的包索引（本仓库当前是清华镜像）。
> 换到别的网络环境时，可用 `UV_DEFAULT_INDEX=https://pypi.org/simple uv lock`
> 重新生成。

## 3. 验证安装

```bash
uv run python - <<'PY'
import uma_sdk, pyAgxArm, numpy
print("uma_sdk :", uma_sdk.__file__)
print("pyAgxArm:", pyAgxArm.__file__)
print("numpy   :", numpy.__version__)
PY
```

输出应分别指向 `3rdparty/UMA_SDK/...` 和 `3rdparty/pyAgxArm/...`。

再跑离线自检：

```bash
uv run python tools/teleop_piperx_left.py --self-test
uv run python tools/uma_piperx_map.py --selftest
```

## 4. 关于 UMA_Control

`3rdparty/UMA_Control` 是 **ROS 2 / colcon 工作区**，不是 pip 包，不要加进
`pyproject.toml`。它主要作为官方映射逻辑的参考；需要跑官方 ROS 节点时，单独在
ROS 2 环境里构建：

```bash
# 先 source 你的 ROS 2 环境
cd 3rdparty/UMA_Control
colcon build
```

`tools/` 下的脚本不依赖 ROS 2。

## 5. 运行 tools

所有脚本都从 `__file__` 推导仓库根目录，因此可以在任意工作目录运行。
推荐统一用 `uv run`（示例在仓库根目录执行）：

```bash
uv run python tools/show_handle.py --can can_lh
uv run python tools/read_arm_joints.py --robot piper_x --can can_la
uv run python tools/teleop_piperx_left.py --live
uv run python tools/teleop_piperx_left.py --live --imu-mode world

# 双侧同时遥操作：can_lh/can_la + can_rh/can_ra，速度上限 10%
uv run python tools/teleop_piperx_dual.py --live
uv run python tools/teleop_piperx_dual.py --live --sides left
uv run python tools/teleop_piperx_dual.py --live --log dual_errors.log
```

`--imu-mode joint`（默认）把 IMU 增量直接加到 J4-J6，J1 转动时末端朝向会跟着转；
`--imu-mode world` 改为保持末端在基座坐标系中的目标朝向，并用 J4-J6 补偿 J1-J3
的旋转。世界模式下如果腕部接近限位，界面会显示 `wrist IK residual` 警告。

`teleop_piperx_dual.py` 默认就是 `--imu-mode world`，启动即把双臂移到启动位姿
`--ready-q`（默认 `0,0.8,-0.8,0,0.5,0` 弧度）并使能，按 `q`
（或 ESC）退出时会先保持当前位姿再失能。不要用全零当锚点：`piper_x` 预设里
J2 下限和 J3 上限都是 0°，全零锚点会让这两个关节只能单向动，看起来像"电机不动"。
需要旧的零位回零行为时显式传 `--ready-q 0,0,0,0,0,0`。
world 模式的 IMU 安装旋转默认
`--*-wrist-mount 90,0,90`、`--*-wrist-signs 1,1,1`，与根目录右臂参考脚本
`teleop_piperx.py` 一致；这是把 IMU 的 pitch/yaw/roll 正确对应到 J4/J5/J6 的关键。
右侧示教器的 `--right-enc-signs` / `--right-imu-signs` 是按镜像关系给出的初始值，
第一次实机请用低速确认方向。

也可以激活 venv 后直接运行：

```bash
source .venv/bin/activate
python tools/show_handle.py --can can_lh
```

`tools/teleop_piperx.py` 和 `tools/uma_piperx_map.py` 会优先从
`3rdparty/UMA_SDK/python` 加载示教器 SDK；如果 submodule 未初始化，则回退到
venv 里 editable 安装的包。

### 5.1 固定 CAN 名称与只读监视界面

默认约定：

| 接口 | 设备 | USB 序列号（本机） |
|---|---|---|
| `can_lh` | 左示教器 | `004A00254C48570820373330` |
| `can_la` | 左 Piper X | `003300384648570A20303731` |
| `can_ra` | 右 Piper X | `0041003C4148570C20343133` |
| `can_rh` | 右示教器 | `004100304C48570A20373330` |

USB-CAN 适配器按插拔顺序枚举时可能互换，仓库提供了按 USB 序列号绑定的
udev 规则：

```bash
# 先停止遥操作；安装过程会重新触发 net 设备事件
sudo tools/install_can_udev.sh
ip -brief link show type can
```

规则文件在 `tools/udev/80-agilex-can.rules`，每个适配器按 USB 序列号绑定到
唯一接口名。工具启动时会读取该规则文件，并核对实际接口的序列号；不一致
（例如未安装 udev 规则）会直接报错，而不是继续动作。

接口名故意不是 `can0..can3`：`gs_usb` 会先按 USB 枚举顺序把 `can0..can3`
全部占掉，udev 再想把它们互相改名就是“占着名字换名字”，目标名一定已被其他
适配器占用，`systemd-udevd` 报 `Failed to rename network interface ...:
File exists` 并丢弃该事件，映射就静默错位了（表现为 `can0` 和 `can3` 互换）。
`can_lh/can_la/can_ra/can_rh` 指向的名字一开始是空的，改名不会冲突，插拔顺序
怎么变都稳定。安装脚本会先把旧接口 down 掉再触发改名，并把新接口拉起到
1 Mbps；如果它报 `is still the kernel name`，拔插一次适配器再跑一遍。

`ensure_can_buses()` 的自动识别只在**同一侧**的接口内进行（左=`can_lh/can_la`，
右=`can_rh/can_ra`），不会因为另一侧没插而跨侧回退。`teleop_piperx_left.py
--side right` 默认使用 `can_rh/can_ra`。

只读可视化监视（需要图形桌面）：

```bash
uv run python tools/show_handle.py                 # 同时看左右示教器
uv run python tools/show_handle.py --side right     # 只看右示教器 can_rh
uv run python tools/show_handle.py --side right --once
uv run python tools/can_dashboard.py
uv run python tools/can_dashboard.py --smoke-test   # 只检查界面能否创建
```

界面显示总线角色/状态/波特率/USB 序列号，以及示教器 E1-E3、扳机、IMU 和
机械臂 J1-J6、电机、状态反馈。它不会使能电机、发送运动指令或独占 CAN 总线。

## 6. 更新 submodule

更新到上游默认分支最新提交：

```bash
git submodule update --remote --merge
uv lock --upgrade
uv sync
git add 3rdparty uv.lock
git commit -m "Bump 3rdparty submodules"
```

或者进入某个 submodule，手动 `git checkout <commit>`，再回主仓库提交新的 gitlink。

## 7. 仓库目录被移动后

editable 安装内部记录的是绝对路径。整个仓库换位置后，重新同步一次即可：

```bash
uv sync --reinstall
```

## 附：切换 submodule 地址

默认使用 HTTPS：

```bash
git submodule set-url 3rdparty/UMA_SDK git@github.com:agilexrobotics/UMA_SDK.git
git submodule set-url 3rdparty/pyAgxArm git@github.com:agilexrobotics/pyAgxArm.git
git submodule set-url 3rdparty/UMA_Control git@github.com:agilexrobotics/UMA_Control.git
git submodule sync
```
