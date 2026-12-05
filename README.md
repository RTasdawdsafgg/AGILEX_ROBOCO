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
dependencies = [
    "numpy>=1.26",
    "scipy>=1.18.1",
    "pyagxarm",
    "pyside6>=6.12.1",
    "sympy>=1.14.0",
    "scipy-stubs~=1.18.1",
    "uma-sdk",
]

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
uv run python tools/show_handle.py can_lh        # 自动 sync 后运行
```

`uv run` 是推荐运行方式，它会先保证环境同步，再执行命令。

## 常用命令

以下命令默认在仓库根目录执行。

### 环境与自检

```bash
git submodule update --init --recursive   # 首次克隆或 3rdparty 为空时
uv sync                                    # 按 uv.lock 安装/同步环境
uv lock --check                            # 检查 lock 是否与 pyproject 一致
uv run python teleop_piperx.py --help      # 不需要硬件
uv run python tools/imu_drift_probe.py --simulate   # 不需要硬件
```

### 双侧遥操作

```bash
# dry-run：会打开 CAN、连接机械臂，但不使能、不发送运动指令
uv run python teleop_piperx.py

# 实机：使能双臂并回 --home-q；默认全零，会立刻运动
uv run python teleop_piperx.py --live

# 推荐显式指定启动位姿，避免全零落在 J2 下限 / J3 上限
uv run python teleop_piperx.py --live --home-q 0,0.8,-0.8,0,0.5,0

# 只在当前位姿使能，不回零
uv run python teleop_piperx.py --live --no-home

# 退出时失能（失能后可能因重力下沉）
uv run python teleop_piperx.py --live --disable-on-exit

# 限速（硬上限 10%）
uv run python teleop_piperx.py --live --speed 5
```

`--live` 启动即使能并移动到 `--home-q`，执行前确认双臂周围无人、无障碍。
运行中按 `q` / ESC 退出：默认保持使能停在最后姿态；只有加
`--disable-on-exit` 才会失能。

### 只读检查与诊断

```bash
# 左示教器 can_lh；加 --once 只打印一次快照
uv run python tools/show_handle.py
uv run python tools/show_handle.py can_lh --once

# 右示教器 can_rh
uv run python tools/show_handle.py can_rh --once

# IMU 漂移诊断
uv run python tools/imu_drift_probe.py --simulate
uv run python tools/imu_drift_probe.py --static --can can_lh --seconds 60
uv run python tools/imu_drift_probe.py --live --can can_lh
```

### 失能

```bash
# dry-run：只打印关节角和使能状态
uv run python tools/disable_piperx.py

# 真正失能：会释放电机，机械臂可能因重力下沉
uv run python tools/disable_piperx.py --yes
uv run python tools/disable_piperx.py --sides left --yes
uv run python tools/disable_piperx.py --can can_la --yes
```

### CAN 接口

```bash
# 先停止遥操作；安装过程会重新触发 net 设备事件
sudo tools/install_can_udev.sh
ip -brief link show type can

# 手动拉起单个接口
sudo ip link set can_lh up type can bitrate 1000000
```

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
import uma_sdk, pyAgxArm, numpy, scipy
print("uma_sdk :", uma_sdk.__file__)
print("pyAgxArm:", pyAgxArm.__file__)
print("numpy   :", numpy.__version__)
print("scipy   :", scipy.__version__)
PY
```

输出应分别指向 `3rdparty/UMA_SDK/...` 和 `3rdparty/pyAgxArm/...`。

再跑离线自检：

```bash
uv run python teleop_piperx.py --help
uv run python tools/imu_drift_probe.py --simulate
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

## 5. 脚本说明

所有脚本都从 `__file__` 推导仓库根目录，因此可以在任意工作目录运行。
推荐统一用 `uv run`，常用命令见上面的「常用命令」速查。

| 脚本 | 用途 | 默认是否动作 |
|---|---|---|
| `teleop_piperx.py` | 双侧遥操作：左 `can_lh/can_la`，右 `can_rh/can_ra` | dry-run；`--live` 才使能/运动 |
| `tools/show_handle.py` | 只读显示示教器编码器、IMU、扳机和按键 | 只读 |
| `tools/disable_piperx.py` | 失能 Piper X | dry-run；`--yes` 才失能 |
| `tools/imu_drift_probe.py` | IMU 漂移诊断与算法对照 | 只读 |
| `tools/install_can_udev.sh` | 安装 CAN 接口 udev 规则 | 需要 sudo |

### 5.1 双侧遥操作入口

`teleop_piperx.py` 不使用 `tools/` 下的旧入口，直接放在仓库根目录。
`--live` 会先使能双臂，再以 `--home-speed` 回 `--home-q`：

- 默认 `--home-q 0,0,0,0,0,0`。`piper_x` 预设里 J2 下限和 J3 上限都是 0°，
  全零位姿会让这两个关节只能单向动，实机建议显式传
  `--home-q 0,0.8,-0.8,0,0.5,0`。
- `--no-home` 只使能，不移动。
- 退出时默认保持使能停在最后姿态；`--disable-on-exit` 才会失能。
- `--speed` / `--home-speed` 的硬上限都是 10%。

### 5.2 固定 CAN 名称与只读监视界面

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

只读监视（终端界面）：

```bash
uv run python tools/show_handle.py                 # 左示教器 can_lh
uv run python tools/show_handle.py can_rh          # 右示教器
uv run python tools/show_handle.py can_lh --once   # 一次快照
```

界面显示 E1-E3、扳机、按键和 IMU 姿态；按 `r` 重新锚点，`q`/ESC 退出。
它不会使能电机、发送运动指令或独占 CAN 总线。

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
