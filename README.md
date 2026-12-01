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
uv run python tools/show_handle.py --can can0   # 自动 sync 后运行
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
uv run python tools/show_handle.py --can can0
uv run python tools/read_arm_joints.py --robot piper_x --can can1
uv run python tools/teleop_piperx_left.py --live
```

也可以激活 venv 后直接运行：

```bash
source .venv/bin/activate
python tools/show_handle.py --can can0
```

`tools/teleop_piperx.py` 和 `tools/uma_piperx_map.py` 会优先从
`3rdparty/UMA_SDK/python` 加载示教器 SDK；如果 submodule 未初始化，则回退到
venv 里 editable 安装的包。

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
