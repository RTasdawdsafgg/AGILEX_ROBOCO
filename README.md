# AGILEX_ROBOCO

UMA 遥操作示教器 + AgileX 机械臂的工具集。官方仓库以 **git submodule** 的形式放在
`3rdparty/`，本项目自己的脚本在 `tools/`。

## 目录结构

```
.
├── 3rdparty/
│   ├── pyAgxArm/     # 机械臂 Python SDK（pip 可安装）
│   ├── UMA_SDK/      # 示教器 Python / C++ SDK（pip 可安装）
│   └── UMA_Control/  # 官方 ROS 2 遥操作工作区（colcon，不是 pip 包）
├── tools/            # 本项目脚本
├── pyproject.toml
└── README.md
```

## 1. 克隆仓库（含 submodule）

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

## 2. 创建 uv 虚拟环境

```bash
uv venv --python 3.12
```

默认生成 `.venv/`，已在 `.gitignore` 中忽略。

uv 创建的 venv **默认不带 pip**，后续统一用 `uv pip` 管理。可以激活：

```bash
source .venv/bin/activate
```

也可以不激活，始终显式指定解释器：

```bash
uv pip install --python .venv/bin/python <包名>
```

## 3. 把官方 Python 包装进 venv

`pyAgxArm` 和 `UMA_SDK` 是 pip 包。用 **editable** 方式直接指向 submodule 源码，
这样改官方代码或切换 submodule 提交后不需要重新打包：

```bash
uv pip install --python .venv/bin/python \
  -e 3rdparty/UMA_SDK/python \
  -e 3rdparty/pyAgxArm
```

- `pyAgxArm` 会自动安装依赖：`python-can`、`typing-extensions`。
- `UMA_SDK` 没有额外的运行时依赖。
- `tools/` 脚本还用到 `numpy`。如果环境里没有：

```bash
uv pip install --python .venv/bin/python numpy
```

如果已经 `source .venv/bin/activate`，可以省略 `--python`：

```bash
uv pip install -e 3rdparty/UMA_SDK/python -e 3rdparty/pyAgxArm numpy
```

### 验证安装

```bash
.venv/bin/python - <<'PY'
import uma_sdk, pyAgxArm
print("uma_sdk :", uma_sdk.__file__)
print("pyAgxArm:", pyAgxArm.__file__)
PY
```

输出应分别指向 `3rdparty/UMA_SDK/...` 和 `3rdparty/pyAgxArm/...`。

再跑一个离线自检：

```bash
.venv/bin/python tools/teleop_piperx_left.py --self-test
.venv/bin/python tools/uma_piperx_map.py --selftest
```

### 关于 UMA_Control

`3rdparty/UMA_Control` 是 **ROS 2 / colcon 工作区**，不要用 uv 装进 venv。
它主要作为官方映射逻辑的参考；需要跑官方 ROS 节点时，单独在 ROS 2 环境里构建：

```bash
# 先 source 你的 ROS 2 环境
cd 3rdparty/UMA_Control
colcon build
```

`tools/` 下的脚本不依赖 ROS 2。

## 4. 运行 tools

所有脚本都从 `__file__` 推导仓库根目录，因此可以在任意工作目录运行。
下面的示例默认在仓库根目录执行：

```bash
.venv/bin/python tools/show_handle.py --can can0
.venv/bin/python tools/read_arm_joints.py --robot piper_x --can can1
.venv/bin/python tools/teleop_piperx_left.py --live
```

`tools/teleop_piperx.py` 和 `tools/uma_piperx_map.py` 会优先从
`3rdparty/UMA_SDK/python` 加载示教器 SDK；如果 submodule 还没初始化，则回退到
venv 里 editable 安装的包。

## 5. 更新 submodule

更新到上游默认分支最新提交：

```bash
git submodule update --remote --merge
git add 3rdparty
git commit -m "Bump 3rdparty submodules"
```

或者进入某个 submodule，手动 `git checkout <commit>`，再回主仓库提交新的 gitlink。

## 6. 仓库目录被移动后

uv 的 editable 安装内部记录的是**绝对路径**。如果整个仓库换了位置，
`import uma_sdk` / `import pyAgxArm` 会失效，重新执行一次即可：

```bash
uv pip install --python .venv/bin/python \
  -e 3rdparty/UMA_SDK/python \
  -e 3rdparty/pyAgxArm
```

## 附：切换 submodule 地址

默认使用 HTTPS：

```bash
git submodule set-url 3rdparty/UMA_SDK git@github.com:agilexrobotics/UMA_SDK.git
git submodule set-url 3rdparty/pyAgxArm git@github.com:agilexrobotics/pyAgxArm.git
git submodule set-url 3rdparty/UMA_Control git@github.com:agilexrobotics/UMA_Control.git
git submodule sync
```
