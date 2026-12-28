# ROBOX V2 交互仿真

[返回项目首页](../README.md) · [模型文件索引](models_standard/README.md) · [实车部署](../RoboX_ws/README.md)

以下命令从 **RoboX-AIM 仓库根目录** 执行。只查看模型或在无显示器的机器上测试时，可直接用 [无窗口验证命令](../README.md#先验证模型)。键盘驾驶需要图形环境和原生控制库。

## 编译控制库

[构建脚本](scripts/build_native_dylib.sh) 直接调用 `clang++` 编译 C++17 源码，并引用 `RoboX_ws/src/robot_control` 下的算法。请保留整个仓库。仿真无需编译 ROS 2 工作空间。

**macOS** 需要 Xcode Command Line Tools 和 Homebrew。

```bash
brew install eigen glfw
export CPLUS_INCLUDE_PATH="$(brew --prefix eigen)/include/eigen3${CPLUS_INCLUDE_PATH:+:$CPLUS_INCLUDE_PATH}"
```

**Ubuntu / Debian** 下，脚本内置的 Eigen 路径只覆盖 Homebrew，因此要在构建前指定系统头文件目录。

```bash
sudo apt update
sudo apt install -y build-essential clang libeigen3-dev libglfw3-dev python3-venv
export CPLUS_INCLUDE_PATH="/usr/include/eigen3${CPLUS_INCLUDE_PATH:+:$CPLUS_INCLUDE_PATH}"
```

**在同一终端** 继续。若已按首页创建虚拟环境，可跳过第一行。

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r sim/requirements.txt
bash sim/scripts/build_native_dylib.sh
python sim/mobed_sim_native.py --arena flat
```

构建产物是 `sim/build_native/libmobed_control.dylib`。Python 按此路径加载库，Linux 上也保留这个文件名。更新共享控制代码、[MIT 伺服指令](../RoboX_ws/src/robot_control/include/robot_control/controllers/mit_servo.hpp) 或 [原生接口](native_core/src/mobed_controller_core.cpp) 后，重新运行构建脚本并重启仿真。

## 场景与出生点

`--arena` 选择场景，`--keyframe` 选择场景内的初始位姿。默认组合为 `rmuc2027` 和 `home`。如果出生点不存在，程序会打印可用名称并使用模型默认位姿。

| 场景 | 用途 | 可选出生点 |
| --- | --- | --- |
| `flat` | 平地转向与姿态 | `home` |
| `playground` | 台阶、坡道和起伏路 | `home`、`curb_5cm`、`curb_10cm`、`curb_20cm`、`plaza`、`ramp`、`bumps`、`rmuc_step` |
| `rmuc2027` | RMUC 完整场地 | `home`、`home_red`、`home_blue`、`central_passage`、`test_center`、`road_red`、`road_blue`、`ramp_red`、`ramp_blue`、`test_platform_top` |
| `rmuc2027_physics` | RMUC 纯碰撞场地 | 同 `rmuc2027`，按 `H` 显示碰撞几何 |
| `rmul2027_3v3` 或 `3v3` | RMUL 3V3 高地与桥面 | `home`、`home_blue`、`home_red`、`center`、`step_approach`、`climb_west`、`climb_east`、`platform_top`、`bridge_approach` |

### 复现越障测试

每条命令独立启动一次仿真。先用 `W` 正对台阶直行，再观察窗口中的模式和底盘姿态。

```bash
# 常规模式，接近 50 mm 路沿
python sim/mobed_sim_native.py --arena playground --keyframe curb_5cm --climb normal

# 200 mm 台阶专用模式
python sim/mobed_sim_native.py --arena playground --keyframe curb_20cm --climb stair

# 从桥头出发，使用基于电机力矩的轮载估计
python sim/mobed_sim_native.py --arena 3v3 --keyframe bridge_approach --wheel-loads estimate
```

- `normal` 为默认模式。仿真在前进速度指令达到 0.10 m/s 且探测到 8–80 mm 的地形高差时，才允许控制器进入常规攀爬流程。`curb_10cm` 超出该范围。
- `stair` 用于 200 mm 台阶。`off` 关闭攀爬。切换模式会清除已有的攀爬进度。
- `--wheel-loads simulation` 默认使用仿真接触力。保持场景、出生点和速度一致，改用 `estimate` 可对比两种轮载输入。
- `--drive-speed` 限制前后速度，范围为 `(0, 2.0]` m/s。`--drive-height` 设置行驶高度，范围为 0.08–0.22 m。运行 `python sim/mobed_sim_native.py --help` 查看完整参数。

## 键盘与鼠标

点击 GLFW 窗口后操作。下表仅适用于 `mobed_sim_native.py`。

| 输入 | 功能 |
| --- | --- |
| `W` / `S`，`A` / `D` | 前进 / 后退，左移 / 右移。方向键等效 |
| `W + A` / `W + D` | 前进并向左 / 右转弯 |
| `Q` / `E` | 按住原地逆时针 / 顺时针转向 |
| `V` / `B` | 切换逆时针 / 顺时针持续自转（小陀螺） |
| `Space` / `X` | 制动并退出持续自转 |
| `1` / `2` / `0` | 选择常规攀爬 / 200 mm 台阶 / 关闭攀爬 |
| `C` | 在常规与 200 mm 台阶模式之间切换 |
| `H` | 显示或隐藏第 3 组碰撞几何 |
| `L` | 将底盘降到最低姿态 |
| `T` / `G` | 从最低姿态开始偏心臂向外 / 向内的功率测试 |
| 鼠标左键拖动 / 右键拖动 / 滚轮 | 旋转视角 / 平移视角 / 缩放 |

在平地尝试小陀螺时，先等舵轮对齐。持续自转的目标角速度为 [8.0 rad/s](../RoboX_ws/src/robot_control/include/robot_control/controllers/spin_drive.hpp)，平移以进入模式时的车头方向为参考。松开方向键后仍会自转。再次按同一模式键、制动或让窗口失焦可退出。切换方向前先等底盘停稳。

## 常见问题

| 现象 | 检查方法 |
| --- | --- |
| 找不到 `Eigen/Dense` | 在运行构建脚本的终端中检查 `CPLUS_INCLUDE_PATH`，确认它指向包含 `Eigen/` 的目录 |
| 找不到 `libmobed_control.dylib` | 确认构建脚本成功结束，并检查 `sim/build_native/` |
| 场景能打开，但按键无效 | 确认启动的是原生仿真，`view_scene.py` 和 `view_model.py` 只用于查看模型 |
| 窗口初始化失败 | 检查图形会话和 GLFW。无显示器时使用首页的无窗口命令验证模型 |
