<h1 align="center">RoboX-AIM</h1>

<p align="center">
  <strong>面向 RoboMaster 的 ROBOX V2 四轮独立转向底盘</strong><br>
  在 MuJoCo 中调试运动控制，通过 ROS 2 和 EtherCAT 接入实车。
</p>

<p align="center">
  <a href="#快速开始">快速开始</a> ·
  <a href="sim/README.md">仿真与按键</a> ·
  <a href="sim/models_standard/README.md">场景模型</a> ·
  <a href="RoboX_ws/README.md">实车部署</a> ·
  <a href="#仓库结构">仓库结构</a>
</p>

![ROBOX V2 底盘在 RMUC 2027 红方飞坡入口的 MuJoCo 渲染图](docs/images/robox-v2.jpg)

ROBOX V2 的每个轮组都有转向、偏心臂和轮毂驱动三个执行器。四个轮组协同工作，既能横移、转弯和持续自转，也能通过偏心臂调整车身高度与姿态。

仿真和实车共用 [C++ 控制算法](RoboX_ws/src/robot_control/src)，控制频率均为 **100 Hz**。你可以先在平地验证转向，再用固定出生点反复测试台阶和坡道，最后在实车上核对电机与传感器反馈。

## 快速开始

### 先验证模型

只需 Python 和 MuJoCo，无需 ROS 2、硬件或 C++ 编译器。建议使用 Python 3.12 的虚拟环境。以下命令在 macOS 或 Linux 上运行。

```bash
git clone https://github.com/Yijin-Chen17/RoboX-AIM.git
cd RoboX-AIM
python3 -m venv .venv
source .venv/bin/activate
python -m pip install "mujoco>=3.11.0"
python sim/models_standard/RMUC2027_MuJoCo/view_scene.py --robox --headless --duration 1
```

终端会输出 JSON。`simulated_s` 约为 `1` 且 `warnings` 各项均为 `0`，表示场景已成功推进一秒。此步骤只运行物理模型，尚未加载底盘控制器。

<details>
<summary>Windows PowerShell 下验证同一场景</summary>

```powershell
git clone https://github.com/Yijin-Chen17/RoboX-AIM.git
Set-Location RoboX-AIM
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install "mujoco>=3.11.0"
.\.venv\Scripts\python.exe sim/models_standard/RMUC2027_MuJoCo/view_scene.py --robox --headless --duration 1
```

去掉 `--headless --duration 1` 可打开模型查看器。仓库中的原生控制库构建脚本面向 Bash 和 Clang。

</details>

### 驾驶底盘

在上一步的虚拟环境中，按系统安装 [Clang、Eigen 和 GLFW](sim/README.md#编译控制库)，再从仓库根目录运行以下命令。

```bash
python -m pip install -r sim/requirements.txt
bash sim/scripts/build_native_dylib.sh
python sim/mobed_sim_native.py --arena flat
```

点击仿真窗口，用 `W` / `S` 前进和后退，`A` / `D` 横移，`Q` / `E` 原地转向，`Space` 制动。关掉窗口后可以换场地复现实验。

| [RMUC 2027](sim/models_standard/RMUC2027_MuJoCo/) | [RMUL 2027 · 3V3](sim/models_standard/RMUL2027_3V3/) |
| :---: | :---: |
| ![RMUC 场地俯视图](docs/images/rmuc-2027.jpg) | ![RMUL 3V3 场地俯视图](docs/images/rmul-3v3.jpg) |
| `--arena rmuc2027 --keyframe ramp_red` | `--arena 3v3 --keyframe bridge_approach` |

```bash
# 从 5 cm 台阶前出发，按 W 直行接近台阶
python sim/mobed_sim_native.py --arena playground --keyframe curb_5cm --climb normal
```

[查看全部场景、攀爬模式和快捷键 →](sim/README.md#场景与出生点)

### 接入实车

在 Ubuntu 上按 [实车部署指南](RoboX_ws/README.md) 递归初始化 EtherCAT 子模块，先编译 `EcatV2_Master`，再编译 `RoboX_ws`。仅运行仿真可跳过这一步。

> [!IMPORTANT]
> 默认配置为 `enable_motors: false`，启动文件也默认只启动控制节点。首次联调请保持电机禁用，核对 12 路反馈、零位、方向、IMU 和急停状态。

## 仓库结构

```text
RoboX-AIM/
├── sim/
│   ├── mobed_sim_native.py   # MuJoCo 主循环、窗口与键盘输入
│   ├── native_core/          # Python 通过 ctypes 调用的 C++ 接口
│   ├── models_standard/      # 机器人、障碍测试场和比赛场地
│   ├── scripts/              # 原生控制库构建脚本
│   └── sources/              # CAD 和模型导出源文件
├── RoboX_ws/src/
│   ├── robot_control/        # 共享控制算法与 ROS 2 控制节点
│   ├── robot_interfaces/     # 速度和姿态指令消息
│   └── robot_bringup/        # 启动文件、硬件参数与话题映射
├── EcatV2_Master/            # EtherCAT 主站与 custom_msgs 子模块
└── docs/images/              # 从仓库 MJCF 模型渲染的预览图
```

### 从哪里改起

| 任务 | 代码入口 |
| --- | --- |
| 调整转向、车身平衡或小陀螺 | [控制器实现](RoboX_ws/src/robot_control/src/controllers/) · [自转控制](RoboX_ws/src/robot_control/include/robot_control/controllers/spin_drive.hpp) |
| 查看轮载估计、地形感知与越障逻辑 | [状态估计](RoboX_ws/src/robot_control/src/estimation/) · [任务控制](RoboX_ws/src/robot_control/src/tasks/) |
| 追踪仿真输入如何进入控制器 | [仿真主循环](sim/mobed_sim_native.py) · [C++ 接口](sim/native_core/src/mobed_controller_core.cpp) |
| 核对实车指令和电机映射 | [MobEDCommand](RoboX_ws/src/robot_interfaces/msg/MobEDCommand.msg) · [控制节点](RoboX_ws/src/robot_control/src/mobed_control_node.cpp) · [硬件配置](RoboX_ws/src/robot_bringup/config/mobed_hardware.yaml) |

修改共享 C++ 代码后，请重新编译对应的仿真动态库或 ROS 2 工作空间。
