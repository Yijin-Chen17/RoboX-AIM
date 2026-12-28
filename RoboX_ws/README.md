# ROBOX V2 实车部署

[返回项目首页](../README.md) · [仿真指南](../sim/README.md) · [硬件参数](src/robot_bringup/config/mobed_hardware.yaml) · [启动文件](src/robot_bringup/launch/mobed_core.launch.py)

在 Ubuntu 工控机上准备 ROS 2、colcon、Eigen3 和 [EcatV2_Master 所需的系统环境](https://github.com/AIMEtherCAT/EcatV2_Master#quick-start)。以下命令使用 Bash，从 **RoboX-AIM 仓库根目录** 开始，假定已加载本机 ROS 2 环境。

## 编译两个工作空间

`robot_control` 依赖主站提供的 `custom_msgs`。先递归检出子模块，再按依赖顺序编译，并在同一个终端里加载两个工作空间。

```bash
git submodule update --init --recursive EcatV2_Master

cd EcatV2_Master
colcon build --symlink-install
source install/setup.bash

cd ../RoboX_ws
colcon build --symlink-install
source install/setup.bash
cd ..

ros2 pkg prefix custom_msgs
ros2 pkg prefix robot_control
ros2 launch robot_bringup mobed_core.launch.py --show-args
```

前两条 `ros2 pkg prefix` 命令应分别返回主站和控制工作空间下的安装路径。`--show-args` 用来检查启动参数。新开终端后，请先加载 ROS 2，再依次执行 `source EcatV2_Master/install/setup.bash` 和 `source RoboX_ws/install/setup.bash`。

## 首次联调

> [!WARNING]
> 首次联调请架空并可靠固定底盘，保持 [`enable_motors: false`](src/robot_bringup/config/mobed_hardware.yaml)，确认硬件急停可用。禁用状态下控制节点仍可能发布禁用指令。不可仅凭话题有数据就判断电机已使能。

1. **核对主站配置。** 根据实车从站和 CAN 分配生成主站 `config.yaml`。[ecat_soem_template.yaml](src/robot_bringup/config/ecat_soem_template.yaml) 仅供核对映射。主站的 `pub_topic` 和 `sub_topic` 要分别对应控制节点的状态和指令话题。
2. **核对轮组顺序。** 硬件参数数组按 `LF、RF、LB、RB`（左前、右前、左后、右后）排列。逐个确认转向、偏心臂和轮毂的反馈方向，以及转向与偏心臂的零位偏置。
3. **核对传感器。** 车体坐标系为 X 向前、Y 向左、Z 向上。确认 IMU 安装角、遥控器通道与急停开关。默认 `require_imu_for_homing: true`。

### 启动控制节点

```bash
ros2 launch robot_bringup mobed_core.launch.py
```

默认 `launch_ecat:=false`。如果主站已独立运行，使用上面的命令即可。控制节点等待全部 12 台电机的首次反馈。

如需由同一启动文件拉起 `soem_backend`，先按主站文档配置实时运行权限，确认没有重复启动主站。将下面的网卡名和配置路径替换为实车值。

```bash
ros2 launch robot_bringup mobed_core.launch.py \
  launch_ecat:=true \
  ecat_interface:=enp2s0 \
  ecat_config:=/absolute/path/to/config.yaml
```

### 检查反馈

在另一个已加载两个工作空间的终端里检查节点与话题。以下示例采用仓库的默认映射。

```bash
ros2 node info /mobed_control_node
ros2 param get /mobed_control_node enable_motors
ros2 topic list -t
ros2 topic echo /ecat/steer_lf/state --once --qos-reliability best_effort
ros2 topic echo /imu --once --qos-reliability best_effort
```

若收不到反馈，先对照主站网卡、配置文件、话题名和消息类型。控制循环每 10 ms 执行一次。收到全部反馈后，任一电机的反馈超出默认 `motor_watchdog_timeout`（0.25 s），节点会向全部电机发送禁用指令。

## 控制接口

| 输入话题 | ROS 2 消息类型 | 用途 |
| --- | --- | --- |
| `/mobed/command` | [`robot_interfaces/msg/MobEDCommand`](src/robot_interfaces/msg/MobEDCommand.msg) | `twist` 给出平面速度与偏航角速度，`body_height`、`body_roll`、`body_pitch` 给出目标姿态 |
| `/mobed/spin` | `std_msgs/msg/Int8` | `1` 逆时针，`-1` 顺时针，`0` 退出 |
| `/mobed/climb_mode` | `std_msgs/msg/Int32` | `0` 关闭，`1` 常规攀爬，`2` 200 mm 台阶 |
| `/imu` | `sensor_msgs/msg/Imu` | 车身姿态、角速度和线加速度 |
| `/ecat/sbus_rc` | `custom_msgs/msg/ReadSBUSRC` | 遥控器通道、在线状态和失控保护 |
| `/e_stop` | `std_msgs/msg/Bool` | `true` 请求软件急停，与 SBUS 急停合并处理 |

**指令优先级。** SBUS 遥控有效时优先处理遥控输入。默认配置下，收到过 SBUS 数据后若遥控超时或报告失控，会触发急停。排查 ROS 指令无响应时先检查遥控状态。

**持续自转。** 使用 ROS 指令源时，应持续发送 `/mobed/command` 和 `/mobed/spin`，两者超时均为 0.5 s。平移方向相对于进入模式时的车头方向，零线速度表示保持原地自转。

**电机指令。** [控制节点](src/robot_control/src/mobed_control_node.cpp) 根据方向与偏置把目标角转换到电机坐标系，再通过 [MIT 指令函数](src/robot_control/include/robot_control/controllers/mit_servo.hpp) 生成转向与偏心臂命令。轮毂使用带力矩限制的速度命令。实车增益、限幅和零位需要按硬件单独标定。
