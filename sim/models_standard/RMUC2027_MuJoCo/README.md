# RMUC 2027 MuJoCo 场景

按已审核的 v3 外形生成，面向轮式机器人行驶、越坡和避障。保留真实台阶、坡度、中央通道、公路圆滑起伏及回收开槽；已删除两侧基地、前哨站、资源站／兑换站、工作台、专用底座及配套能量单元。风机、堡垒和中央机关保留粗外形。场地为静态碰撞模型，机关没有运动机构。

[field.xml](field.xml) 中的场地碰撞几何由 13 个盒体和 1,538 个网格组成。显示层使用独立的网格与贴图，不参与接触。纯碰撞入口会丢弃这些显示几何。

![RMUC 2027 场地俯视图](../../../docs/images/rmuc-2027.jpg)

## 选择入口

| 文件 | 用途 |
| --- | --- |
| `robot_rmuc2027.xml` | **ROBOX V2 + 完整场地仿真**，集成 12 关节电驱与标定 Keyframe |
| `robot_rmuc2027_physics.xml` | **ROBOX V2 + 纯碰撞场地**，`discardvisual="true"`，加速物理仿真与训练 |
| `scene.xml` | 完整场地，带显示网格和纹理，可直接加载 |
| `scene_physics.xml` | 纯碰撞场地；`discardvisual="true"`，训练优先使用 |
| `field.xml` | 可被自己的机器人场景 include 的静态场地定义 |
| `rover_test.xml` | 带通用四轮测试车的演示；不是你的实际机器人 |
| `launch_robox.sh` | 启动 [原生交互仿真](../../README.md)，需要先编译控制库 |
| `launch_robox.cmd` | 在 Windows 中通过 `view_scene.py --robox` 查看带底盘的场景 |
| `launch_scene.sh` / `.cmd` | 查看 RMUC 2027 场地 |

请保留 `field.xml`、`assets/visual/` 和 `assets/textures/` 的相对路径。带底盘的场景还会引用 [../robox_v2/meshes/](../robox_v2/meshes/)。运行时无需 STEP 源文件或 CAD 软件。

## 在当前电脑查看

在当前场景目录中，Windows 可双击 `launch_scene.cmd`，Linux 可运行 `bash launch_scene.sh`。macOS 上按 [MuJoCo 查看器说明](https://mujoco.readthedocs.io/en/stable/python.html#passive-viewer) 使用 `mjpython view_scene.py`。

查看器左键拖动旋转，右键拖动平移，滚轮缩放；空格暂停／继续，R 重置。关闭窗口即可退出。

## 换一台电脑

推荐 Python 3.12；已验证的版本是 Python 3.12.15、MuJoCo 4.0.0。进入本文件夹运行：

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe view_scene.py
```

Linux 下使用 `.venv/bin/python`。图形查看器需要可用的图形环境。

```powershell
# 查看纯碰撞场地
.\.venv\Scripts\python.exe view_scene.py --physics

# 无窗口加载 ROBOX V2 场景并推进物理仿真
.\.venv\Scripts\python.exe view_scene.py --robox --headless --duration 1
```

## 接入自己的机器人

在自己的主 MJCF 中加入 `<include file="field.xml"/>`，保留场地资源文件的相对位置；机器人仍放在自己的 `worldbody` 中。可直接以 `scene_physics.xml` 为起点添加机器人。

```xml
<mujoco model="my_robot_on_rmuc2027">
  <compiler angle="radian" autolimits="true" fusestatic="true" discardvisual="true"/>
  <option timestep="0.002" integrator="implicitfast" gravity="0 0 -9.81"/>
  <include file="field.xml"/>
  <worldbody>
    <!-- 在这里放入自己的机器人 body -->
  </worldbody>
</mujoco>
```

场地碰撞体 `contype=1, conaffinity=0`；机器人碰撞几何的 `conaffinity` 必须包含位 1，常见的默认 `1/1` 可以接触。示例测试车使用 `contype=2, conaffinity=1`。不要给真实机器人的碰撞体设置 `conaffinity=0`。

场地碰撞体属于显示组 **3**，显示外表面属于组 **1**。组开关只影响可见性，不影响碰撞。直接用通用查看器打开 `scene_physics.xml` 时，需要打开组 3 才能看到场地；本包的 `--physics` 查看命令会自动处理。

`discardvisual` 会删除整个模型中 `contype=0, conaffinity=0` 的纯显示几何，也包括机器人自己的显示外壳。训练时可以使用；需要相机图像时使用 `scene.xml` 并保留显示网格。

## 坐标与接触参数

- 单位为米、千克、秒，Z 向上，重力为 −9.81 m/s²。
- 场地 X 为长向，Y 为短向，XY 原点在场地中部附近。包含外围结构的碰撞范围约为 X ±14.134 m、Y ±8.002 m、Z −0.194～3.718 m。
- 地面保留 CAD 约 1.5° 的双坡，地表高度随位置变化；不要再叠加一个大平面。将机器人放在局部地面上方留少量落下余量。
- 对原 STEP 的世界坐标：先把毫米换成米，再平移 `[0, -1.6243436765, 1.8509]` m；各实例装配姿态已包含在几何中。
- `scene.xml` 采用 2 ms 步长、`implicitfast` 积分器和 Newton 求解器。场地默认摩擦参数为 `0.85 0.005 0.0001`，`solref=0.006 1`。摩擦参数为仿真假设，实车轮胎和控制器需要单独调试。

- 用射线建立高度图时，避开恰好落在台阶竖直接缝上的单点，或在微小邻域内取多个样点。

## 来源

源文件 `RMUC2027_V1.0.0.stp`，外形已按官方 2027 V1.0.0 规则手册相关地形图核对；几何近似误差针对 CAD 缓存离散面，不是对实物尺寸的保证。`metadata.json` 保留实例来源、几何范围及审核稿哈希。

- [场地图纸原帖](https://bbs.robomaster.com/article/1970956?source=9)
- [2027 官方资料中心](https://bbs.robomaster.com/wiki/20204847)
- [比赛规则手册页面](https://bbs.robomaster.com/wiki/20204847/1969149?source=7)
