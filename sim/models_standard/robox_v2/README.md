# ROBOX V2 平地模型

[场景索引](../README.md) · [交互仿真](../../README.md)

[robox_v2.xml](robox_v2.xml) 包含带自由基座的 30 kg 底盘、地面、碰撞几何和 12 个执行器。初始位姿为 `home`。

| 每个轮组的关节 | 功能 |
| --- | --- |
| `Steering_joint_*` | 转向 |
| `Posture_control_joint_*` | 偏心臂调节车身姿态 |
| `Wheel_joint_*` | 轮毂驱动 |

后缀 `LF`、`RF`、`LB`、`RB` 分别代表左前、右前、左后、右后。读取关节时请使用 XML 中的名称。[name_mapping.csv](name_mapping.csv) 保留 CAD 导入时的原始名称对照。

## 检查模型

安装 MuJoCo 后，从仓库根目录运行以下代码，检查模型质量和执行器数量。

```python
import mujoco

model = mujoco.MjModel.from_xml_path("sim/models_standard/robox_v2/robox_v2.xml")
data = mujoco.MjData(model)
mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
mujoco.mj_forward(model, data)
print(mujoco.mj_getTotalmass(model), model.nu)  # 30.0 12
```

运行 `python sim/models_standard/robox_v2/view_model.py` 可打开标准查看器。需要键盘驾驶时，请先按 [仿真指南](../../README.md#编译控制库) 构建控制库，再运行 `python sim/mobed_sim_native.py --arena flat`。

[meshes/](meshes/) 中的 13 个 OBJ 文件供多个场景共用。模型导出源文件保存在 [sim/sources/](../../sources/)。
