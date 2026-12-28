# MuJoCo 场景索引

[返回仿真指南](../README.md) · [出生点与命令示例](../README.md#场景与出生点)

下表列出 [原生仿真](../mobed_sim_native.py) 实际加载的 MJCF 入口。每个入口都包含 ROBOX V2 的 12 个执行器。只想检查场地时，可使用下方的独立场景文件。

| `--arena` | MJCF 入口 | 适合测试 |
| --- | --- | --- |
| `flat` / `robox` | [robox_v2.xml](robox_v2/robox_v2.xml) | 平地行驶、横移、自转和姿态控制 |
| `playground` | [robot_playground.xml](playground/robot_playground.xml) | 50、100、200 mm 台阶、坡道、起伏路与中央高地双级台阶 |
| `rmuc2027` / `rmuc2027_hd` | [robot_rmuc2027.xml](RMUC2027_MuJoCo/robot_rmuc2027.xml) | RMUC 2027 完整场地，默认入口 |
| `rmuc2027_physics` / `rmuc2027_lite` | [robot_rmuc2027_physics.xml](RMUC2027_MuJoCo/robot_rmuc2027_physics.xml) | 去掉纯显示几何的 RMUC 场地 |
| `rmul2027_3v3` / `3v3` | [robot_rmul_3v3.xml](RMUL2027_3V3/robot_rmul_3v3.xml) | RMUL 2027 3V3 高地、桥面与台阶 |

## 修改场地或机器人

- [ROBOX V2](robox_v2/README.md) 提供平地模型和共享的 [OBJ 网格](robox_v2/meshes/)。各场景分别定义机器人关节与执行器，修改平地 XML 后请同步检查其他入口。
- [障碍测试场](playground/playground_arena.xml) 单独定义地形，测试起点在 `robot_playground.xml` 的 `keyframe` 中。
- [RMUC 场地说明](RMUC2027_MuJoCo/README.md) 包含坐标系、碰撞分组与查看器用法。独立查看场地可加载 [scene.xml](RMUC2027_MuJoCo/scene.xml) 或 [scene_physics.xml](RMUC2027_MuJoCo/scene_physics.xml)。
- [RMUL 3V3 场地](RMUL2027_3V3/field_3v3.xml) 由 `robot_rmul_3v3.xml` 引入，网格和纹理在同目录的 `meshes/` 与 `textures/` 下。

各入口通过相对路径引用资源。复制模型时保留 `models_standard/` 目录结构，单独复制 XML 会丢失网格、贴图或场地定义。
