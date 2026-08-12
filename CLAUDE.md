# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## 项目概述

`agt_navigation_v2` 是面向农业机器人导航实验的 ROS 2 Humble 模块化平台。20 个 `agt_*` 包通过 colcon 构建，覆盖传感器适配、建图、定位、地图处理、Nav2 导航、安全链、底盘适配、覆盖规划、示教复现、评测和 Web 控制台。

## 构建

```bash
# 主工作区
source /opt/ros/humble/setup.bash
cd ~/agt_navigation_v2
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
source install/setup.bash

# 覆盖规划依赖需要独立外部工作区（不 source 旧 overlay）
COVERAGE_WS=${COVERAGE_WS:-$HOME/agt_coverage_ws}
mkdir -p "$COVERAGE_WS/src"
vcs import "$COVERAGE_WS/src" < nav_dependencies.repos
# 验证：vcs export --exact "$COVERAGE_WS/src" 全部为 40 位 commit SHA
rosdep install --from-paths "$COVERAGE_WS/src/opennav_coverage" "$COVERAGE_WS/src/Fields2Cover" \
  --ignore-src -y
cd "$COVERAGE_WS"
colcon build --symlink-install --packages-up-to opennav_row_coverage \
  --cmake-args -DUSE_ORTOOLS_VENDOR=ON \
  -DFETCHCONTENT_SOURCE_DIR_steering_functions=... \
  -DFETCHCONTENT_SOURCE_DIR_matplotplusplus=... \
  -DFETCHCONTENT_SOURCE_DIR_nlohmann_json=...
```

完整覆盖依赖构建命令见 [`docs/development/coverage_dependencies.md`](docs/development/coverage_dependencies.md)。

## 测试

项目测试是 Python（pytest），不依赖 ROS 运行时，可直接运行：

```bash
cd ~/agt_navigation_v2
python3 -m pytest tests/ -v
# 单个测试文件
python3 -m pytest tests/test_project_contracts.py -v
```

测试检查命名契约、包布局、launch 文件语法、车辆几何一致性、语义地图合同、覆盖 bringup 合同等。不包含运行时 ROS 集成测试。

## 架构分层

- **适配与描述层**：`agt_description`（机器人 URDF/Xacro）、`agt_sensor_adapters`（MID360 CustomMsg→PointCloud2 转换与自滤波）
- **建图定位感知层**：`agt_mapping`（FAST-LIVO2），`agt_localization`（NDT-OMP 重定位，唯一 `map→odom` 发布者），`agt_localization_fusion`，`agt_perception`
- **地图与规划层**：`agt_map_processing`（OctoMap→2D OccupancyGrid），`agt_navigation`（Nav2 waypoint Action），`agt_coverage_planning`（Fields2Cover 覆盖路径）
- **执行与安全层**：`agt_safety`（安全链，唯一导航速度出口），`agt_chassis`（BUNKER CAN 适配），`agt_ui_bridge`（无 Qt/ROS 依赖的地图与语义 I/O 库），`agt_experiment_manager`
- **系统边界**：`agt_bringup`（launch 编排），`agt_system_manager`（模式切换、健康、TaskReadiness），`agt_map_manager`（地图版本管理），`agt_web_console`
- **评测层**：`agt_evaluation`
- **示教复现**：`agt_teach_repeat`（从 rosbag2 提取示教路径，Nav2 FollowPath 复现的可选客户端）

## 命名契约

- 包名：`agt_<模块>`，小写 snake_case，20 个包由 `test_project_contracts.py` 强制执行
- Topic：`/agt/<领域>/<名称>`，如 `/agt/sensors/lidar/points`
- Frame：无前导 `/`：`map`、`odom`、`base_footprint`、`base_link`、`lidar_link`、`imu_link`
- 节点名：`agt_<模块>_<功能>`
- MID360 输入 topic `/agt/sensors/lidar/custom` 保留；跨模块点云统一使用 PointCloud2，不扩散 Livox CustomMsg
- TF 发布责任唯一：`agt_localization` → `map→odom`，FAST-LIVO2 adapter → `odom→base_footprint`，`agt_description` → `base_footprint→sensor`

## 车辆几何单一数据源

[`profiles/platforms/<platform>.yaml`](profiles/platforms/) 是车辆外形与导航 footprint 的规范来源。Nav2 costmap、perception 裁剪、覆盖验证都必须消费平台 profile。不要在 coverage 配置中复制 footprint 或叠加第二套安全裕量。`test_vehicle_geometry_contracts.py` 检查一致性。

## 语义地图合同

语义对象以 GeoJSON + `coverage.yaml` 独立保存，使用 `frame_id: map`、米制坐标、ROS 右手系。不写入基础 PGM。版本化合同见 [`docs/interfaces/semantic_map_schema.md`](docs/interfaces/semantic_map_schema.md)。运行时文件在 `runtime/maps/<map_id>/semantic/`，不提交 Git。

## 关键安全约束

- **永远不要**绕过 `agt_safety` 发布速度或直接向底盘发送 `/cmd_vel`
- **永远不要**让多个节点发布同一条 TF 边
- 导航、示教复现等其他模块发布速度必须通过 `Nav2 → agt_safety → agt_chassis` 链
- `TaskReadiness`（`/agt/system/task_readiness`）是共享的 fail-closed 门禁；GUI 按钮不是授权边界
- Keepout mask 仅接入 global costmap 的 `StaticLayer → KeepoutFilter → InflationLayer` 链，不加到 local obstacle 链
- `/agt/coverage/path_raw` 永远不可执行；只有通过完整 Validator 的 path_validated 才能进入执行链

## 核心 Action 接口

所有接口定义在 [`src/agt_interfaces/`](src/agt_interfaces/)（ROSIDL 生成，C++ 和 Python 均可用）：

- `ExecuteWaypointTask`：多点导航任务，服务端在 `agt_navigation`
- `ExecuteCoverageTask`：覆盖任务，服务端在 `agt_coverage_planning`
- `Relocalize`：自动重定位，服务端在 `agt_localization`
- `ManageMappingSession`：建图会话管理（START/FINALIZE_CAPTURE/COMMIT/DISCARD/STATUS），服务端在 `agt_mapping`
- `ChangeSystemMode`：白名单系统模式切换，服务端在 `agt_system_manager`

Qt、Web、CLI 等前端必须使用这些 Action，不得自行编排底层步骤。

## Profile 系统

[`profiles/`](profiles/) 按类型分层：
- `platforms/`：BUNKER、MK-mini、greenhouse_ackermann 的几何、速度、运动学参数
- `environments/`：大棚等环境配置
- `sensors/`：MID360 等传感器参数
- `experiments/`：实验配置

外参按底盘分开保存在 `src/agt_description/config/<platform>_mid360.yaml`，不要维护两份相同外参。

## 第三方依赖

- **Vendor 到仓库**（`third_party/`）：FAST-LIVO2、livox_ros_driver2、rpg_vikit、relocalization_core/ndt_omp_ros2、ros_qt5_gui_app、bunker_ros2、ugv_sdk。固定 commit，构建兼容调整已做。`ros_qt5_gui_app` 是维护 fork，修改需同步到 fork 并更新固定提交。
- **外部工作区**（`nav_dependencies.repos`）：opennav_coverage（`humble-v2`）、Fields2Cover（`v2.0.0`）及其传递依赖。不 vendor 到主仓库。

## 运行时目录结构

`runtime/` 下是实验产物，不提交 Git（`runtime/maps/`、`runtime/rosbag/`、`runtime/mapping_sessions/` 等在 `.gitignore` 中）。地图版本为不可变 bundle：`runtime/maps/<map_id>/versions/<map_version_id>/`，含 `manifest.yaml` 作为可移植真源。

## 关键模式

- **文档更新**：任何影响架构或接口的变更必须同步更新 `docs/`、`AGENTS.md` 和 `docs/migration/migration_matrix.md`
- **离线回归优先**：项目契约与各 package 均提供离线回归测试
- **占位符显式化**：未实现功能要显式标记，方便后续迁移任务识别
- **小步变更**：优先小规模、可审查的变更
- **每个模块文档化**：说明输入、输出、TF 责任和非目标
