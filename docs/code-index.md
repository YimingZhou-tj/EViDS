# Code index / 代码索引

[English](#english) · [中文](#中文) · [Home](../README.md) · [中文主页](../README.zh-CN.md)

## English

The MATLAB files bearing `test` and the `EVIDSClosedLoopSensorsV2` class are runtime dependencies of the supplied model. The Python unit tests live under [python_cosim/tests](../python_cosim/tests/).

| Code file | Related section or supporting role | What it does |
| --- | --- | --- |
| [`EVIDS_core.slx`](../EVIDS_core.slx) | [§ 2.1][paper-architecture] Architecture and [§ 2.2.1][paper-alignment] state alignment | Connects the CarSim S-Function to the MATLAB System block, maps the vehicle and wheel coordinates, and routes road feedback. |
| [`EVIDSClosedLoopSensorsV2.m`](../EVIDSClosedLoopSensorsV2.m) | [§ 2.1][paper-architecture] World and sensor management and [§ 2.2][paper-workflow] runtime mechanisms | Connects to CARLA, updates the visual vehicle, manages props and sensor ports, and runs the four wheel ray queries. |
| [`evids_test_ray_schedule.m`](../evids_test_ray_schedule.m) | [§ 2.2.2][paper-multirate] Adaptive scheduling in this repository | Selects the ray-query interval using wheel-to-prop distance, speed-based look-ahead and exit hysteresis. |
| [`evids_test_resolve_ray_hits.m`](../evids_test_resolve_ray_hits.m) | [§ 2.2.3][paper-raycast] Tire–road interaction | Resolves height, friction and the prop-hit flag from ray intersections and registered prop geometry. |
| [`evids_test_props.m`](../evids_test_props.m) | [§ 3.2][paper-props] Road-condition configuration | Defines the Town04 example's prop blueprints, placement, friction and height response. |
| [`evids_test_validate_prop_definitions.m`](../evids_test_validate_prop_definitions.m) | [§ 3.2][paper-props] Prop configuration support | Checks prop definitions before spawning actors. |
| [`evids_test_spawn_vehicle_v2.m`](../evids_test_spawn_vehicle_v2.m) | [§ 2.2.1][paper-alignment] Vehicle initialization support | Calls the Python spawner with the mapped initial pose. |
| [`python/evids_ghost_vehicle.py`](../python/evids_ghost_vehicle.py) | [§ 2.2.1][paper-alignment] Vehicle initialization support | Places the kinematic CARLA vehicle at the mapped CarSim pose and records spawn diagnostics. |
| [`python/evids_test_sensor_manager.py`](../python/evids_test_sensor_manager.py) | [§ 2.1][paper-architecture] Sensor management | Handles callbacks for RGB, semantic and depth cameras and LiDAR. These sensor interfaces are optional and disabled in the supplied model. |
| [`evids_test_initialize.m`](../evids_test_initialize.m) | Simulation startup | Reads the local tool configuration and prepares the results directory. |
| [`evids_test_initialize_python.m`](../evids_test_initialize_python.m) | [§ 2.1][paper-architecture] CARLA Python API setup | Configures MATLAB's Python environment and loads the compatible CARLA client and sensor module. |
| [`ensure_carla_for_test.ps1`](../ensure_carla_for_test.ps1) | CARLA server startup | Checks the RPC endpoint and starts the local CARLA server when required. |
| [`evids_test_schedule_results.m`](../evids_test_schedule_results.m) | Simulation logging support | Schedules result export after the Simulink run stops. |
| [`evids_test_save_results.m`](../evids_test_save_results.m) | Wheel feedback logging and inspection | Saves logged signals and wheel feedback, including height, friction and prop detection. |
| [`requirements.txt`](../requirements.txt) | Python dependencies | Pins NumPy and OpenCV versions for Python 3.7. |

Run outputs are written to `results/<timestamp>/`. They include MAT data, wheel-feedback CSV and PNG files, a numerical summary, vehicle-spawn diagnostics, and the cached prop geometry.

### Python workflow and scenario GUI

- [Solver adapter](../python_cosim/carsim_adapter.py) and [case preparation](../python_cosim/prepare_run.py) connect the configured CarSim run to the solver DLL and allocate runtime files.
- [Coordinate mapping](../python_cosim/coordinate_mapping.py), [multi-rate scheduler](../python_cosim/multirate.py), and [CARLA bridge](../python_cosim/carla_bridge.py) implement the three mechanisms associated with [paper § 2.2][paper-workflow].
- [Run archive](../python_cosim/run_archive.py) preserves configuration, tool and solver timing metadata. The [recorder](../python_cosim/recorder.py) writes time-series data, and [result publication](../python_cosim/result_publisher.py) handles optional LastRun updates and backups.
- The [Python guide](../python_cosim/README.md#english) links the runners, configurable controllers and diagnostics. The [scenario-selection guide](../scenario_selection/README.md#english) indexes the GUI and path libraries described in [paper § 3.1][paper-scenarios].

## 中文

名称含 `test` 的 MATLAB 文件和 `EVIDSClosedLoopSensorsV2` 是随附模型的运行代码。Python 单元测试位于 [python_cosim/tests](../python_cosim/tests/)。

| 代码文件 | 论文小节或配套用途 | 实际功能 |
| --- | --- | --- |
| [`EVIDS_core.slx`](../EVIDS_core.slx) | [第 2.1 节][paper-architecture] 总体架构与[第 2.2.1 节][paper-alignment]状态对齐 | 连接 CarSim S-Function 与 MATLAB System 模块，完成车身与四轮坐标映射及轮路反馈接线。 |
| [`EVIDSClosedLoopSensorsV2.m`](../EVIDSClosedLoopSensorsV2.m) | [第 2.1 节][paper-architecture] 场景与传感器管理及[第 2.2 节][paper-workflow]运行机制 | 连接 CARLA，更新显示车辆，管理道具和传感器端口，并执行四轮射线查询。 |
| [`evids_test_ray_schedule.m`](../evids_test_ray_schedule.m) | [第 2.2.2 节][paper-multirate] 本仓库的自适应调度 | 根据轮胎接地点与道具的距离、速度提前量及退出滞回选取射线更新周期。 |
| [`evids_test_resolve_ray_hits.m`](../evids_test_resolve_ray_hits.m) | [第 2.2.3 节][paper-raycast] 轮胎–路面交互 | 根据射线交点与登记道具几何解析高度、附着系数和道具命中标志。 |
| [`evids_test_props.m`](../evids_test_props.m) | [第 3.2 节][paper-props] 路况配置 | 定义 Town04 示例的道具蓝图、摆放位姿、附着系数及高度响应。 |
| [`evids_test_validate_prop_definitions.m`](../evids_test_validate_prop_definitions.m) | [第 3.2 节][paper-props] 道具配置配套 | 在生成道具前检查配置字段及参数。 |
| [`evids_test_spawn_vehicle_v2.m`](../evids_test_spawn_vehicle_v2.m) | [第 2.2.1 节][paper-alignment] 车辆初始化配套 | 使用映射后的初始位姿调用 Python 生成车辆。 |
| [`python/evids_ghost_vehicle.py`](../python/evids_ghost_vehicle.py) | [第 2.2.1 节][paper-alignment] 车辆初始化配套 | 在映射后的 CarSim 位姿放置 CARLA 显示车辆，并记录生成诊断。 |
| [`python/evids_test_sensor_manager.py`](../python/evids_test_sensor_manager.py) | [第 2.1 节][paper-architecture] 传感器管理 | 处理 RGB、语义、深度相机及激光雷达的回调。随附模型默认关闭这些可选传感器。 |
| [`evids_test_initialize.m`](../evids_test_initialize.m) | 仿真启动配套 | 读取本机工具配置并创建结果目录。 |
| [`evids_test_initialize_python.m`](../evids_test_initialize_python.m) | [第 2.1 节][paper-architecture] CARLA Python 接口初始化 | 在 MATLAB 中配置 Python 环境，并加载兼容的 CARLA 客户端和传感器模块。 |
| [`ensure_carla_for_test.ps1`](../ensure_carla_for_test.ps1) | CARLA 服务启动配套 | 检查 RPC 端口，并在需要时启动本地 CARLA 服务。 |
| [`evids_test_schedule_results.m`](../evids_test_schedule_results.m) | 仿真数据保存配套 | 在 Simulink 停止运行后调度结果导出。 |
| [`evids_test_save_results.m`](../evids_test_save_results.m) | 轮路反馈记录与检查 | 保存仿真记录和四轮反馈，包括高度、附着系数与道具命中。 |
| [`requirements.txt`](../requirements.txt) | Python 运行依赖 | 指定与 Python 3.7 配合使用的 NumPy 和 OpenCV 版本。 |

运行结果输出到 `results/<时间戳>/`，包括 MAT 数据、四轮反馈 CSV 与 PNG、数值汇总、车辆生成诊断及道具几何快照。

### Python 路线与工况界面

- [求解器适配](../python_cosim/carsim_adapter.py)和[工况准备](../python_cosim/prepare_run.py)负责连接 CarSim 求解器 DLL 并创建工况运行副本。
- [坐标映射](../python_cosim/coordinate_mapping.py)、[多速率调度](../python_cosim/multirate.py)和 [CARLA 桥接](../python_cosim/carla_bridge.py)对应[论文第 2.2 节][paper-workflow]的三个核心机制。
- [运行归档](../python_cosim/run_archive.py)记录配置、软件和求解器时间。[记录器](../python_cosim/recorder.py)写出时序数据，[结果回写](../python_cosim/result_publisher.py)负责显式 LastRun 更新和备份。
- [Python 运行文档](../python_cosim/README.md#中文)索引入口、控制器及诊断代码。[工况选择说明](../scenario_selection/README.md#中文)索引[论文第 3.1 节][paper-scenarios]的 GUI 和轨迹库。

[paper-introduction]: https://arxiv.org/html/2611.17660v1#S1
[paper-architecture]: https://arxiv.org/html/2611.17660v1#S2.SS1
[paper-architecture-figure]: https://arxiv.org/html/2611.17660v1#S2.F1
[paper-workflow]: https://arxiv.org/html/2611.17660v1#S2.SS2
[paper-alignment]: https://arxiv.org/html/2611.17660v1#S2.SS2.SSS1
[paper-multirate]: https://arxiv.org/html/2611.17660v1#S2.SS2.SSS2
[paper-raycast]: https://arxiv.org/html/2611.17660v1#S2.SS2.SSS3
[paper-props]: https://arxiv.org/html/2611.17660v1#S3.SS2
[paper-validation]: https://arxiv.org/html/2611.17660v1#S4.SS1
[paper-scenarios]: https://arxiv.org/html/2611.17660v1#S3.SS1
