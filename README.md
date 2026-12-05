# EViDS

**EViDS: An Environment-Vehicle Dynamics Integrated Simulation Platform for Intelligent Chassis Development**

[English](#english) | [中文](#中文) | [Run EViDS](#choose-a-co-simulation-workflow) · [运行方式](#选择联仿方案) | [Paper (arXiv)](https://arxiv.org/abs/2611.17660) | [PDF](https://arxiv.org/pdf/2611.17660)

## English

### Overview

Intelligent chassis development increasingly requires the integration of environmental and perception information with high-fidelity vehicle dynamics to support environment-aware chassis control. Existing autonomous-driving simulators and professional vehicle dynamics tools generally serve different purposes, making it difficult to integrate environmental information, vehicle dynamics, and chassis algorithms.

EViDS is an Environment–Vehicle Dynamics Integrated Simulation Platform for Intelligent Chassis Development. It integrates CARLA-based environment and sensor simulation with CarSim-based high-fidelity vehicle dynamics. Reference-pose-based state alignment and multi-rate interaction maintain spatial and temporal consistency, while ray-casting-based tire–road interaction transfers environmental information to the vehicle dynamics model. Scenario configuration, synchronized data acquisition, and algorithm interfaces further support intelligent chassis development.

The paper evaluates EViDS through environment–dynamics interaction tests with comparisons against standalone CarSim, as well as intelligent chassis applications. The results show that EViDS preserves vehicle dynamics characteristics, reliably transfers environmental information, and supports online closed-loop intelligent chassis control, providing a unified simulation basis for intelligent chassis development and validation. [Paper (arXiv)](https://arxiv.org/abs/2611.17660)

![Overall architecture of EViDS](docs/images/evids-platform-architecture.png)

*MATLAB/Simulink architecture of EViDS ([Fig. 1 in the paper][paper-architecture-figure]).*

<a name="double-lane-change-demonstration"></a>

The two clips below use the same driver model and double-lane-change road setup. The first shows the maneuver in EViDS, with the CARLA scene replay synchronized to the front-wheel tire forces computed by CarSim. The second shows the corresponding standalone CarSim run.

<p align="center">
  <img src="docs/images/evids-town03-video-plot.gif" alt="EViDS double lane change in CARLA Town03 with synchronized CarSim front tire forces">
  <br><em>EViDS co-simulation in CARLA Town03</em>
</p>

<p align="center">
  <img src="docs/images/carsim-standalone-video-plot.gif" alt="Double lane change with synchronized native Video + Plot in standalone CarSim">
  <br><em>Standalone CarSim Video + Plot</em>
</p>

In separate validation tests with equivalent road inputs, the vehicle dynamics responses from EViDS and standalone CarSim agreed closely under the selected low-friction and local road-elevation conditions. [Paper § 4.1][paper-validation]

### Choose a co-simulation workflow

Both workflows use CARLA for the driving environment and sensors and CarSim for vehicle and tire dynamics. Choose the entry point that fits where you develop and run your controller.

| Workflow | How to start | Guide |
| --- | --- | --- |
| MATLAB/Simulink | Use the CarSim S-Function in `EVIDS_core.slx`. In CarSim, select **Send to Simulink**, then run the model in Simulink. | [MATLAB/Simulink setup](#matlabsimulink-workflow) |
| Python | Generate the CarSim case with **Run Math**. The Python runner loads the 64-bit CarSim solver DLL and exchanges data with CARLA through its Python API. | [Python setup](#python-co-simulation) |

The Simulink model calls the CARLA helpers under [`python/`](python/). The standalone runner and its configuration are under [`python_cosim/`](python_cosim/).

### Three cross-platform interaction mechanisms

The three mechanisms govern vehicle-state exchange and road feedback along the signal paths in Figure 1. The figure shows the MATLAB/Simulink implementation described in the paper. [Paper § 2.2][paper-workflow]

- **Reference-pose alignment** · [Paper § 2.2.1][paper-alignment]  
  Maps the vehicle pose and four wheel contact points from CarSim to CARLA using the initial pose as the reference. [Simulink `Coordinate conversion`](EVIDS_core.slx) · [Python `CarSimToCarlaMapper`](python_cosim/coordinate_mapping.py#L8)
- **Multi-rate data interaction** · [Paper § 2.2.2][paper-multirate]  
  Schedules CARLA scene and sensor updates separately from tire–road queries. [MATLAB `stepImpl`](EVIDSClosedLoopSensorsV2.m#L353-L385) · [Python `MultiRateSchedule`](python_cosim/multirate.py)
- **Ray-based tire–road interaction** · [Paper § 2.2.3][paper-raycast]  
  Uses downward rays at the four tire contact points to estimate local road height and friction for CarSim. [MATLAB four-wheel ray queries](EVIDSClosedLoopSensorsV2.m#L464-L491) · [Python `sample_surface`](python_cosim/carla_bridge.py#L334)

### Scenario selection and reference paths

The scenario GUI lets you select a CARLA map, scene and maneuver, preview the reference path and its endpoints, and export it for use in a test setup. The example below uses `Town03 → Mixed urban route → Curve following | 1`. [GUI quick start and code map](scenario_selection/README.md#english) · [Paper § 3.1][paper-scenarios]

Use the exported CSV or MAT data when preparing the road or driver path in the selected CarSim case.

<p align="center">
  <img src="docs/images/evids-scenario-selection.png" width="900" alt="EViDS scenario GUI showing the Town03 curve-following reference path and endpoints">
  <br><em>Selected maneuver and reference path</em>
</p>

<p align="center">
  <img src="docs/images/evids-scenario-selection.gif" width="900" alt="EViDS workflow for choosing the Town03 map, scene and maneuver and generating the path">
  <br><em>Selecting a map, scene and maneuver and generating the full path</em>
</p>

### Python co-simulation

The Python workflow runs the vehicle–environment loop from a terminal. The selected CarSim case supplies the vehicle, road, initial pose and native driver. Python maps the vehicle pose and wheel contact points into CARLA, then feeds the sampled road height and longitudinal and lateral friction values back to CarSim. An optional Python controller can provide a steering command through `imports.steering`.

1. Use Windows x64 with 64-bit Python 3.7, CARLA 0.9.11 and its matching Python client, and a licensed CarSim 2019 installation with `carsim_64.dll`. Create or activate the `carla_env` Conda environment. [Environment definition](python_cosim/environment.yml)
2. Select the vehicle, driver and road in CarSim, then run **Run Math** to generate the case files. In `python_cosim/`, copy the template to `full_cosim_config.json`. Set `run_source.carsim_simfile` to the generated `simfile.sim`, set `run_source.solver_dll` to the local DLL, and choose the matching `carla.map`. Match the case's road, initial position and heading to the CARLA map. Use ASCII paths for the CarSim case and the local configuration directory. [Configuration template](python_cosim/full_cosim_config.example.json)
3. Start CARLA, then run the following commands from `python_cosim/` in the activated environment.

   ```powershell
   python verify_environment.py --config full_cosim_config.json --check-server
   python run_carla_carsim.py --config full_cosim_config.json --duration 6
   ```

The template uses ordinary roads with μ = 1. It queries tire–road feedback and records CarSim states every **1 ms** of simulation time. CARLA world, visual pose and enabled sensor sampling update every **50 ms**. Set the periods as integer multiples of the native CarSim solver step. The supplied template targets a 1 ms solver step. Use `carla.surface` to configure low-friction or elevated road sections and `carla.sensors` to enable semantic, depth, stereo RGB or LiDAR data.

The runner writes CarSim states, CARLA frame records, sampled lane data and a run summary to `outputs/full_python/` beside the local configuration. It also writes native CarSim results under `outputs/`. Use `--publish-results` to update the case's `LastRun` results with a backup. The Python workflow was checked in a six-second Town04 run on ordinary roads. [Python run guide and result files](python_cosim/README.md#english)

- **Solver interface and case preparation.** Loads the VehicleSim DLL and prepares a working copy of the selected case. [Solver adapter](python_cosim/carsim_adapter.py) · [Case preparation](python_cosim/prepare_run.py)
- **Run control and recording.** Orchestrates solver steps, CARLA and the controller, and records synchronized samples. [Runner](python_cosim/run_carla_carsim.py) · [Recorder](python_cosim/recorder.py)
- **Controller examples.** Provides Python steering-controller examples and a loader for user-defined controllers. [Examples](python_cosim/controllers/) · [Controller loader](python_cosim/controller_loader.py)

### MATLAB/Simulink workflow

#### Requirements

<table align="center">
  <thead><tr><th scope="col" align="left">Component</th><th scope="col" align="center">Version</th></tr></thead>
  <tbody>
    <tr><td>Operating system</td><td align="center">Windows</td></tr>
    <tr><td>MATLAB / Simulink</td><td align="center">R2021b</td></tr>
    <tr><td>CarSim</td><td align="center">2019.1</td></tr>
    <tr><td>CARLA</td><td align="center">0.9.11</td></tr>
    <tr><td>Python</td><td align="center">3.7 (64-bit)</td></tr>
    <tr><td>NumPy</td><td align="center">1.21.6</td></tr>
    <tr><td>opencv-python</td><td align="center">4.5.5.64</td></tr>
  </tbody>
</table>

Install the packages listed in [`requirements.txt`](requirements.txt) in the Python environment used by MATLAB.

```bash
python -m pip install -r requirements.txt
```

Install the CARLA 0.9.11 Python client for 64-bit Python 3.7, or set its external egg path in the [initializer](evids_test_initialize.m). Install MATLAB, CarSim, and CARLA separately.

#### Configuration

Edit the values at the top of `evids_test_initialize.m` before opening the model:

| Variable | Description |
| --- | --- |
| `env.PythonExe` | Full path to the 64-bit Python 3.7 executable. |
| `env.CarlaEgg` | Path to the matching CARLA client egg; leave empty if the client is already installed. |
| `env.CarlaExe` | Full path to `CarlaUE4.exe`; may be empty when automatic startup is disabled. |
| `env.CarSimSolvers` | CarSim solver directory containing `Solver_SF.slx` or `Solver_SF.mdl`. |
| `env.CarlaHost` / `env.CarlaPort` | CARLA server address; defaults to `localhost:2000`. |
| `env.AutoStartCarla` | Automatically start the local CARLA server when needed. Set to `false` for a manually started or remote server. |
| `env.StopTime` | Simulation duration in seconds; defaults to `5`. |

Use MATLAB single-quoted strings for paths. The model automatically calls the initialization function during loading and before simulation.

#### Run the simulation

See the [step-by-step quick start](README_运行步骤.md#english) for setup and the first run.

1. Set the MATLAB current folder to this repository directory, or add the directory to the MATLAB path.
2. Fill in the installation paths in `evids_test_initialize.m`.
3. Configure the CarSim case with the 12 imports and 14 exports below, in exactly the specified order.
4. Select `EVIDS_core.slx` as the Simulink model in CarSim and click **Send to Simulink**.
5. Click **Run** in Simulink.

CarSim generates its own `simfile.sim` and case files. These must correspond to the selected vehicle, road, and import/export configuration.

#### CarSim interface

Wheel order is **L1, R1, L2, R2**: front left, front right, rear left, rear right.

**12 imports — Simulink to CarSim:**

```text
1–4:  IMP_ZGND_L1, IMP_ZGND_R1, IMP_ZGND_L2, IMP_ZGND_R2
5–8:  IMP_MUX_L1,  IMP_MUX_R1,  IMP_MUX_L2,  IMP_MUX_R2
9–12: IMP_MUY_L1,  IMP_MUY_R1,  IMP_MUY_L2,  IMP_MUY_R2
```

The feedback vector is `[Z(1:4); Mu(1:4); Mu(1:4)]`. Use **Replace** mode. `Z` is measured in metres relative to each wheel's initial road baseline; `Mu` is dimensionless and is used for both longitudinal and lateral friction.

**14 exports — CarSim to Simulink:**

```text
1–6:   Xo, Yo, Zcg_TM, Pitch, Roll_E, Yaw
7–10:  Xctc_L1, Yctc_L1, Xctc_R1, Yctc_R1
11–14: Xctc_L2, Yctc_L2, Xctc_R2, Yctc_R2
```

Position units are metres and attitude units are degrees. Use `Zcg_TM` and `Roll_E` as listed. See the [detailed interface and coordinate mapping](docs/CarSim接口.md).

#### Props and ray feedback

Configure prop blueprints, spawn transforms, friction coefficients, and height responses in `evids_test_props.m`. The included Town04 example contains a raised prop and a tiled low-friction area.

Static prop geometry is cached after the first CARLA world update. Restart the simulation after moving or deleting registered props externally. Proximity only controls ray frequency; `Mu`, `Z`, and detection flags are determined by actual ray hits.

Road height away from props is also sampled at 10 Hz. Reduce `FarRaycastDt` when finer sampling of ordinary road irregularities is required.

See the [ray-feedback guide](README_自适应射线.md#english) for the scheduling parameters and hit-processing rules.

#### Code and outputs

| Code file | Related section or supporting role | What it does |
| --- | --- | --- |
| [`EVIDS_core.slx`](EVIDS_core.slx) | [§ 2.1][paper-architecture] Architecture and [§ 2.2.1][paper-alignment] state alignment | Connects the CarSim S-Function to the MATLAB System block, maps the vehicle and wheel coordinates, and routes road feedback. |
| [`EVIDSClosedLoopSensorsV2.m`](EVIDSClosedLoopSensorsV2.m) | [§ 2.1][paper-architecture] World and sensor management and [§ 2.2][paper-workflow] runtime mechanisms | Connects to CARLA, updates the visual vehicle, manages props and sensor ports, and runs the four wheel ray queries. |
| [`evids_test_ray_schedule.m`](evids_test_ray_schedule.m) | [§ 2.2.2][paper-multirate] Adaptive scheduling in this repository | Selects the ray-query interval using wheel-to-prop distance, speed-based look-ahead and exit hysteresis. |
| [`evids_test_resolve_ray_hits.m`](evids_test_resolve_ray_hits.m) | [§ 2.2.3][paper-raycast] Tire–road interaction | Resolves height, friction and the prop-hit flag from ray intersections and registered prop geometry. |
| [`evids_test_props.m`](evids_test_props.m) | [§ 3.2][paper-props] Road-condition configuration | Defines the Town04 example's prop blueprints, placement, friction and height response. |
| [`evids_test_validate_prop_definitions.m`](evids_test_validate_prop_definitions.m) | [§ 3.2][paper-props] Prop configuration support | Checks prop definitions before spawning actors. |
| [`evids_test_spawn_vehicle_v2.m`](evids_test_spawn_vehicle_v2.m) | [§ 2.2.1][paper-alignment] Vehicle initialization support | Calls the Python spawner with the mapped initial pose. |
| [`python/evids_ghost_vehicle.py`](python/evids_ghost_vehicle.py) | [§ 2.2.1][paper-alignment] Vehicle initialization support | Places the kinematic CARLA vehicle at the mapped CarSim pose and records spawn diagnostics. |
| [`python/evids_test_sensor_manager.py`](python/evids_test_sensor_manager.py) | [§ 2.1][paper-architecture] Sensor management | Handles callbacks for RGB, semantic and depth cameras and LiDAR. These sensor interfaces are optional and disabled in the supplied model. |
| [`evids_test_initialize.m`](evids_test_initialize.m) | Simulation startup | Sets local tool paths, connection parameters and run duration, and prepares the results directory. |
| [`evids_test_initialize_python.m`](evids_test_initialize_python.m) | [§ 2.1][paper-architecture] CARLA Python API setup | Configures MATLAB's Python environment and loads the compatible CARLA client and sensor module. |
| [`ensure_carla_for_test.ps1`](ensure_carla_for_test.ps1) | CARLA server startup | Checks the RPC endpoint and starts the local CARLA server when required. |
| [`evids_test_schedule_results.m`](evids_test_schedule_results.m) | Simulation logging support | Schedules result export after the Simulink run stops. |
| [`evids_test_save_results.m`](evids_test_save_results.m) | Wheel feedback logging and inspection | Saves logged signals and wheel feedback, including height, friction and prop detection. |
| [`requirements.txt`](requirements.txt) | Python dependencies | Pins NumPy and OpenCV versions for Python 3.7. |

Run outputs are written to `results/<timestamp>/`. They include MAT data, wheel-feedback CSV and PNG files, a numerical summary, vehicle-spawn diagnostics, and the cached prop geometry.

### Paper and Citation

If you use EViDS in your research, please cite the following paper.

*EViDS: An Environment–Vehicle Dynamics Integrated Simulation Platform for Intelligent Chassis Development*  
Lu Xiong, Yiming Zhou, Xuge Hu, Yi Zhang, Haoran Lv, and Chen Tang  
Accepted at CEVVE2026. The preprint is available on [arXiv](https://arxiv.org/abs/2611.17660) and as a [PDF](https://arxiv.org/pdf/2611.17660).

```bibtex
@misc{xiong2026evids,
  title         = {{EViDS}: An Environment--Vehicle Dynamics Integrated Simulation Platform for Intelligent Chassis Development},
  author        = {Xiong, Lu and Zhou, Yiming and Hu, Xuge and Zhang, Yi and Lv, Haoran and Tang, Chen},
  year          = {2026},
  eprint        = {2611.17660},
  archivePrefix = {arXiv},
  primaryClass  = {cs.RO},
  url           = {https://arxiv.org/abs/2611.17660}
}
```

---

## 中文

### 项目简介

智能底盘开发日益需要将环境与感知信息同高保真车辆动力学相结合，以支持利用环境信息的智能底盘控制。现有自动驾驶仿真器和专业车辆动力学工具通常面向不同用途，因此难以在同一仿真平台中集成环境信息、车辆动力学和底盘算法。

EViDS 是面向智能底盘开发的环境–车辆动力学一体化仿真平台，集成了基于 CARLA 的环境与传感器仿真和基于 CarSim 的高保真车辆动力学。基于参考位姿的状态对齐与多速率交互保持空间和时间一致性，基于射线的轮路交互将环境信息反馈给车辆动力学模型。平台还提供工况配置、同步数据采集和算法接口。[查看主页框架图](#overview)

论文通过环境–动力学交互试验中的 CarSim 对照，以及智能底盘应用，对 EViDS 进行了评估。结果表明，EViDS 能保持车辆动力学特性，可靠地反馈环境信息，并支持智能底盘控制的在线闭环运行，为智能底盘开发和验证提供统一的仿真基础。[论文（arXiv）](https://arxiv.org/abs/2611.17660)

两段动图采用相同的驾驶员模型和双移线路面设置。第一段展示 EViDS 联合仿真，CARLA 场景与 CarSim 计算的前轮轮胎力同步显示。第二段展示同一工况在独立 CarSim 仿真中的运行画面。[查看两段动图](#double-lane-change-demonstration)

论文以施加等效道路输入的独立 CarSim 仿真为基准，在选定的低附着和局部路面高程变化工况下验证了车辆动力学响应的一致性。[论文第 4.1 节][paper-validation]

### 选择联仿方案

两种方案均由 CARLA 提供驾驶环境和传感器，由 CarSim 求解车辆与轮胎动力学。可根据控制算法的开发环境选择入口。

| 联仿方案 | 启动方式 | 运行说明 |
| --- | --- | --- |
| MATLAB/Simulink | 利用 `EVIDS_core.slx` 中的 CarSim S-Function。先在 CarSim 中选 **Send to Simulink**，再运行模型。 | [MATLAB/Simulink 配置](#matlabsimulink-方案) |
| Python | 在 CarSim 中通过 **Run Math** 生成工况文件。Python 入口直接加载 64 位 CarSim 求解器，并通过 CARLA Python API 交换数据。 | [Python 配置](#python-联仿) |

Simulink 调用 `python/` 中的 CARLA 辅助代码，独立联仿入口和配置模板位于 [`python_cosim/`](python_cosim/)。

### 三个跨平台交互机制

图 1 展示了论文中的 MATLAB/Simulink 实现。以下三个机制负责 CarSim 与 CARLA 之间的车辆状态交换和轮路反馈，两种联仿方案各有对应代码。[论文第 2.2 节][paper-workflow]

- **基于参考位姿的状态对齐** · [论文第 2.2.1 节][paper-alignment]  
  以初始位姿为参考，将车身位姿和四轮接地点从 CarSim 映射到 CARLA。[Simulink `Coordinate conversion`](EVIDS_core.slx) · [Python `CarSimToCarlaMapper`](python_cosim/coordinate_mapping.py#L8)
- **多速率数据交互** · [论文第 2.2.2 节][paper-multirate]  
  分别调度 CARLA 场景和传感器更新，以及四轮的轮路查询。[MATLAB `stepImpl`](EVIDSClosedLoopSensorsV2.m#L353-L385) · [Python `MultiRateSchedule`](python_cosim/multirate.py)
- **基于射线的轮路交互** · [论文第 2.2.3 节][paper-raycast]  
  在四轮接地点向下发射射线，将局部路面高度和附着系数反馈给 CarSim。[MATLAB 四轮射线查询](EVIDSClosedLoopSensorsV2.m#L464-L491) · [Python `sample_surface`](python_cosim/carla_bridge.py#L334)

### 工况配置与参考路径

工况选择界面可按 CARLA 地图、场景和工况筛选参考路径，预览曲线及起终点，并导出完整路径。示例采用 `Town03 → Mixed urban route → Curve following | 1`。[查看界面和操作演示](#scenario-selection-and-reference-paths) · [GUI 运行说明与代码](scenario_selection/README.md#中文) · [论文第 3.1 节][paper-scenarios]

导出的 CSV 或 MAT 数据可用于在 CarSim 中配置道路或驾驶员参考路径。

### Python 联仿

Python 方案从终端启动环境–车辆动力学闭环。车型、道路、初始位姿和原生驾驶员由所选 CarSim 工况提供。Python 将车身位姿和四轮接地点映射到 CARLA，将查询到的路面高度和纵、横向附着系数反馈给 CarSim。需要接入自编转向控制器时，可配置 `imports.steering`。

1. 在 64 位 Windows 下准备 64 位 Python 3.7、CARLA 0.9.11 及其同版 Python API，以及已授权的 CarSim 2019 和 `carsim_64.dll`。创建或激活 `carla_env` Conda 环境。[环境清单](python_cosim/environment.yml)
2. 在 CarSim 中选好车型、驾驶员和道路，执行 **Run Math** 生成工况文件。在 `python_cosim/` 中将模板复制为 `full_cosim_config.json`，将 `run_source.carsim_simfile` 指向生成的 `simfile.sim`，填写 `run_source.solver_dll` 和对应的 `carla.map`。CarSim 道路、起点和航向需与 CARLA 地图匹配。CarSim 工况和本地配置目录使用英文路径。[联仿配置模板](python_cosim/full_cosim_config.example.json)
3. 启动 CARLA，在已激活的 Python 环境中切换到 `python_cosim/`，执行以下命令。

   ```powershell
   python verify_environment.py --config full_cosim_config.json --check-server
   python run_carla_carsim.py --config full_cosim_config.json --duration 6
   ```

模板默认选择普通路面（μ = 1）。按仿真时间计，四轮射线反馈和 CarSim 状态记录周期均为 **1 ms**，CARLA 场景、显示车位姿及已启用传感器的采样周期为 **50 ms**。各周期应为 CarSim 原生积分步长的整数倍，模板对应 1 ms 的积分步长。可通过 `carla.surface` 配置低附着或局部隆起路面，通过 `carla.sensors` 启用语义、深度、双目 RGB 或激光雷达。

CarSim 状态、CARLA 帧记录、车道采样和运行摘要写入本地配置同级的 `outputs/full_python/`，CarSim 原生结果写入 `outputs/`。加上 `--publish-results` 可将结果回写到所选工况的 `LastRun` 并备份旧结果。Python 方案已在 Town04 普通路面进行过 6 秒联仿验证。[Python 运行与输出说明](python_cosim/README.md#中文)

- **求解器接口与工况准备**。加载 VehicleSim DLL，准备所选工况的运行副本。[求解器接口](python_cosim/carsim_adapter.py) · [工况准备](python_cosim/prepare_run.py)
- **运行与记录**。调度求解器、CARLA 和控制器，记录按仿真时间同步的数据。[联仿入口](python_cosim/run_carla_carsim.py) · [数据记录](python_cosim/recorder.py)
- **控制器示例**。提供 Python 转向控制器示例和自定义控制器加载接口。[示例目录](python_cosim/controllers/) · [控制器加载](python_cosim/controller_loader.py)

### MATLAB/Simulink 方案

#### 运行环境

<table align="center">
  <thead><tr><th scope="col" align="left">组件</th><th scope="col" align="center">版本</th></tr></thead>
  <tbody>
    <tr><td>操作系统</td><td align="center">Windows</td></tr>
    <tr><td>MATLAB / Simulink</td><td align="center">R2021b</td></tr>
    <tr><td>CarSim</td><td align="center">2019.1</td></tr>
    <tr><td>CARLA</td><td align="center">0.9.11</td></tr>
    <tr><td>Python</td><td align="center">3.7（64 位）</td></tr>
    <tr><td>NumPy</td><td align="center">1.21.6</td></tr>
    <tr><td>opencv-python</td><td align="center">4.5.5.64</td></tr>
  </tbody>
</table>

在 MATLAB 使用的 Python 环境中安装 [`requirements.txt`](requirements.txt) 中的依赖。

```bash
python -m pip install -r requirements.txt
```

安装与 64 位 Python 3.7 匹配的 CARLA 0.9.11 客户端，或在[初始化脚本](evids_test_initialize.m)中填写外部 egg 路径。MATLAB、CarSim 和 CARLA 需单独安装。

#### 路径及参数配置

打开模型前，修改 `evids_test_initialize.m` 开头的配置：

| 变量 | 说明 |
| --- | --- |
| `env.PythonExe` | 64 位 Python 3.7 可执行文件的完整路径。 |
| `env.CarlaEgg` | 匹配的 CARLA 客户端 egg 路径；已安装客户端时可留空。 |
| `env.CarlaExe` | `CarlaUE4.exe` 的完整路径；关闭自动启动时可留空。 |
| `env.CarSimSolvers` | 包含 `Solver_SF.slx` 或 `Solver_SF.mdl` 的 CarSim 求解器目录。 |
| `env.CarlaHost` / `env.CarlaPort` | CARLA 服务地址，默认为 `localhost:2000`。 |
| `env.AutoStartCarla` | 需要时自动启动本机 CARLA；自行启动或使用远程服务时设为 `false`。 |
| `env.StopTime` | 仿真时长，单位为秒，默认为 `5`。 |

路径使用 MATLAB 单引号字符串。模型加载和仿真开始前会自动调用初始化函数。

#### 运行步骤

首次配置和运行可参照[快速开始](README_运行步骤.md#中文)。

1. 将 MATLAB 当前文件夹切换到本仓库目录，或将该目录加入 MATLAB 搜索路径。
2. 在 `evids_test_initialize.m` 中填写自己的安装路径。
3. 在 CarSim 工况中按下述顺序设置 12 个 Import 和 14 个 Export。
4. 将 CarSim 关联的 Simulink 模型设为 `EVIDS_core.slx`，点击 **Send to Simulink**。
5. 在 Simulink 中点击 **Run**。

`simfile.sim` 及相关工况文件由 CarSim 自行生成，必须与所选车辆、道路和输入输出配置对应。

#### CarSim 接口

轮序统一为 **L1、R1、L2、R2**，即左前、右前、左后、右后。

**12 个 Import：Simulink → CarSim：**

```text
1–4：  IMP_ZGND_L1, IMP_ZGND_R1, IMP_ZGND_L2, IMP_ZGND_R2
5–8：  IMP_MUX_L1,  IMP_MUX_R1,  IMP_MUX_L2,  IMP_MUX_R2
9–12： IMP_MUY_L1,  IMP_MUY_R1,  IMP_MUY_L2,  IMP_MUY_R2
```

反馈向量为 `[Z(1:4); Mu(1:4); Mu(1:4)]`，采用 **Replace** 模式。`Z` 为相对各轮初始道路基准的高度，单位为米；`Mu` 为无量纲，同时用于纵向和横向附着。

**14 个 Export：CarSim → Simulink：**

```text
1–6：   Xo, Yo, Zcg_TM, Pitch, Roll_E, Yaw
7–10：  Xctc_L1, Yctc_L1, Xctc_R1, Yctc_R1
11–14： Xctc_L2, Yctc_L2, Xctc_R2, Yctc_R2
```

位置单位为米，姿态角单位为度。请按列表使用 `Zcg_TM` 和 `Roll_E`。完整接口与坐标映射见 [详细说明](docs/CarSim接口.md)。

#### 道具与射线反馈

在 `evids_test_props.m` 中配置道具蓝图、生成位姿、附着系数和高度响应。随附 Town04 示例包含凸起道具和铺设的低附着区域。

静态道具几何在 CARLA 首帧更新后缓存。若从外部移动或删除已登记道具，应重新开始仿真。距离判断只控制射线频率；`Mu`、`Z` 和命中标志均由实际射线命中决定。

远离道具时，道路高度同样按 10 Hz 采样；若需要更细致地采样普通路面起伏，应缩短 `FarRaycastDt`。

调度参数和命中处理规则见[射线反馈说明](README_自适应射线.md#中文)。

#### 模块代码与输出

| 代码文件 | 论文小节或配套用途 | 实际功能 |
| --- | --- | --- |
| [`EVIDS_core.slx`](EVIDS_core.slx) | [第 2.1 节][paper-architecture] 总体架构与[第 2.2.1 节][paper-alignment]状态对齐 | 连接 CarSim S-Function 与 MATLAB System 模块，完成车身与四轮坐标映射及轮路反馈接线。 |
| [`EVIDSClosedLoopSensorsV2.m`](EVIDSClosedLoopSensorsV2.m) | [第 2.1 节][paper-architecture] 场景与传感器管理及[第 2.2 节][paper-workflow]运行机制 | 连接 CARLA，更新显示车辆，管理道具和传感器端口，并执行四轮射线查询。 |
| [`evids_test_ray_schedule.m`](evids_test_ray_schedule.m) | [第 2.2.2 节][paper-multirate] 本仓库的自适应调度 | 根据轮胎接地点与道具的距离、速度提前量及退出滞回选取射线更新周期。 |
| [`evids_test_resolve_ray_hits.m`](evids_test_resolve_ray_hits.m) | [第 2.2.3 节][paper-raycast] 轮胎–路面交互 | 根据射线交点与登记道具几何解析高度、附着系数和道具命中标志。 |
| [`evids_test_props.m`](evids_test_props.m) | [第 3.2 节][paper-props] 路况配置 | 定义 Town04 示例的道具蓝图、摆放位姿、附着系数及高度响应。 |
| [`evids_test_validate_prop_definitions.m`](evids_test_validate_prop_definitions.m) | [第 3.2 节][paper-props] 道具配置配套 | 在生成道具前检查配置字段及参数。 |
| [`evids_test_spawn_vehicle_v2.m`](evids_test_spawn_vehicle_v2.m) | [第 2.2.1 节][paper-alignment] 车辆初始化配套 | 使用映射后的初始位姿调用 Python 生成车辆。 |
| [`python/evids_ghost_vehicle.py`](python/evids_ghost_vehicle.py) | [第 2.2.1 节][paper-alignment] 车辆初始化配套 | 在映射后的 CarSim 位姿放置 CARLA 显示车辆，并记录生成诊断。 |
| [`python/evids_test_sensor_manager.py`](python/evids_test_sensor_manager.py) | [第 2.1 节][paper-architecture] 传感器管理 | 处理 RGB、语义、深度相机及激光雷达的回调。随附模型默认关闭这些可选传感器。 |
| [`evids_test_initialize.m`](evids_test_initialize.m) | 仿真启动配套 | 配置本机工具路径、连接参数与仿真时长，并创建结果目录。 |
| [`evids_test_initialize_python.m`](evids_test_initialize_python.m) | [第 2.1 节][paper-architecture] CARLA Python 接口初始化 | 在 MATLAB 中配置 Python 环境，并加载兼容的 CARLA 客户端和传感器模块。 |
| [`ensure_carla_for_test.ps1`](ensure_carla_for_test.ps1) | CARLA 服务启动配套 | 检查 RPC 端口，并在需要时启动本地 CARLA 服务。 |
| [`evids_test_schedule_results.m`](evids_test_schedule_results.m) | 仿真数据保存配套 | 在 Simulink 停止运行后调度结果导出。 |
| [`evids_test_save_results.m`](evids_test_save_results.m) | 轮路反馈记录与检查 | 保存仿真记录和四轮反馈，包括高度、附着系数与道具命中。 |
| [`requirements.txt`](requirements.txt) | Python 运行依赖 | 指定与 Python 3.7 配合使用的 NumPy 和 OpenCV 版本。 |

运行结果输出到 `results/<时间戳>/`，包括 MAT 数据、四轮反馈 CSV 与 PNG、数值汇总、车辆生成诊断及道具几何快照。

### 论文与引用

如果您在研究中使用 EViDS，请引用《EViDS：面向智能底盘开发的环境—车辆动力学一体化仿真平台》。预印本可在 [arXiv](https://arxiv.org/abs/2611.17660) 查看，也可下载 [PDF](https://arxiv.org/pdf/2611.17660)。BibTeX 见[论文引用](#paper-and-citation)。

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
