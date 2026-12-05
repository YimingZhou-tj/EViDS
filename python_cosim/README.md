# EViDS Python Co-Simulation

[English](#english) · [中文](#中文)

## English

This edition runs the EViDS vehicle–environment loop in Python. CarSim integrates the vehicle dynamics and can run its native closed-loop driver. Python sends the vehicle pose to CARLA and feeds the height and friction at the four tire contact points back to CarSim. Separate schedules govern road feedback, CARLA frames, optional Python control, and state recording.

### Requirements

- Windows x64 with Python 3.7 x64. [environment.yml](environment.yml) defines the `carla_env` Conda environment.
- CARLA 0.9.11 for Windows and its matching `carla-0.9.11-py3.7-win-amd64.egg`. [CARLA 0.9.11 release](https://github.com/carla-simulator/carla/releases/tag/0.9.11)
- A licensed CarSim 2019 installation, the 64-bit `carsim_64.dll`, and a case generated with **Run Math**. Use ASCII paths for the case and the directory that contains the local run configuration so the legacy solver can read its files.

### Run the co-simulation

1. Create or activate `carla_env` in PowerShell from the project directory. Use your CARLA installation path in `PYTHONPATH` if the matching API is available as the bundled egg.

   ```powershell
   conda env create -f environment.yml
   conda activate carla_env
   $env:PYTHONPATH = 'C:\Simulation\CARLA_0.9.11\PythonAPI\carla\dist\carla-0.9.11-py3.7-win-amd64.egg'
   Copy-Item full_cosim_config.example.json full_cosim_config.json
   ```

2. In CarSim, select the vehicle, driver model, target speed, and road in Run Control, then run **Run Math**. In `full_cosim_config.json`, set `run_source.carsim_simfile` to the generated `simfile.sim` and `run_source.solver_dll` to `carsim_64.dll`. Set `carla.map` to the town corresponding to the CarSim road and initial pose. `carla.vehicle_blueprint` selects the visual vehicle in CARLA.
3. Start `CarlaUE4.exe` at the host and port specified in `carla` (default `127.0.0.1:2000`). Run a six-second check from the active Python environment.

   ```powershell
   .\run_full_cosim.ps1 -Duration 6
   ```

   The equivalent Python commands work directly in the VS Code terminal, including when PowerShell script execution is restricted.

   ```powershell
   python verify_environment.py --check-server
   python run_carla_carsim.py --config full_cosim_config.json --duration 6
   ```

If the project is stored under a non-ASCII path, put the local configuration in an ASCII directory and pass its absolute path with `-Config` or `--config`. The runner creates its runtime files and outputs beside that configuration.

### Configuration and results

| Setting | Meaning |
| --- | --- |
| `timing.duration_s` | Requested simulation duration. `--duration` overrides it for a run. The CarSim case can stop earlier. |
| `timing.control_step_s` | Python controller interval when a `steering` input is configured. The template leaves steering to the selected CarSim case. |
| `timing.road_step_s` | Four-wheel raycast and height/friction feedback interval, 1 ms in the template. |
| `timing.carla_step_s` | CARLA world tick, visual pose, lane refresh scheduling, and sensor sampling interval, 50 ms in the template. |
| `timing.record_step_s` | CarSim state CSV sampling interval, 1 ms in the template. |
| `carla.surface` | `baseline_no_props` for ordinary road, `low_mu_props` for a low-friction zone, or `mound` for local elevation. Edit the position and friction settings for the selected test site. Set `spawn_props` to `true` for the low-friction props. |
| `carla.sensors` | Enable semantic segmentation, depth, stereo RGB, or LiDAR. Set `save` to `true` to write sensor frames to disk. |

Each event period must be an integer multiple of the native CarSim solver step. The template targets a 1 ms CarSim step. The Python pose mapping uses the first pose as the reference for both the vehicle and the four contact points. The CarSim case supplies the starting coordinates and heading.

The runner generates `runtime/baseline.sim`, a working copy of `Run_all.par`, and a run manifest beside the local config. `run_source.strip_external_io` removes legacy external I/O declarations from that working copy so the Python bindings can activate their own inputs. Outputs are written beside the config to `outputs/` and `outputs/full_python/`.

| Output | Contents |
| --- | --- |
| `carsim_states.csv` | Solver outputs and commands, including pose, yaw rate, acceleration and tire forces. |
| `carla_frames.csv` | CARLA frames, mapped vehicle pose, road feedback and available sensor frame IDs. |
| `lanes.json` and `run_summary.json` | Sampled lanes and run timing, step and record counts. |
| `outputs/baseline.vs` and `outputs/baseline.vsb` | Native CarSim results. Use `--publish-results` with the Python runner or `-PublishResults` with PowerShell to update the CarSim case's `LastRun` result files with a backup. |

### Code map and checks

| File | Role |
| --- | --- |
| [`run_carla_carsim.py`](run_carla_carsim.py), [`multirate.py`](multirate.py) | Co-simulation loop and event scheduling. |
| [`carsim_adapter.py`](carsim_adapter.py), [`prepare_run.py`](prepare_run.py), [`run_discovery.py`](run_discovery.py) | VehicleSim bindings, case discovery and runtime preparation. |
| [`carla_bridge.py`](carla_bridge.py), [`coordinate_mapping.py`](coordinate_mapping.py) | CARLA synchronization, sensors, tire–road queries, and coordinate conversion. |
| [`controllers/`](controllers/), [`controller_loader.py`](controller_loader.py) | Example controllers and plug-in loading. |
| [`recorder.py`](recorder.py), [`result_publisher.py`](result_publisher.py) | Time-series recording and optional CarSim result publication. |
| [`run_cosim.py`](run_cosim.py), [`config.example.json`](config.example.json) | CarSim-only diagnostic with a Python steering input. Copy the template to `config.json`, fill in the selected case and solver paths, and run `run_configured.ps1`. |

```powershell
python -m unittest discover -s tests
```

The default suite uses templates and simulated interfaces. Solver integration tests are opt-in with `CARSIM_INTEGRATION=1` and require configured local cases. Use your own CARLA and CarSim installations. The repository's scenario-selection GUI can export reference paths for CarSim case setup. [Scenario selection guide](../scenario_selection/README.md#english)

## 中文

这是 EViDS 的纯 Python 联仿运行版。CarSim 求解车辆动力学，CARLA 提供世界、传感器和四轮路面反馈。工况的车型、驾驶员、目标速度、目标轨迹和初始位姿在 CarSim 中配置，CARLA 的车辆外观由 `carla.vehicle_blueprint` 配置。

### 快速运行

1. 使用 Windows 上的 64 位 Python 3.7 环境 `carla_env`，准备 CARLA 0.9.11 及其同版 Python API、CarSim 2019 和 64 位求解器。把项目和工况放在英文路径下。首次搭建环境时可使用 [environment.yml](environment.yml)。
2. 在 CarSim 中选定工况并执行 **Run Math**。将 `full_cosim_config.example.json` 复制成 `full_cosim_config.json`，填写 `run_source.carsim_simfile`、`run_source.solver_dll` 以及匹配工况的 `carla.map`。
3. 启动 CARLA。在已激活环境的 VS Code 终端中执行以下命令。`-Duration 6` 只覆盖本次的仿真时长。

   ```powershell
   .\run_full_cosim.ps1 -Duration 6
   ```

   也可以直接执行 `python verify_environment.py --check-server` 和 `python run_carla_carsim.py --duration 6`。

### 从哪里改参数

- **联合仿真用 `full_cosim_config.json`**。`timing` 管时间，`carla.surface` 管附着和隆起工况，`carla.sensors` 管传感器。默认路面反馈为 1 ms，CARLA 的画面及传感器帧为 50 ms，状态记录为 1 ms。各周期以 CarSim 的原生积分步长为基准。
- **CarSim 单端诊断用 `config.json`**。从 `config.example.json` 创建，填入本机工况路径后通过 `run_configured.ps1` 运行。
- **运行结果在 `outputs/`**。联仿状态、CARLA 帧、车道采样和运行摘要在 `outputs/full_python/`。本地配置、运行副本和输出由 `.gitignore` 排除。需要在 CarSim 当前工况中查看 `LastRun` 时，通过 `-PublishResults` 显式回写并备份结果。

原 Town03 双移线演示使用 CarSim B-Class Hatchback、Double Lane Change (Quick Start) 原生驾驶员、80 km/h 目标车速和 μ=1。演示脚本将车身与四轮接地点一起转换到 Town03 商业街锚点。使用本版主入口时，所选 CarSim 工况的道路、初始坐标和航向应与 `carla.map` 指定的地图匹配。工况选择 GUI 可导出用于配置 CarSim 工况的参考路径。[工况选择说明](../scenario_selection/README.md#中文) · [主页演示](../README.md#double-lane-change-demonstration)
