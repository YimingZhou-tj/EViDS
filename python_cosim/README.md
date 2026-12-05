# EViDS Python Co-Simulation / EViDS Python 联仿

[English](#english) · [中文](#中文) · [Home](../README.md) · [中文主页](../README.zh-CN.md)

## English

Python runs a closed loop between the CarSim solver DLL and the CARLA Python API. CarSim supplies the vehicle, road and native driver. The bridge maps the initial pose and tire coordinates, then returns road height and longitudinal and lateral friction at all four tires. An external Python steering controller can be configured through `imports.steering`. [Workflow comparison](../docs/workflows.md#english)

### Prepare and run

Use Windows x64, Python 3.7 x64, CARLA 0.9.11 with its matching client, and a licensed CarSim 2019 installation with `carsim_64.dll`. The legacy solver reads the CarSim case and local configuration directory from ASCII paths.

From the repository root in PowerShell, enter the Python module and activate the environment. The first command after `cd` is needed when creating the environment. Replace the egg path below with the actual path to your client, or use an environment with that client already installed.

```powershell
cd python_cosim
conda env create -f environment.yml
conda activate carla_env
$env:PYTHONPATH = 'C:\Simulation\CARLA_0.9.11\PythonAPI\carla\dist\carla-0.9.11-py3.7-win-amd64.egg'
Copy-Item full_cosim_config.example.json full_cosim_config.json
```

In CarSim Run Control select the vehicle, driver, target speed and road, then execute **Run Math**. Fill these fields in the local copy of the [configuration template](full_cosim_config.example.json).

| Field | What to enter |
| --- | --- |
| `run_source.carsim_simfile` | Path to the selected case's generated `simfile.sim`. |
| `run_source.solver_dll` | Path to the local 64-bit `carsim_64.dll`. |
| `carla.map` | Town corresponding to the CarSim road, starting position and heading. |
| `carla.host`, `carla.port` | Address of the started CARLA server, default `127.0.0.1:2000`. |
| `carla.vehicle_blueprint` | Visual vehicle in CARLA, configurable independently from the CarSim vehicle. |

Start `CarlaUE4.exe` and run the following commands from `python_cosim/`. The first checks the tools and server. The second requests six seconds of simulation, subject to the case's native stop conditions.

```powershell
python verify_environment.py --config full_cosim_config.json --check-server
python run_carla_carsim.py --config full_cosim_config.json --duration 6
```

Alternatively, `.\run_full_cosim.ps1 -Duration 6` performs both steps. If the repository lives under a non-ASCII path, keep the local JSON in an ASCII directory and pass its absolute path with `--config` or `-Config`. Output paths follow the configuration. [Town04 six-second recipe](../examples/town04_python/README.md#english)

### Runtime settings

| Setting | Meaning |
| --- | --- |
| `timing.duration_s` | Requested duration in seconds. `--duration` overrides it. |
| `timing.road_step_s` | Four-wheel ray query and road feedback interval, **1 ms** in the template. |
| `timing.carla_step_s` | CARLA world tick, visual pose and enabled sensor sampling, **50 ms** in the template. |
| `timing.record_step_s` | CarSim state CSV interval, **1 ms** in the template. |
| `timing.control_step_s` | Python controller interval when `imports.steering` is configured. |
| `carla.surface` | Ordinary road `baseline_no_props` with μ = 1, `low_mu_props`, or `mound`. Set coordinates and friction for the test site. Enable `spawn_props` for low-friction props. Optional `mound_seed` reproduces randomized mound yaw. |
| `carla.sensors` | Optional semantic, depth, stereo RGB and LiDAR. Set `save` to true to write enabled sensor frames. |
| `run_source.strip_external_io` | Removes legacy external I/O declarations from the working copy of `Run_all.par` so the runner can bind inputs. |

All event periods are in simulation time and must be integer multiples of the measured native CarSim solver step. The template targets a 1 ms solver step. The first pose defines the reference for both the vehicle and the four contact points.

### Results and timing

A successful command prints a JSON summary with `status` set to `success` and a unique `run_directory`. Read `completed_requested_duration` to determine whether the requested elapsed time was reached. Each invocation allocates `outputs/runs/<run_id>/` beside its local configuration.

| Path within the run directory | Contents |
| --- | --- |
| `runtime/baseline.sim`, `runtime/Run_all.par` | Working solver input and parameter file. |
| `runtime/config.original.json`, `runtime/run_manifest.json` | Original config bytes, resolved settings and overrides, code revision and dirty state, tool versions, run timing, recorded scenario parameters and `Run_all.par` checksum. Unavailable metadata is recorded as `null`. |
| `outputs/baseline.vs`, `outputs/baseline.vsb`, `outputs/baseline_{log,echo,end}.*` | CarSim native results and diagnostic files. |
| `outputs/full_python/carsim_states.csv` | CarSim pose, dynamics outputs and input commands at the recording cadence. |
| `outputs/full_python/carla_frames.csv` | CARLA frame, mapped pose, wheel feedback and available sensor frame IDs. |
| `outputs/full_python/lanes.json`, `run_summary.json`, `sensors/` | Sampled lanes, summary and enabled sensor data in `outputs/full_python/`. |

The request is `requested_duration_s`. The solver start and stop clocks are `solver_start_time_s` and `solver_end_time_s`. Their difference is `actual_duration_s`, including the initial probe step. The real-time factor divides that duration by `wall_elapsed_s`, measured through the simulation and recording before optional LastRun publication. `simulation_duration_s` remains the full runner's requested-duration alias. The last CSV sample is on the recording time axis and can precede the final solver time.

The stop reason distinguishes the requested duration, a case stop condition, an incomplete integration batch, or a rounded step budget. A case can finish successfully with `completed_requested_duration=false`. Use `--publish-results` or PowerShell `-PublishResults` to explicitly update the case's LastRun from this run's native files with a backup.

### Diagnostic and tests

For a CarSim-only steering diagnostic, copy [config.example.json](config.example.json) to `config.json`, fill in the generated case and solver paths, then use the PowerShell wrapper or Python entry point from `python_cosim/`. The diagnostic creates its own archive and writes `outputs/carsim_python_cosim.csv` and `outputs/run_summary.json` inside it. Scripts passing `--simfile` explicitly manage those solver paths and can pass `--output`.

```powershell
.\run_configured.ps1
python run_cosim.py --config config.json
python -m unittest discover -s tests
```

The default tests cover configuration, units, mapping, scheduling, archive integrity and the mocked solver/bridge. To exercise the real CarSim DLL, provide both local configurations in an ASCII-path checkout, activate Python 3.7 and run:

```powershell
$env:CARSIM_INTEGRATION = '1'
python -m unittest discover -s tests
```

These integration tests exercise the solver DLL, binding, motion, steering and the full runner with simulated CARLA. The live CARLA check is a separate [Town04 run](../examples/town04_python/README.md#english). [Verification matrix](../docs/validation.md#english) · [Code index](../docs/code-index.md#english)

The [scenario GUI](../scenario_selection/README.md#english) exports reference paths for CarSim case setup. The [Town03 demo](../README.md#double-lane-change-demonstration) used the B-Class Hatchback, CarSim's Double Lane Change (Quick Start) driver, an 80 km/h target and μ = 1, aligned to a Town03 commercial-street anchor in its demo script. Match the road, start and heading to the selected map when preparing other cases.

## 中文

Python 通过 CarSim 求解器 DLL 和 CARLA Python API 实现联仿闭环。CarSim 工况提供车型、道路和原生驾驶员。桥接模块对齐初始位姿及四轮接地点，再向 CarSim 返回轮下高度和纵横向附着系数。通过 `imports.steering` 可接入外部 Python 转向控制器。[双路线对照](../docs/workflows.md#中文)

### 配置与运行

使用 64 位 Windows、64 位 Python 3.7、CARLA 0.9.11 及同版客户端，以及带 `carsim_64.dll` 的已授权 CarSim 2019。CarSim 工况和本机配置存放在纯 ASCII 路径下，便于旧版求解器读取。

在仓库根目录打开 PowerShell，进入 Python 模块并激活环境。首次创建环境时执行 `conda env create`。将下面的 egg 路径换成本机路径，或使用已安装该客户端的环境。

```powershell
cd python_cosim
conda env create -f environment.yml
conda activate carla_env
$env:PYTHONPATH = 'C:\Simulation\CARLA_0.9.11\PythonAPI\carla\dist\carla-0.9.11-py3.7-win-amd64.egg'
Copy-Item full_cosim_config.example.json full_cosim_config.json
```

在 CarSim Run Control 中选择车型、驾驶员、目标车速和道路，执行 **Run Math**。在[模板](full_cosim_config.example.json)的本机副本中填写以下项目。

| 字段 | 填写内容 |
| --- | --- |
| `run_source.carsim_simfile` | 所选工况生成的 `simfile.sim` 路径。 |
| `run_source.solver_dll` | 本机 64 位 `carsim_64.dll` 的路径。 |
| `carla.map` | 与 CarSim 道路、起点和航向匹配的地图。 |
| `carla.host`、`carla.port` | 已启动的 CARLA 服务地址，默认为 `127.0.0.1:2000`。 |
| `carla.vehicle_blueprint` | CARLA 中的显示车，可独立于 CarSim 车型配置。 |

启动 `CarlaUE4.exe`，从 `python_cosim/` 执行如下命令。第一条检查依赖和服务器，第二条请求 6 秒仿真，同时遵循工况的原生停止条件。

```powershell
python verify_environment.py --config full_cosim_config.json --check-server
python run_carla_carsim.py --config full_cosim_config.json --duration 6
```

也可以用 `.\run_full_cosim.ps1 -Duration 6` 连续执行两步。仓库路径含非 ASCII 字符时，将本机 JSON 放到纯 ASCII 路径下，使用 `--config` 或 `-Config` 传入绝对路径。运行目录随配置文件位置确定。[Town04 六秒示例](../examples/town04_python/README.md#中文)

### 运行参数

| 字段 | 含义 |
| --- | --- |
| `timing.duration_s` | 请求仿真时长，单位秒。`--duration` 可覆盖本次运行。 |
| `timing.road_step_s` | 四轮射线及轮路反馈周期，模板为 **1 ms**。 |
| `timing.carla_step_s` | 世界 tick、显示车及已启用传感器的采样周期，模板为 **50 ms**。 |
| `timing.record_step_s` | CarSim 状态 CSV 采样周期，模板为 **1 ms**。 |
| `timing.control_step_s` | 配置 `imports.steering` 后的 Python 控制周期。 |
| `carla.surface` | 普通路面 `baseline_no_props`（μ = 1）、低附着 `low_mu_props` 或隆起 `mound`。按试验地点设置位置和附着。生成低附着道具时启用 `spawn_props`。可用 `mound_seed` 重现随机土堆朝向。 |
| `carla.sensors` | 可启用语义、深度、双目 RGB 和激光雷达。`save` 为 true 时保存已启用传感器的帧。 |
| `run_source.strip_external_io` | 从 `Run_all.par` 运行副本移除旧外部 I/O 声明，由 Python 绑定输入。 |

所有周期按仿真时间计，必须为实测 CarSim 原生步长的整数倍，模板对应 1 ms 原生步长。车身和四轮接地点使用同一个初始位姿参考。

### 输出与计时

命令正常结束时输出 JSON 摘要，其中 `status` 为 `success`，`run_directory` 指向本次运行目录。通过 `completed_requested_duration` 判断是否达到请求时长。每次运行会在本机配置同级的 `outputs/runs/<run_id>/` 生成独立目录。

| 运行目录内的路径 | 内容 |
| --- | --- |
| `runtime/baseline.sim`、`runtime/Run_all.par` | 求解器入口和参数运行副本。 |
| `runtime/config.original.json`、`runtime/run_manifest.json` | 原始配置、实际生效参数与命令行覆盖、代码提交和未提交状态、软件版本、时间信息、道具参数及 `Run_all.par` 校验值。无法获取的信息为 `null`。 |
| `outputs/baseline.vs`、`outputs/baseline.vsb`、`outputs/baseline_{log,echo,end}.*` | CarSim 原生结果与诊断文件。 |
| `outputs/full_python/carsim_states.csv` | 位姿、动力学输出和输入命令。 |
| `outputs/full_python/carla_frames.csv` | CARLA 帧、映射后的位姿、四轮反馈和可用传感器帧号。 |
| `outputs/full_python/lanes.json`、`run_summary.json`、`sensors/` | 位于 `outputs/full_python/` 的车道采样、摘要和已启用的传感器数据。 |

`requested_duration_s` 是请求时长。`solver_start_time_s` 和 `solver_end_time_s` 是求解器起止时刻，两者之差为 `actual_duration_s`，包含初次探测积分。实时因子以实际时长除以墙钟时间 `wall_elapsed_s`，后者计至仿真和数据记录结束、可选 LastRun 回写之前。联仿的旧字段 `simulation_duration_s` 仍表示请求时长。最后一条 CSV 记录由采样周期决定，可能早于求解器停止时刻。

停止原因区分达到请求时长、工况停止条件、批积分未完成和四舍五入得到的步数用尽。工况可正常结束，同时 `completed_requested_duration=false`。使用 `--publish-results` 或 PowerShell 的 `-PublishResults` 可将本次原生结果显式回写到 CarSim 的 LastRun 并备份旧结果。

### CarSim 单端诊断和测试

将 [config.example.json](config.example.json) 复制为 `config.json`，填好本机工况和求解器路径后，从 `python_cosim/` 使用 PowerShell 或 Python 入口运行。诊断也创建独立归档，将 `outputs/carsim_python_cosim.csv` 和 `outputs/run_summary.json` 写到该归档内。显式传入 `--simfile` 的脚本由调用方管理求解器路径，也可指定 `--output`。

```powershell
.\run_configured.ps1
python run_cosim.py --config config.json
python -m unittest discover -s tests
```

默认测试覆盖配置、单位、映射、调度、归档完整性以及模拟的求解器和 CARLA 接口。验证真实 CarSim 求解器时，将两份本机配置放在纯 ASCII 路径的检出目录内，激活 Python 3.7 后执行：

```powershell
$env:CARSIM_INTEGRATION = '1'
python -m unittest discover -s tests
```

这些集成测试覆盖真实 DLL、接口绑定、动力学推进、转向，以及使用模拟 CARLA 的联仿入口。连接真实 CARLA 的检查另见 [Town04 实跑示例](../examples/town04_python/README.md#中文)。[验证范围](../docs/validation.md#中文) · [代码索引](../docs/code-index.md#中文)

[工况选择 GUI](../scenario_selection/README.md#中文)可导出用于配置 CarSim 工况的参考路径。[Town03 动图](../README.zh-CN.md#double-lane-change-demonstration)使用 B-Class Hatchback、CarSim 的 Double Lane Change (Quick Start) 驾驶员、80 km/h 目标车速及 μ = 1，并在演示脚本中对齐 Town03 商业街锚点。配置其他工况时应让道路、起点和航向与所选地图匹配。
