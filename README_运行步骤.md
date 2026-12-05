# MATLAB/Simulink Co-Simulation / MATLAB/Simulink 联仿

[English](#english) · [中文](#中文) · [Home](README.md) · [中文主页](README.zh-CN.md)

## English

This guide covers the CarSim S-Function in `EVIDS_core.slx` and its MATLAB callbacks. For the terminal-based solver interface, see the [Python guide](python_cosim/README.md#english).

### Environment and local configuration

Use Windows x64, MATLAB/Simulink R2021b, CarSim 2019.1, CARLA 0.9.11 and 64-bit Python 3.7. Install NumPy 1.21.6 and OpenCV 4.5.5.64 in the Python environment selected for MATLAB. From the repository root:

```powershell
python -m pip install -r requirements.txt
```

In MATLAB, set the current folder to the repository root for the first setup. Copy the [template](evids_local_config.example.m) to the same directory as the initializer and fill in paths for your installation. Use the existing local file if it is already configured.

```matlab
copyfile('evids_local_config.example.m', 'evids_local_config.m')
```

| Field in `evids_local_config.m` | Value |
| --- | --- |
| `env.PythonExe` | Full path to the Python 3.7 x64 executable. |
| `env.CarlaEgg` | Matching CARLA 0.9.11 client egg. Leave empty when the client is installed in that environment. |
| `env.CarlaExe` | Full path to `CarlaUE4.exe` for automatic startup. |
| `env.CarSimSolvers` | Folder containing `Solver_SF.slx` or `Solver_SF.mdl`. |
| `env.CarlaHost`, `env.CarlaPort` | CARLA address and port, defaulting to `localhost:2000`. |
| `env.AutoStartCarla` | Use `true` to start local CARLA when necessary and `false` for an already running server. |
| `env.StopTime` | Simulation duration in seconds, default 5. |

Use MATLAB single-quoted strings for paths. If you previously filled these fields in the initializer, transfer your local values to the template copy. The model finds the local configuration beside the initializer. The load callback sets up the Python client. The run callback handles optional CARLA startup and prepares the results directory.

### Run the model

1. In CarSim, select the vehicle, road and driving procedure. Configure all 12 imports in **Replace** mode and the 14 exports in the documented order and units. [CarSim channel lists](docs/CarSim接口.md#english)
2. Set the associated Simulink model to `EVIDS_core.slx` and click **Send to Simulink**. Keep the generated `simfile.sim` and its parameter files accessible. The initializer uses the model's selected SIMFILE.
3. Start CARLA yourself if `env.AutoStartCarla=false`. Use a CARLA map, CarSim initial pose/trajectory and props that correspond to the same scenario. The supplied prop definitions use Town04. [Prop and ray settings](README_自适应射线.md#english)
4. Run the model in Simulink. Look for the displayed result directory under `results/<timestamp>/`. Outputs include MAT data, wheel-feedback CSV and PNG, numeric summaries, vehicle-spawn diagnostics, and registered prop geometry.

The model schedules CARLA world, visual and optional sensor updates every 50 ms. It samples wheel rays every 10 ms near props and while initializing the road baseline, or every 100 ms away from props. See the [ray guide](README_自适应射线.md#english) for the range and thresholds. [Validation status](docs/validation.md#english)

## 中文

本页用于 `EVIDS_core.slx` 的 CarSim S-Function 联仿与 MATLAB 回调。从终端直接调度求解器时，见 [Python 说明](python_cosim/README.md#中文)。

### 环境与本机配置

使用 64 位 Windows、MATLAB/Simulink R2021b、CarSim 2019.1、CARLA 0.9.11 和 64 位 Python 3.7。为 MATLAB 所选的 Python 环境安装 NumPy 1.21.6 和 OpenCV 4.5.5.64。在仓库根目录执行以下命令。

```powershell
python -m pip install -r requirements.txt
```

首次配置时，将 MATLAB 当前文件夹设为仓库根目录。将[模板](evids_local_config.example.m)复制到初始化脚本所在的目录并填写本机路径。已有配置可直接使用。

```matlab
copyfile('evids_local_config.example.m', 'evids_local_config.m')
```

| `evids_local_config.m` 字段 | 填写内容 |
| --- | --- |
| `env.PythonExe` | 64 位 Python 3.7 可执行文件的完整路径。 |
| `env.CarlaEgg` | 匹配的 CARLA 0.9.11 客户端 egg，环境中已安装客户端时可留空。 |
| `env.CarlaExe` | 自动启动时使用的 `CarlaUE4.exe` 的完整路径。 |
| `env.CarSimSolvers` | 包含 `Solver_SF.slx` 或 `Solver_SF.mdl` 的目录。 |
| `env.CarlaHost`、`env.CarlaPort` | CARLA 地址和端口，默认为 `localhost:2000`。 |
| `env.AutoStartCarla` | `true` 允许按需启动本机 CARLA，`false` 用于已启动的服务。 |
| `env.StopTime` | 仿真时长，单位秒，默认 5。 |

路径使用 MATLAB 单引号字符串。此前在初始化脚本中填写过安装路径的使用者可将已有值迁移到本机配置。模型从初始化脚本所在目录读取配置。load 回调设置 Python 客户端，run 回调按需启动 CARLA 并准备结果目录。

### 运行模型

1. 在 CarSim 中选定车辆、道路和行驶工况，按规定的通道顺序和单位配置 12 个 **Replace** 模式 Import 及 14 个 Export。[完整通道列表](docs/CarSim接口.md#中文)
2. 将关联的 Simulink 模型设为 `EVIDS_core.slx`，点击 **Send to Simulink**。保持生成的 `simfile.sim` 及参数文件可访问。初始化使用模型选定的 SIMFILE。
3. 将 `env.AutoStartCarla` 设为 `false` 时提前启动 CARLA。CarSim 初始位姿、轨迹、CARLA 地图和道具需匹配。随附的道具定义采用 Town04。[道具与射线设置](README_自适应射线.md#中文)
4. 在 Simulink 中点击 **Run**。在终端提示的 `results/<时间戳>/` 目录查看 MAT 数据、四轮反馈 CSV 和 PNG、数值汇总、车辆生成诊断及登记道具几何。

CARLA 世界、画面和可选传感器每 50 ms 更新。接近道具或正在建立初始路面基准时每 10 ms 查询轮下射线，远离时每 100 ms 查询。范围和阈值见[射线反馈说明](README_自适应射线.md#中文)。[验证状态](docs/validation.md#中文)
