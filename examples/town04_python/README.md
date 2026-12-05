# Town04 ordinary-road example / Town04 普通路面示例

[English](#english) · [中文](#中文) · [Home](../../README.md) · [中文主页](../../README.zh-CN.md)

## English

This six-second Python check exercises the CARLA–CarSim loop and archived outputs on an ordinary road. It uses Windows x64, Python 3.7, CARLA 0.9.11 with its matching client, and CarSim 2019.1. The [homepage's Town03 clips](../../README.md#double-lane-change-demonstration) illustrate a separate double-lane-change comparison.

### Prepare the CarSim case

1. Start from the CarSim Quick Start Guide Example's **Baseline** run and select **Vehicle: Assembly → B-Class, Hatchback**.
2. Select or recreate the procedure **Path created in UE4 #1** with a native CarSim driver and an 80 km/h target speed. Use 0 s starting time and station 0 m in the forward path direction. Keep the case stop time at 10 s and use a 0.001 s integration step.
3. Use the 3D surface **Road for UE4 #1** and its **Path taken from UE4 Project #1** reference line. The validated line has two points. The table gives metres in CarSim X, Y, Z and stations along the reference line.

   | X | Y | Z | Station |
   | ---: | ---: | ---: | ---: |
   | 8.7000 | 54.1800 | 0.0000 | 0.0000 |
   | 8.7000 | 53.1800 | 0.0000 | 1.0000 |

4. Select **Run Math** to generate the case's `simfile.sim`. The initial solver values observed in the verified run were `Xo = 8.7 m`, `Yo = 54.18 m` and `Yaw = -90°`. The first body height and attitude values are in the [verification summary](verification.json). Keep the CARLA map at `Town04` and the surface at `baseline_no_props` with μ = 1.

### Run and check

From the repository root, copy the [example configuration](full_cosim_config.example.json) to a local file. Fill in your generated case path (`run_source.carsim_simfile`) and installed solver path (`run_source.solver_dll`). Set the CARLA address and port to match your server. Use ASCII paths for the case and local configuration.

```powershell
Copy-Item examples\town04_python\full_cosim_config.example.json examples\town04_python\full_cosim_config.json
cd python_cosim
conda activate carla_env
python verify_environment.py --config ..\examples\town04_python\full_cosim_config.json --check-server
python run_carla_carsim.py --config ..\examples\town04_python\full_cosim_config.json --duration 6
```

Start CARLA before checking the server. Follow the [Python setup guide](../../python_cosim/README.md#english) to create the environment and make the CARLA client available.

A successful replication reports `completed_requested_duration=true`, solver elapsed time near 6 s, 6,000 solver steps and state records, and 120 CARLA frame records at the example periods. The unique run directory contains the native results and the configuration manifest. Check `outputs/full_python/run_summary.json` and the state and frame CSVs in that directory. Sensors are disabled in this example.

### Evidence

The recipe is based on the local CarSim case and solver metadata actually used for the six-second Town04 check. The linked summary captures observed values and a checksum for the runtime parameter copy. Use the installed CarSim datasets to generate your own case files. [Verification summary](verification.json) · [Verification scope](../../docs/validation.md#english)

## 中文

本示例用 Python 路线在 Town04 普通路面跑 6 秒，验证 CARLA–CarSim 闭环及输出归档。验证环境为 64 位 Windows、Python 3.7、CARLA 0.9.11 及同版客户端和 CarSim 2019.1。[主页的 Town03 双移线](../../README.zh-CN.md#double-lane-change-demonstration)是另一项对照演示。

### 准备 CarSim 工况

1. 从 CarSim Quick Start Guide Example 的 **Baseline** 工况开始，选择 **Vehicle: Assembly → B-Class, Hatchback**。
2. 选择或复建 **Path created in UE4 #1** 行驶工况，使用 CarSim 原生驾驶员，目标车速 80 km/h。设起始时间为 0 s，从桩号 0 m 沿参考线正向行驶。工况停止时间为 10 s，原生积分步长为 0.001 s。
3. 选择 **Road for UE4 #1** 三维路面及 **Path taken from UE4 Project #1** 参考线。验证工况的参考线采用以下两点，CarSim 坐标和桩号均为米。

   | X | Y | Z | 桩号 |
   | ---: | ---: | ---: | ---: |
   | 8.7000 | 54.1800 | 0.0000 | 0.0000 |
   | 8.7000 | 53.1800 | 0.0000 | 1.0000 |

4. 点击 **Run Math** 生成 `simfile.sim`。实测求解器初始值为 `Xo = 8.7 m`、`Yo = 54.18 m` 和 `Yaw = -90°`。车体初始高度和其他姿态见[实跑摘要](verification.json)。CARLA 地图选 `Town04`，路面选 `baseline_no_props`，μ 为 1。

### 运行与判据

从仓库根目录复制[配置模板](full_cosim_config.example.json)。填写本机 `run_source.carsim_simfile` 和 `run_source.solver_dll`，将 CARLA 地址和端口设置为本机已启动的服务。工况和本机配置使用纯 ASCII 路径。

```powershell
Copy-Item examples\town04_python\full_cosim_config.example.json examples\town04_python\full_cosim_config.json
cd python_cosim
conda activate carla_env
python verify_environment.py --config ..\examples\town04_python\full_cosim_config.json --check-server
python run_carla_carsim.py --config ..\examples\town04_python\full_cosim_config.json --duration 6
```

检查服务器前先启动 CARLA。环境创建和客户端配置参照 [Python 运行说明](../../python_cosim/README.md#中文)。

按模板周期成功复现时，`completed_requested_duration=true`，实际仿真时间约为 6 s，生成 6,000 个求解器步和状态记录，以及 120 条 CARLA 帧记录。从独立运行目录查看原生结果、本机配置归档及 `outputs/full_python/run_summary.json`，并检查状态和帧 CSV。本例关闭传感器。

### 验证证据

工况配方来自 Town04 实跑使用的本机 CarSim 工况和求解器记录。摘要保存了实际结果、初始位姿及运行参数副本的校验值。使用本机 CarSim 数据集生成自己的工况文件。[实跑摘要](verification.json) · [验证范围](../../docs/validation.md#中文)
