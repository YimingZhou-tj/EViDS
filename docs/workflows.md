# Choose a co-simulation workflow / 选择联仿路线

[English](#english) · [中文](#中文) · [Home](../README.md) · [中文主页](../README.zh-CN.md)

## English

Both workflows use Windows x64, CARLA 0.9.11 with its Python 3.7 x64 client, and a licensed CarSim 2019-series installation. The supplied Simulink model uses MATLAB/Simulink R2021b.

| Setting | MATLAB/Simulink | Python |
| --- | --- | --- |
| Entry | CarSim **Send to Simulink**, then run [EVIDS_core.slx](../EVIDS_core.slx) | CarSim **Run Math**, then [run_carla_carsim.py](../python_cosim/run_carla_carsim.py) |
| Controller | Integrate algorithms in the Simulink model and configure controls in the selected CarSim case | CarSim native driver by default. Configure `imports.steering` for a Python steering controller |
| Tire–road feedback | Adaptive. **10 ms** near registered props and during initial road-baseline acquisition, **100 ms** away from props | **1 ms** in the full co-simulation template. Configured with `timing.road_step_s` |
| CARLA world and visual updates | **50 ms** | **50 ms** in the template |
| Sensors | Semantic, depth, stereo RGB and LiDAR disabled in the supplied model | The same sensors and frame saving are disabled in the template |
| Results | Repository `results/<timestamp>/` | Beside the local config, in `outputs/runs/<run_id>/` |
| Evidence | [Simulink setup and validation](validation.md#english) | [Town04 ordinary-road check](../examples/town04_python/README.md#english) |

The periods are simulation-time intervals. The supplied Simulink model uses proximity to choose the ray-query interval. The Python template uses a fixed interval, and its event periods are integer multiples of the measured native CarSim integration step. The 50 ms world and visual update period is independently scheduled in both workflows. See the [Simulink ray-feedback guide](../README_自适应射线.md#english) and the [Python configuration guide](../python_cosim/README.md#english).

## 中文

两条路线均使用 64 位 Windows、CARLA 0.9.11 及匹配的 64 位 Python 3.7 客户端，以及已授权的 CarSim 2019 系列。随附 Simulink 模型使用 MATLAB/Simulink R2021b。

| 项目 | MATLAB/Simulink | Python |
| --- | --- | --- |
| 启动入口 | CarSim 中 **Send to Simulink**，再运行 [EVIDS_core.slx](../EVIDS_core.slx) | CarSim 中 **Run Math**，再执行 [run_carla_carsim.py](../python_cosim/run_carla_carsim.py) |
| 控制器接入 | 在 Simulink 模型中接入算法，并在所选 CarSim 工况中配置控制项 | 默认使用 CarSim 原生驾驶员，可通过 `imports.steering` 接入 Python 转向控制器 |
| 轮路反馈 | 自适应。接近已登记道具或初始路面基准尚未建立时为 **10 ms**，远离时为 **100 ms** | 联仿模板为 **1 ms**，由 `timing.road_step_s` 配置 |
| CARLA 世界与画面更新 | **50 ms** | 模板为 **50 ms** |
| 传感器 | 随附模型关闭语义、深度、双目 RGB 和激光雷达 | 模板关闭相同传感器及帧保存 |
| 输出 | 仓库中的 `results/<时间戳>/` | 本机配置同级的 `outputs/runs/<run_id>/` |
| 验证证据 | [Simulink 配置和验证范围](validation.md#中文) | [Town04 普通路面示例](../examples/town04_python/README.md#中文) |

表中周期均为仿真时间。Simulink 按车辆与道具的距离选择射线周期。Python 模板采用固定反馈周期，各事件周期为实测 CarSim 原生步长的整数倍。两条路线的 50 ms 世界和画面更新均独立调度。[Simulink 射线反馈](../README_自适应射线.md#中文) · [Python 配置说明](../python_cosim/README.md#中文)
