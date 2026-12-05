# EViDS

**面向智能底盘开发的环境–车辆动力学一体化仿真平台**

[English](README.md) · [中文](README.zh-CN.md) · [论文（arXiv）](https://arxiv.org/abs/2611.17660) · [PDF](https://arxiv.org/pdf/2611.17660) · [运行 EViDS](#运行-evids)

<a name="中文"></a>

## 项目简介

智能底盘开发日益需要将环境与感知信息同高保真车辆动力学相结合，以支持利用环境信息的智能底盘控制。现有自动驾驶仿真器和专业车辆动力学工具通常面向不同用途，因此难以在同一仿真平台中集成环境信息、车辆动力学和底盘算法。

EViDS 是面向智能底盘开发的环境–车辆动力学一体化仿真平台，集成了基于 CARLA 的环境与传感器仿真和基于 CarSim 的高保真车辆动力学。基于参考位姿的状态对齐与多速率交互保持空间和时间一致性，基于射线的轮路交互将环境信息反馈给车辆动力学模型。平台还提供工况配置、同步数据采集和算法接口。[查看主页框架图](docs/images/evids-platform-architecture.png)

论文通过环境–动力学交互试验中的 CarSim 对照，以及智能底盘应用，对 EViDS 进行了评估。结果表明，EViDS 能保持车辆动力学特性，可靠地反馈环境信息，并支持智能底盘控制的在线闭环运行，为智能底盘开发和验证提供统一的仿真基础。[论文（arXiv）](https://arxiv.org/abs/2611.17660)

![EViDS 总体架构图](docs/images/evids-platform-architecture.png)

*EViDS 的 MATLAB/Simulink 架构（[论文图 1][paper-architecture-figure]）。*

<a name="double-lane-change-demonstration"></a>

下方两段动图使用相同的驾驶员模型和双移线路面设置。第一段展示 EViDS 联仿中 CARLA 场景与 CarSim 前轮轮胎力，第二段展示相同工况的独立 CarSim 运行画面。
<p align="center">
  <img src="docs/images/evids-town03-video-plot.gif" alt="EViDS 在 CARLA Town03 的双移线与同步前轮轮胎力">
  <br><em>EViDS 在 CARLA Town03 的联合仿真</em>
</p>

<p align="center">
  <img src="docs/images/carsim-standalone-video-plot.gif" alt="独立 CarSim 双移线及原生 Video + Plot">
  <br><em>独立 CarSim 原生 Video + Plot</em>
</p>

论文另以施加等效道路输入的独立 CarSim 仿真作对照，在选定低附着和局部高程变化工况下验证车辆动力学响应的一致性。[论文第 4.1 节][paper-validation]

## 三个跨平台交互机制

图 1 展示了论文中的 MATLAB/Simulink 实现。以下三个机制负责 CarSim 与 CARLA 之间的车辆状态交换和轮路反馈，两种联仿方案各有对应代码。[论文第 2.2 节][paper-workflow]

- **基于参考位姿的状态对齐** · [论文第 2.2.1 节][paper-alignment]\
  以初始位姿为参考，将车身位姿和四轮接地点从 CarSim 映射到 CARLA。[Simulink `Coordinate conversion`](EVIDS_core.slx) · [Python `CarSimToCarlaMapper`](python_cosim/coordinate_mapping.py#L8)
- **多速率数据交互** · [论文第 2.2.2 节][paper-multirate]\
  分别调度 CARLA 场景和传感器更新，以及四轮的轮路查询。[MATLAB `stepImpl`](EVIDSClosedLoopSensorsV2.m#L353-L385) · [Python `MultiRateSchedule`](python_cosim/multirate.py)
- **基于射线的轮路交互** · [论文第 2.2.3 节][paper-raycast]\
  在四轮接地点向下发射射线，将局部路面高度和附着系数反馈给 CarSim。[MATLAB 四轮射线查询](EVIDSClosedLoopSensorsV2.m#L464-L491) · [Python `sample_surface`](python_cosim/carla_bridge.py#L358)

## 工况配置与参考路径

工况选择界面可按 CARLA 地图、场景和工况筛选参考路径，预览轨迹及起终点，并导出 CSV 或 MAT 文件用于配置 CarSim 工况。下方示例采用 `Town03 → Mixed urban route → Curve following | 1`。[工况选择指南](scenario_selection/README.md#中文) · [论文第 3.1 节][paper-scenarios]

<p align="center">
  <img src="docs/images/evids-scenario-selection.png" width="900" alt="EViDS 工况界面及 Town03 弯道跟随参考轨迹与起终点">
  <br><em>所选工况与参考轨迹</em>
</p>

<p align="center">
  <img src="docs/images/evids-scenario-selection.gif" width="900" alt="EViDS 选择 Town03 地图、场景和工况并生成轨迹的流程">
  <br><em>选择地图、场景和工况，并生成完整轨迹</em>
</p>

## 运行 EViDS

两条路线均使用 64 位 Windows、CARLA 0.9.11、64 位 Python 3.7 和已授权的 CarSim 2019 系列。Simulink 路线使用 MATLAB/Simulink R2021b。请在本机准备仿真软件和匹配的 CARLA 客户端。

| 路线 | 启动入口 | 详细说明 |
| --- | --- | --- |
| MATLAB/Simulink | 在 CarSim 中选 **Send to Simulink**，再运行随附模型 | [运行与配置](README_运行步骤.md#中文) · [12 输入和 14 输出](docs/CarSim接口.md#中文) |
| Python | 在 CarSim 中执行 **Run Math**，再用本机 JSON 配置执行 Python 入口 | [运行与输出](python_cosim/README.md#中文) · [Town04 示例](examples/town04_python/README.md#中文) |

[双路线对照](docs/workflows.md#中文) · [代码索引](docs/code-index.md#中文)

## 验证范围

主页的 Town03 动图展示双移线。Python 首次运行示例采用 Town04 普通路面，持续 6 秒。各路线的环境、实跑证据和自动测试范围见[验证记录](docs/validation.md#中文)及 [Town04 示例](examples/town04_python/README.md#中文)。

## 论文与引用

如果您在研究中使用 EViDS，请引用《EViDS：面向智能底盘开发的环境–车辆动力学一体化仿真平台》。[预印本](https://arxiv.org/abs/2611.17660) · [BibTeX](README.md#paper-and-citation) · [引用元数据](CITATION.cff)

## 许可与帮助

仓库许可证尚待项目负责人确定。正式条款及其适用范围确定后，将在仓库根目录添加 LICENSE 文件，并同步更新本节。第三方软件和素材仍适用各自的许可条款。

遇到配置或复现问题，可在 Issues 中注明所用路线、软件版本和相关诊断信息。[GitHub Issues](https://github.com/YimingZhou-tj/EViDS/issues) · [变更日志](CHANGELOG.md)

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
