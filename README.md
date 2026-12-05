# EViDS

**Environment–Vehicle Dynamics Integrated Simulation Platform for Intelligent Chassis Development**

[English](README.md) · [中文](README.zh-CN.md) · [Paper (arXiv)](https://arxiv.org/abs/2611.17660) · [PDF](https://arxiv.org/pdf/2611.17660) · [Run EViDS](#run-evids)

<a name="english"></a>

## Overview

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

## Three cross-platform interaction mechanisms

The three mechanisms govern vehicle-state exchange and road feedback along the signal paths in Figure 1. The figure shows the MATLAB/Simulink implementation described in the paper. [Paper § 2.2][paper-workflow]

- **Reference-pose alignment** · [Paper § 2.2.1][paper-alignment]\
  Maps the vehicle pose and four wheel contact points from CarSim to CARLA using the initial pose as the reference. [Simulink `Coordinate conversion`](EVIDS_core.slx) · [Python `CarSimToCarlaMapper`](python_cosim/coordinate_mapping.py#L8)
- **Multi-rate data interaction** · [Paper § 2.2.2][paper-multirate]\
  Schedules CARLA scene and sensor updates separately from tire–road queries. [MATLAB `stepImpl`](EVIDSClosedLoopSensorsV2.m#L353-L385) · [Python `MultiRateSchedule`](python_cosim/multirate.py)
- **Ray-based tire–road interaction** · [Paper § 2.2.3][paper-raycast]\
  Uses downward rays at the four tire contact points to estimate local road height and friction for CarSim. [MATLAB four-wheel ray queries](EVIDSClosedLoopSensorsV2.m#L464-L491) · [Python `sample_surface`](python_cosim/carla_bridge.py#L358)

## Scenario selection and reference paths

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

## Run EViDS

Both workflows use Windows x64, CARLA 0.9.11, Python 3.7 x64, and a licensed CarSim 2019-series installation. The Simulink workflow uses MATLAB/Simulink R2021b. Install the simulation tools and matching CARLA client locally.

| Workflow | Entry | Guide |
| --- | --- | --- |
| MATLAB/Simulink | CarSim **Send to Simulink**, then run the supplied model | [Setup and configuration](README_运行步骤.md#english) · [12 imports and 14 exports](docs/CarSim接口.md#english) |
| Python | CarSim **Run Math**, then start the Python runner with a local JSON configuration | [Setup and outputs](python_cosim/README.md#english) · [Town04 example](examples/town04_python/README.md#english) |

[Workflow comparison](docs/workflows.md#english) · [Code index](docs/code-index.md#english)

## Verification

The Town03 clips demonstrate the double lane change. The Python first-run example uses a six-second ordinary-road case in Town04. The verification page lists the environments, case evidence, automated tests and scope for each workflow. [Verification record](docs/validation.md#english) · [Town04 example](examples/town04_python/README.md#english)

## Paper and Citation

If you use EViDS in your research, please cite the following paper.

*EViDS: An Environment–Vehicle Dynamics Integrated Simulation Platform for Intelligent Chassis Development*\
Lu Xiong, Yiming Zhou, Xuge Hu, Yi Zhang, Haoran Lv, and Chen Tang\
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

[Machine-readable citation](CITATION.cff)

## License and help

The repository license has not yet been selected. Once the terms and their scope are confirmed by the project maintainer, a LICENSE file will be added at the repository root and this section will be updated. Third-party software and assets remain subject to their respective license terms.

For setup or reproducibility questions, open an issue with the workflow, software versions and relevant diagnostics. [GitHub Issues](https://github.com/YimingZhou-tj/EViDS/issues) · [Changelog](CHANGELOG.md)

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
