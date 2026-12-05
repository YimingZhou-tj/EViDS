# Verification scope / 验证范围

[English](#english) · [中文](#中文) · [Home](../README.md) · [中文主页](../README.zh-CN.md)

## English

| Function | Workflow | Automated coverage | Real-environment evidence |
| --- | --- | --- | --- |
| Local configuration, load and run callbacks, SIMFILE selection | MATLAB/Simulink | R2021b batch checks for a missing file, missing fields, invalid values and location-independent loading | R2021b loaded the model from a different current directory and completed run initialization using the selected SIMFILE. |
| Vehicle and wheel mapping, adaptive ray scheduling, 12/14 interface | MATLAB/Simulink | Runtime code and model interface carried over from the reviewed revision | Platform demonstrations and comparison cases are described in the [paper](https://arxiv.org/html/2611.17660v1#S4.SS1). |
| Configuration, coordinate mapping, multirate exchange, solver timing and independent archives | Python | Standard `unittest` suite with simulated interfaces, including early stops, partial batches, source integrity and publication backups | [Town04 ordinary-road run](../examples/town04_python/verification.json), 6 s with Python 3.7.16, CARLA 0.9.11 and CarSim 2019.1. |
| Native DLL, signal binding, steering and recorded states | Python | Four opt-in integration tests with the installed CarSim solver, one of which uses the full runner with simulated CARLA | All four tests passed on CarSim 2019.1. |
| Optional CARLA sensor capture and alternative road conditions | Python | Sensor frame telemetry and ray feedback are covered with simulated interfaces | Covered by code and targeted tests. The live Town04 case used ordinary roads with sensors off. |
| GUI map and reference-path selection | Python GUI | Interface assets and implementation retained from the reviewed revision | The [existing GUI demonstration](../README.md#scenario-selection-and-reference-paths) shows Town03 curve following. |

The Simulink short-run attempt reached model initialization and timed out on a CARLA RPC during block setup. Subsequent CARLA readiness probes also timed out. Full Simulink co-simulation has not been validated for this revision. By the project maintainer's decision, additional full-run validation is outside the scope of this update and is not a prerequisite for this merge.

The pre-change Python 3.7 suite executed 55 tests with 51 passes, 0 failures and 4 skips. The revised default suite executed 63 tests with 59 passes, 0 failures and the same 4 skips. With the licensed solver and both configurations, all 63 passed with 0 skips. The [Actions workflow](../.github/workflows/python-tests.yml) runs the default suite on the Windows 2022 runner with Python 3.7.9 x64. GitHub Actions results are reported on the corresponding run.

## 中文

| 功能 | 路线 | 自动验证 | 真实环境证据 |
| --- | --- | --- | --- |
| 本机配置、load/run 回调、保留 SIMFILE | MATLAB/Simulink | R2021b 批处理覆盖缺文件、缺字段、无效字段及不同工作目录 | 在 R2021b 从不同工作目录加载模型，并使用所选 SIMFILE 完成运行初始化。 |
| 车身及四轮映射、自适应射线、12/14 接口 | MATLAB/Simulink | 本轮沿用审阅提交的运行代码与模型接口 | [论文](https://arxiv.org/html/2611.17660v1#S4.SS1)列出平台演示和一致性对照工况。 |
| 配置、坐标映射、多速率交互、求解器计时和独立归档 | Python | 默认 `unittest` 使用模拟接口，覆盖提前停止、部分积分、原始工况完整性和回写备份 | [Town04 普通路面](../examples/town04_python/verification.json)用 Python 3.7.16、CARLA 0.9.11 和 CarSim 2019.1 实跑 6 s。 |
| 原生 DLL、信号绑定、转向和状态记录 | Python | 4 项真实 CarSim 求解器测试，其中一项使用完整运行器和模拟 CARLA | CarSim 2019.1 下 4 项均通过。 |
| 可选 CARLA 传感器与其他路面模式 | Python | 模拟接口覆盖传感器帧记录及轮路反馈 | Town04 实跑为普通路面，关闭传感器。其他模式见对应代码和专项测试。 |
| 工况界面、地图与路径选择 | Python GUI | GUI 代码和输入资产沿用审阅提交 | [现有 GUI 演示](../README.zh-CN.md#工况配置与参考路径)展示 Town03 弯道跟随。 |

Simulink 短时测试完成模型初始化后，在 System 模块设置阶段遇到 CARLA RPC 超时，后续 CARLA 就绪检查也超时。本版本尚未完成完整 Simulink 联仿验证。根据项目负责人的决定，本轮不再追加该验证，也不将其作为本次合并的前置条件。

修改前 Python 3.7 默认套件共 55 项，51 项通过、0 项失败、4 项跳过。修改后默认套件共 63 项，59 项通过、0 项失败，同样跳过 4 项。配置真实求解器和两份本机配置后，63 项全部通过，0 项跳过。[Actions 工作流](../.github/workflows/python-tests.yml)在 Windows 2022 运行器上用 64 位 Python 3.7.9 执行默认套件，云端结果以对应的工作流运行记录为准。
