# Scenario Selection / 工况选择

[English](#english) | [中文](#中文) | [Paper § 3.1](https://arxiv.org/html/2611.17660v1#S3.SS1)

## English

Use this GUI to preview and export reference paths in the standard CARLA 0.9.11 maps Town01–Town05. The catalog lists the screened placements available for the chosen map and scene.

### Run

Start CARLA 0.9.11. From the repository root, run these commands in a 64-bit Python 3.7 environment with Tkinter. Replace the example installation path with the folder containing your CARLA `PythonAPI` directory.

```powershell
python -m pip install -r scenario_selection/requirements.txt
$env:CARLA_ROOT = 'C:\path\to\WindowsNoEditor'
python scenario_selection/main_V2_English.py
```

The GUI connects to `localhost:2000` by default. Set `CARLA_HOST` and `CARLA_PORT` for a different endpoint. An installed CARLA 0.9.11 Python client is sufficient for the catalog workflow. For manual point-to-point planning, set `CARLA_ROOT` so the GUI can find CARLA's `agents` and install `networkx==2.6.3` in the same environment.

1. Click **Connect to CARLA**, select **Town03**, and click **Load Selected Map**.
2. Select **Mixed urban route** and `Curve following | 1`.
3. Click **Generate Full Path** to preview the path and its endpoints. **Details** shows the placement parameters and limitations.
4. Click **Save Trajectory** in the control panel to export the path. The panel scrolls on smaller windows.

### Outputs

Each save creates a path bundle under `scenario_assets/exports/<timestamp>_<placement>/`, within this module. The bundle includes the full path in CARLA world coordinates and CarSim local coordinates as CSV and MAT files, plus the two-point pose seed in `pose_seed_only.mat`. The legacy `traj/connect2simulink.mat` stores the two-point seed. Configure the vehicle, driver and road inputs in the chosen simulation case.

### Code map

| File | Role |
| --- | --- |
| [`main_V2_English.py`](main_V2_English.py) | Starts the GUI and connects the map, plotting and export controls. |
| [`scenario_gui.py`](scenario_assets/scenario_gui.py) | Filters scene/maneuver options by map and handles path preview and export. |
| [`scenario_library.py`](scenario_assets/scenario_library.py), [`maneuver_library.py`](scenario_assets/maneuver_library.py) | Load the catalog, validate the map and paths, convert coordinates and write the export bundle. |
| [`scenario_library_data/`](scenario_assets/scenario_library_data/) | Stores the scene and maneuver catalogs and referenced CSV trajectories. |
| [`maps/`](maps/) | Stores MATLAB map previews derived from CARLA 0.9.11 Town01–Town05. |

[Back to the README preview](../README.md#scenario-selection-and-reference-paths)

## 中文

这个界面用于在 CARLA 0.9.11 的 Town01–Town05 标准地图中筛选、预览并导出参考路径。下拉框会显示当前地图和场景下已经筛选的工况位置。

### 运行

先启动 CARLA 0.9.11。在 Windows 的 64 位 Python 3.7 环境中运行下列命令。该环境需要 Tkinter。将示例路径换成含 `PythonAPI` 的 CARLA 安装目录。

```powershell
python -m pip install -r scenario_selection/requirements.txt
$env:CARLA_ROOT = 'C:\path\to\WindowsNoEditor'
python scenario_selection/main_V2_English.py
```

界面默认连接 `localhost:2000`，可以用 `CARLA_HOST` 和 `CARLA_PORT` 指定其他地址。使用工况库时，环境中已安装匹配的 CARLA Python 客户端即可。使用手动选点规划时，还需通过 `CARLA_ROOT` 加载 CARLA 的 `agents`，并安装 `networkx==2.6.3`。

1. 点 **Connect to CARLA**，选择 **Town03**，再点 **Load Selected Map**。
2. 选择 **Mixed urban route** 和 `Curve following | 1`。
3. 点 **Generate Full Path** 查看参考路径及其起终点。**Details** 可查看该位置的参数与适用范围。
4. 在控制面板点 **Save Trajectory** 导出，窗口较小时可向下滚动。

### 导出文件

结果保存在本模块的 `scenario_assets/exports/<时间戳>_<工况位置>/`。路径包包含 CARLA 世界坐标和 CarSim 局部坐标下的完整路径 CSV、MAT 文件，以及单独的两点初始位姿 `pose_seed_only.mat`。兼容接口 `traj/connect2simulink.mat` 保存两点初始位姿。车辆、驾驶员和路面输入在所选仿真工况中配置。

### 代码对应

| 文件 | 用途 |
| --- | --- |
| [`main_V2_English.py`](main_V2_English.py) | 英文 GUI 入口，连接地图、绘图与导出。 |
| [`scenario_gui.py`](scenario_assets/scenario_gui.py) | 按地图筛选场景和工况，管理路径预览及导出。 |
| [`scenario_library.py`](scenario_assets/scenario_library.py)、[`maneuver_library.py`](scenario_assets/maneuver_library.py) | 读取工况库、校验地图与轨迹、转换坐标及保存文件。 |
| [`scenario_library_data/`](scenario_assets/scenario_library_data/) | 场景和工况目录，以及被条目引用的轨迹 CSV。 |
| [`maps/`](maps/) | 从 CARLA 0.9.11 Town01–Town05 生成的 MATLAB 地图预览数据。 |

[返回主页动图](../README.md#scenario-selection-and-reference-paths)
