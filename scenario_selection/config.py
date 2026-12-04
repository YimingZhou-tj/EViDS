# config.py
"""配置管理模块"""
import os
import sys
from pathlib import Path

class Config:
    """系统配置"""


    CARLA_ROOT = os.environ.get("CARLA_ROOT")

    # CARLA 连接参数
    CARLA_HOST = os.environ.get("CARLA_HOST", "localhost")
    CARLA_PORT = int(os.environ.get("CARLA_PORT", "2000"))
    CARLA_TIMEOUT = 30.0

    # 可用地图列表
    AVAILABLE_MAPS = ['Town01', 'Town02', 'Town03', 'Town04', 'Town05']

    # GUI 参数
    WINDOW_WIDTH = 1600
    WINDOW_HEIGHT = 900
    CONTROL_PANEL_WIDTH = 300

    # 默认规划参数
    DEFAULT_SPEED = 30.0  # km/h
    MIN_SPEED = 10
    MAX_SPEED = 120

    # 地图显示参数
    MAP_SCATTER_SIZE = 1
    MAP_ALPHA = 0.3
    START_POINT_SIZE = 15
    WAYPOINT_SIZE = 12
    END_POINT_SIZE = 15
    TRAJECTORY_WIDTH = 2

    @staticmethod
    def configure_carla_imports():
        """Use the client and Python API from the user's CARLA installation."""
        if not Config.CARLA_ROOT:
            return
        api = Path(Config.CARLA_ROOT).expanduser() / "PythonAPI" / "carla"
        if not api.is_dir():
            raise RuntimeError("Set CARLA_ROOT to the CARLA folder containing PythonAPI.")
        version = "{}.{}".format(*sys.version_info[:2])
        egg = api / "dist" / f"carla-0.9.11-py{version}-win-amd64.egg"
        for path in (api, egg):
            if path.exists() and str(path) not in sys.path:
                sys.path.append(str(path))

    @staticmethod
    def get_script_dir():
        """获取当前脚本目录"""
        return os.path.dirname(os.path.abspath(__file__))
