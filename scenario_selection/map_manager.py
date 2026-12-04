# map_manager.py
"""地图数据管理模块"""
import os
import numpy as np
from scipy.io import loadmat, savemat
from config import Config

class MapManager:
    """地图数据管理器"""

    def __init__(self):
        self.map_data = None
        self.current_file = None

    def auto_load_mat(self, map_name):
        """
        自动加载对应的MAT文件

        Args:
            map_name: CARLA地图名称

        Returns:
            tuple: (success: bool, message: str)
        """
        self.map_data = None
        self.current_file = None
        mat_filename = f"{map_name}_carsim_map.mat"
        mat_filepath = os.path.join(Config.get_script_dir(), "maps", mat_filename)

        print(f"\n尝试自动加载MAT文件: {mat_filepath}")

        if os.path.exists(mat_filepath):
            try:
                data = loadmat(mat_filepath)
                self.map_data = data['map_data']
                self.current_file = mat_filename

                print(f"✓ 成功加载MAT文件: {mat_filename}\n")
                return True, f"已加载: {mat_filename}"

            except Exception as e:
                print(f"✗ MAT文件加载失败: {e}\n")
                return False, f"MAT文件加载失败"
        else:
            print(f"✗ 未找到MAT文件: {mat_filepath}\n")
            return False, f"未找到: {mat_filename}"

    def load_mat_file(self, filepath):
        """
        加载指定的MAT文件

        Args:
            filepath: MAT文件路径

        Returns:
            bool: 是否成功
        """
        try:
            data = loadmat(filepath)
            self.map_data = data['map_data']
            self.current_file = os.path.basename(filepath)
            return True
        except Exception as e:
            print(f"加载MAT文件失败: {e}")
            return False

    def is_loaded(self):
        """检查是否已加载地图数据"""
        return self.map_data is not None

    def get_map_data(self):
        """获取地图数据"""
        return self.map_data

    def get_bounds(self):
        """
        获取地图边界

        Returns:
            tuple: (x_min, x_max, y_min, y_max)
        """
        if not self.is_loaded():
            return None

        x = self.map_data[:, 0]
        y = self.map_data[:, 1]

        return x.min(), x.max(), y.min(), y.max()
