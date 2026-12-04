# gui_components.py
"""GUI组件构建模块"""
import tkinter as tk
from tkinter import ttk
from config import Config

class GUIBuilder:
    """GUI组件构建器"""

    @staticmethod
    def create_carla_group(parent):
        """创建CARLA连接控制组"""
        group = ttk.LabelFrame(parent, text="CARLA连接", padding=10)

        # 连接按钮
        connect_btn = ttk.Button(group, text="连接CARLA")
        connect_btn.pack(fill=tk.X, pady=2)

        # 状态标签
        connection_label = ttk.Label(group, text="状态: 未连接")
        connection_label.pack(pady=2)

        # 地图选择
        map_select_frame = ttk.Frame(group)
        map_select_frame.pack(fill=tk.X, pady=5)

        ttk.Label(map_select_frame, text="选择地图:").pack(side=tk.LEFT, padx=5)

        map_combo = ttk.Combobox(map_select_frame, state="readonly", width=12)
        map_combo['values'] = Config.AVAILABLE_MAPS
        map_combo.current(0)
        map_combo.pack(side=tk.LEFT, padx=5)
        map_combo.config(state=tk.DISABLED)

        # 加载地图按钮
        load_map_btn = ttk.Button(group, text="加载选中地图", state=tk.DISABLED)
        load_map_btn.pack(fill=tk.X, pady=2)

        return {
            'group': group,
            'connect_btn': connect_btn,
            'connection_label': connection_label,
            'map_combo': map_combo,
            'load_map_btn': load_map_btn
        }

    @staticmethod
    def create_map_info_group(parent):
        """创建地图文件信息组"""
        group = ttk.LabelFrame(parent, text="MAT地图文件", padding=10)

        map_label = ttk.Label(group, text="未加载")
        map_label.pack(pady=2)

        return {
            'group': group,
            'map_label': map_label
        }

    @staticmethod
    def create_map_control_group(parent):
        """创建地图控制组"""
        group = ttk.LabelFrame(parent, text="地图控制", padding=10)

        zoom_in_btn = ttk.Button(group, text="🔍+ 放大")
        zoom_in_btn.pack(fill=tk.X, pady=2)

        zoom_out_btn = ttk.Button(group, text="🔍- 缩小")
        zoom_out_btn.pack(fill=tk.X, pady=2)

        reset_view_btn = ttk.Button(group, text="🔄 重置视图")
        reset_view_btn.pack(fill=tk.X, pady=2)

        return {
            'group': group,
            'zoom_in_btn': zoom_in_btn,
            'zoom_out_btn': zoom_out_btn,
            'reset_view_btn': reset_view_btn
        }

    @staticmethod
    def create_selection_group(parent):
        """创建点选择控制组"""
        group = ttk.LabelFrame(parent, text="轨迹点选择", padding=10)

        select_start_btn = ttk.Button(group, text="选择起点", state=tk.DISABLED)
        select_start_btn.pack(fill=tk.X, pady=2)

        select_waypoint_btn = ttk.Button(group, text="添加途径点", state=tk.DISABLED)
        select_waypoint_btn.pack(fill=tk.X, pady=2)

        select_end_btn = ttk.Button(group, text="选择终点", state=tk.DISABLED)
        select_end_btn.pack(fill=tk.X, pady=2)

        clear_btn = ttk.Button(group, text="清除所有点", state=tk.DISABLED)
        clear_btn.pack(fill=tk.X, pady=2)

        return {
            'group': group,
            'select_start_btn': select_start_btn,
            'select_waypoint_btn': select_waypoint_btn,
            'select_end_btn': select_end_btn,
            'clear_btn': clear_btn
        }

    @staticmethod
    def create_parameter_group(parent):
        """创建规划参数组"""
        group = ttk.LabelFrame(parent, text="规划参数", padding=10)

        speed_frame = ttk.Frame(group)
        speed_frame.pack(fill=tk.X, pady=2)
        ttk.Label(speed_frame, text="期望速度:").pack(side=tk.LEFT)

        speed_var = tk.DoubleVar(value=Config.DEFAULT_SPEED)
        speed_spinbox = ttk.Spinbox(speed_frame, from_=Config.MIN_SPEED,
                                    to=Config.MAX_SPEED,
                                    textvariable=speed_var, width=10)
        speed_spinbox.pack(side=tk.LEFT, padx=5)
        ttk.Label(speed_frame, text="km/h").pack(side=tk.LEFT)

        return {
            'group': group,
            'speed_var': speed_var
        }

    @staticmethod
    def create_action_group(parent):
        """创建操作按钮组"""
        group = ttk.LabelFrame(parent, text="操作", padding=10)

        plan_btn = ttk.Button(group, text="生成轨迹", state=tk.DISABLED)
        plan_btn.pack(fill=tk.X, pady=2)

        save_btn = ttk.Button(group, text="保存轨迹", state=tk.DISABLED)
        save_btn.pack(fill=tk.X, pady=2)

        return {
            'group': group,
            'plan_btn': plan_btn,
            'save_btn': save_btn
        }
