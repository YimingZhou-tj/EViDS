# main.py
"""主程序入口"""
import re
import tkinter as tk
from tkinter import ttk, filedialog, messagebox
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk
import matplotlib.pyplot as plt
import math
import numpy as np
from scipy.io import savemat
import threading
from scenario_assets.scenario_library import load_database
from scenario_assets.scenario_gui import ScenarioGuiMixin
from config import Config
from carla_connection import CarlaConnectionManager
from map_manager import MapManager
from trajectory_visualizer import TrajectoryVisualizer
from gui_components import GUIBuilder



class TrajectoryPlannerGUI(ScenarioGuiMixin):
    """轨迹规划GUI主窗口"""

    def __init__(self, root):
        self.root = root
        self.root.title('CARLA Trajectory Planning System')
        self.root.geometry(f'{Config.WINDOW_WIDTH}x{Config.WINDOW_HEIGHT}')
        self.root.minsize(1100, 720)
        self.init_styles()

        # 核心管理器
        self.carla_mgr = CarlaConnectionManager()
        self.map_mgr = MapManager()
        self.planner = None

        # 轨迹数据
        self.start_point = None
        self.waypoints = []
        self.end_point = None
        self.planned_trajectory = None
        self.selection_mode = None

        #  新增：预设标准工况库 (填入你雷达踩好的点)
        self.export_data = None
        self.scenario_database = load_database()

        # 初始化UI
        self.init_ui()

    def init_styles(self):
        """Configure a clean, consistent visual style without changing the layout."""
        style = ttk.Style(self.root)
        if 'clam' in style.theme_names():
            style.theme_use('clam')
        self.root.configure(background='#eef2f6')
        style.configure('.', font=('Segoe UI', 10))
        style.configure('TFrame', background='#eef2f6')
        style.configure('TLabelframe', background='#eef2f6', padding=8)
        style.configure('TLabelframe.Label', background='#eef2f6', foreground='#17324d', font=('Segoe UI Semibold', 10))
        style.configure('TLabel', background='#eef2f6', foreground='#243746')
        style.configure('TButton', padding=(8, 6))
        style.configure('TCombobox', padding=4)

    def init_ui(self):
        """初始化UI"""
        # 主框架
        main_frame = ttk.Frame(self.root)
        main_frame.pack(fill=tk.BOTH, expand=True)

        # 左侧：地图画布
        self.init_canvas(main_frame)

        # 右侧：控制面板
        self.init_control_panel(main_frame)

        # 状态栏
        self.status_label = ttk.Label(self.root, text="Ready", relief=tk.SUNKEN, anchor=tk.W, padding=(10, 5))
        self.status_label.pack(side=tk.BOTTOM, fill=tk.X)

    def init_canvas(self, parent):
        """初始化画布"""
        left_frame = ttk.Frame(parent)
        left_frame.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        # 创建matplotlib图形
        self.fig, self.ax = plt.subplots(figsize=(12, 10))
        self.fig.patch.set_facecolor('#f7f9fb')
        self.ax.set_facecolor('#ffffff')
        self.visualizer = TrajectoryVisualizer(self.fig, self.ax)

        self.canvas = FigureCanvasTkAgg(self.fig, master=left_frame)
        self.canvas.draw()
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)

        # 添加工具栏
        self.toolbar = NavigationToolbar2Tk(self.canvas, left_frame)
        self.toolbar.update()

        # 绑定鼠标事件
        self.canvas.mpl_connect('button_press_event', self.on_mouse_press)
        self.canvas.mpl_connect('button_release_event', self.on_mouse_release)
        self.canvas.mpl_connect('motion_notify_event', self.on_mouse_move)

        # 平移相关变量
        self.pan_start = None
        self.is_panning = False


    def init_control_panel(self, parent):
        """初始化控制面板"""
        right_frame = self.create_scrollable_control_panel(parent, Config.CONTROL_PANEL_WIDTH)

        # 1. CARLA连接组
        carla_widgets = GUIBuilder.create_carla_group(right_frame)
        carla_widgets['group'].pack(fill=tk.X, pady=5)
        self.connect_btn = carla_widgets['connect_btn']
        self.connection_label = carla_widgets['connection_label']
        self.map_combo = carla_widgets['map_combo']
        self.load_map_btn = carla_widgets['load_map_btn']

        self.connect_btn.config(command=self.connect_carla)
        self.load_map_btn.config(command=self.load_carla_map)

        # 2. 地图文件信息组
        map_info_widgets = GUIBuilder.create_map_info_group(right_frame)
        map_info_widgets['group'].pack(fill=tk.X, pady=5)
        self.map_label = map_info_widgets['map_label']

        # 3.5 新增：标准工况选择组
        self.init_scenario_panel(right_frame)

        # 4. 点选择组
        selection_widgets = GUIBuilder.create_selection_group(right_frame)

        # 3. 地图控制组
        map_ctrl_widgets = GUIBuilder.create_map_control_group(right_frame)
        map_ctrl_widgets['group'].pack(fill=tk.X, pady=5)
        map_ctrl_widgets['zoom_in_btn'].config(command=self.zoom_in)
        map_ctrl_widgets['zoom_out_btn'].config(command=self.zoom_out)
        map_ctrl_widgets['reset_view_btn'].config(command=self.reset_view)

        # 4. 点选择组
        selection_widgets = GUIBuilder.create_selection_group(right_frame)
        selection_widgets['group'].pack(fill=tk.X, pady=5)
        self.select_start_btn = selection_widgets['select_start_btn']
        self.select_waypoint_btn = selection_widgets['select_waypoint_btn']
        self.select_end_btn = selection_widgets['select_end_btn']
        self.clear_btn = selection_widgets['clear_btn']

        self.select_start_btn.config(command=lambda: self.set_selection_mode('start'))
        self.select_waypoint_btn.config(command=lambda: self.set_selection_mode('waypoint'))
        self.select_end_btn.config(command=lambda: self.set_selection_mode('end'))
        self.clear_btn.config(command=self.clear_selection)

        # 5. 规划参数组
        param_widgets = GUIBuilder.create_parameter_group(right_frame)
        param_widgets['group'].pack(fill=tk.X, pady=5)
        self.speed_var = param_widgets['speed_var']

        # 6. 操作按钮组
        action_widgets = GUIBuilder.create_action_group(right_frame)
        action_widgets['group'].pack(fill=tk.X, pady=5)
        self.plan_btn = action_widgets['plan_btn']
        self.save_btn = action_widgets['save_btn']

        self.plan_btn.config(command=self.plan_trajectory)
        self.save_btn.config(command=self.save_trajectory)
        self.apply_english_widget_text(right_frame)

    def apply_english_widget_text(self, widget):
        """Translate text supplied by the existing GUIBuilder widgets."""
        translations = {
            'CARLA连接': 'CARLA Connection',
            '连接CARLA': 'Connect to CARLA',
            '状态: 未连接': 'Status: Disconnected',
            '选择地图:': 'Map:',
            '加载选中地图': 'Load Selected Map',
            'MAT地图文件': 'MAT Map File',
            '未加载': 'Not loaded',
            '地图控制': 'Map Controls',
            '🔍+ 放大': '🔍+ Zoom In',
            '🔍- 缩小': '🔍- Zoom Out',
            '🔄 重置视图': '🔄 Reset View',
            '轨迹点选择': 'Trajectory Point Selection',
            '选择起点': 'Select Start Point',
            '添加途径点': 'Add Waypoint',
            '选择终点': 'Select End Point',
            '清除所有点': 'Clear All Points',
            '规划参数': 'Planning Parameters',
            '期望速度:': 'Target Speed:',
            '操作': 'Actions',
            '生成轨迹': 'Plan Trajectory',
            '保存轨迹': 'Save Trajectory'
        }
        try:
            current_text = widget.cget('text')
            if current_text in translations:
                widget.configure(text=translations[current_text])
        except tk.TclError:
            pass
        for child in widget.winfo_children():
            self.apply_english_widget_text(child)

    @staticmethod
    def english_ui_message(message, fallback="Operation failed. See the console for details."):
        """Keep messages shown in the GUI in English, including messages from helper modules."""
        text = str(message)
        replacements = {
            '已加载:': 'Loaded:',
            'MAT文件加载失败': 'Failed to load the MAT file.',
            '未找到:': 'Not found:',
            '请先连接CARLA': 'Please connect to CARLA first.',
            '路径规划失败：无法找到有效路径': 'Trajectory planning failed: no valid route could be found.'
        }
        for source, target in replacements.items():
            text = text.replace(source, target)
        return fallback if re.search(r'[\u4e00-\u9fff]', text) else text

    # ========== CARLA 连接相关 ==========

    def connect_carla(self):
        """连接CARLA"""
        self.status_label.config(text="Connecting to CARLA...")
        self.connect_btn.config(state=tk.DISABLED)

        def connect_thread():
            success, message = self.carla_mgr.connect()
            self.root.after(0, lambda: self.on_carla_connected(success, message))

        threading.Thread(target=connect_thread, daemon=True).start()

    def on_carla_connected(self, success, message):
        """CARLA连接回调"""
        if success:
            ui_message = self.english_ui_message(message, "Connected")
            self.connection_label.config(text=f"Connected: {ui_message}")
            self.status_label.config(text=f"CARLA connected: {ui_message}")

            # 启用地图选择
            self.map_combo.config(state="readonly")
            self.load_map_btn.config(state=tk.NORMAL)

            self.map_combo.set(message)
            self.planner = None

            # 自动加载MAT文件
            self.auto_load_mat_file(message)
        else:
            ui_message = self.english_ui_message(message)
            self.connection_label.config(text="Connection failed")
            self.status_label.config(text=f"Connection failed: {ui_message}")
            self.connect_btn.config(state=tk.NORMAL)
            messagebox.showerror("Error", f"Failed to connect to CARLA:\n{ui_message}")

    def load_carla_map(self):
        """加载选中的CARLA地图"""
        if not self.carla_mgr.is_connected():
            messagebox.showwarning("Warning", "Please connect to CARLA first.")
            return

        selected_map = self.map_combo.get()
        self.status_label.config(text=f"Loading map {selected_map}...")
        self.load_map_btn.config(state=tk.DISABLED)

        def load_map_thread():
            success, message = self.carla_mgr.load_map(selected_map)
            self.root.after(0, lambda: self.on_map_loaded(success, message))

        threading.Thread(target=load_map_thread, daemon=True).start()

    def on_map_loaded(self, success, message):
        """地图加载回调"""
        self.load_map_btn.config(state=tk.NORMAL)

        if success:
            ui_message = self.english_ui_message(message, "Map loaded")
            self.connection_label.config(text=f"Current map: {ui_message}")
            self.status_label.config(text=f"Map switched to: {ui_message}")

            self.planner = None

            # 清除之前的选择
            self.clear_selection()

            # 清空画布
            self.ax.clear()
            self.canvas.draw()

            # 自动加载新地图的MAT文件
            self.auto_load_mat_file(message)

            messagebox.showinfo("Success", f"Map switched to: {ui_message}")
        else:
            ui_message = self.english_ui_message(message)
            self.status_label.config(text=f"Failed to load map: {ui_message}")
            messagebox.showerror("Error", f"Failed to load map:\n{ui_message}")

    def auto_load_mat_file(self, map_name):
        """自动加载MAT文件"""
        success, message = self.map_mgr.auto_load_mat(map_name)

        if success:
            self.map_label.config(text=self.english_ui_message(message, "Map data loaded"))
            self.status_label.config(text="Map data loaded successfully")

            # 绘制地图
            self.refresh_plot()

            # 启用选择按钮
            self.enable_selection_buttons()
            self.refresh_scenario_scenes(map_name)
        else:
            self.map_label.config(text=self.english_ui_message(message))
            self.invalidate_scenario_export()
            self.scenario_choices = []
            self.scenario_combo["values"] = ()
            self.scenario_combo.set("Load a supported map first")
            self.gen_scenario_btn.config(state=tk.DISABLED)

    # ========== 地图操作相关 ==========

    def refresh_plot(self):
        """刷新地图显示"""
        self.visualizer.plot_map(
            self.map_mgr.get_map_data(),
            self.start_point,
            self.waypoints,
            self.end_point,
            self.planned_trajectory
        )
        plot_labels = {
            '起点': 'Start Point',
            '途径点': 'Waypoint',
            '终点': 'End Point',
            '规划轨迹': 'Planned Trajectory'
        }
        handles, labels = self.ax.get_legend_handles_labels()
        for handle in handles:
            handle.set_label(plot_labels.get(handle.get_label(), handle.get_label()))
        self.ax.set_title('CARLA Map - Click to Select Trajectory Points', fontsize=13, fontweight='semibold', color='#17324d', pad=12)
        self.ax.set_xlabel('X (m)', color='#243746')
        self.ax.set_ylabel('Y (m)', color='#243746')
        self.ax.set_facecolor('#ffffff')
        if labels:
            self.ax.legend(frameon=True, facecolor='white', edgecolor='#c8d2dc')
        self.fig.tight_layout(pad=1.5)
        self.canvas.draw_idle()

    def zoom_in(self):
        """放大地图"""
        self.visualizer.zoom_in()

    def zoom_out(self):
        """缩小地图"""
        self.visualizer.zoom_out()

    def reset_view(self):
        """重置视图"""
        if self.map_mgr.is_loaded():
            self.visualizer.reset_view(self.map_mgr.get_map_data())

    # ========== 点选择相关 ==========

    def enable_selection_buttons(self):
        """启用选择按钮"""
        self.select_start_btn.config(state=tk.NORMAL)
        self.select_waypoint_btn.config(state=tk.NORMAL)
        self.select_end_btn.config(state=tk.NORMAL)
        self.clear_btn.config(state=tk.NORMAL)

    def set_selection_mode(self, mode):
        """设置选择模式"""
        self.selection_mode = mode
        mode_text = {'start': 'start point', 'waypoint': 'waypoint', 'end': 'end point'}
        self.status_label.config(text=f'Click the map to select the {mode_text[mode]}')

    def on_mouse_press(self, event):
        """鼠标按下事件"""
        # 检查是否在坐标轴内
        if event.inaxes != self.ax:
            return

        # 右键开始平移
        if event.button == 3:  # 右键
            self.is_panning = True
            self.pan_start = (event.xdata, event.ydata)
            self.status_label.config(text="🖐️ Drag to pan the map...")

        # 左键选择点（仅在有选择模式时）
        elif event.button == 1 and self.selection_mode is not None:
            x, y = event.xdata, event.ydata

            if self.selection_mode == 'start':
                self.start_point = [x, y]
                self.status_label.config(text=f"Start point: ({x:.2f}, {y:.2f})")
            elif self.selection_mode == 'waypoint':
                self.waypoints.append([x, y])
                self.status_label.config(text=f"Waypoint {len(self.waypoints)}: ({x:.2f}, {y:.2f})")
            elif self.selection_mode == 'end':
                self.end_point = [x, y]
                self.status_label.config(text=f"End point: ({x:.2f}, {y:.2f})")

            self.refresh_plot()
            self.check_plan_ready()

    def on_mouse_release(self, event):
        """鼠标释放事件"""
        if event.button == 3:  # 右键
            self.is_panning = False
            self.pan_start = None
            if self.selection_mode:
                mode_text = {'start': 'start point', 'waypoint': 'waypoint', 'end': 'end point'}
                self.status_label.config(text=f'Click the map to select the {mode_text[self.selection_mode]}')
            else:
                self.status_label.config(text="Ready")

    def on_mouse_move(self, event):
        """鼠标移动事件"""
        # 如果正在平移
        if self.is_panning and self.pan_start is not None and event.inaxes == self.ax:
            # 计算位移
            dx = self.pan_start[0] - event.xdata
            dy = self.pan_start[1] - event.ydata

            # 获取当前视图范围
            xlim = self.ax.get_xlim()
            ylim = self.ax.get_ylim()

            # 应用平移
            self.ax.set_xlim(xlim[0] + dx, xlim[1] + dx)
            self.ax.set_ylim(ylim[0] + dy, ylim[1] + dy)

            # 重绘画布
            self.canvas.draw_idle()


    def clear_selection(self):
        """清除选择"""
        self.start_point = None
        self.waypoints = []
        self.end_point = None
        self.planned_trajectory = None
        self.selection_mode = None

        # 🌟 修复：彻底清空导出数据，避免幽灵数据残留
        self.export_data = None

        if self.map_mgr.is_loaded():
            self.refresh_plot()

        self.plan_btn.config(state=tk.DISABLED)
        self.save_btn.config(state=tk.DISABLED)
        self.status_label.config(text="All selections cleared")

    def check_plan_ready(self):
        """检查是否可以规划"""
        if self.start_point and self.end_point:
            self.plan_btn.config(state=tk.NORMAL)

    # ========== 轨迹规划相关 ==========

    def plan_trajectory(self):
        """规划轨迹 (手动选点模式)"""
        if not self.carla_mgr.is_connected():
            messagebox.showwarning("Warning", "Please connect to CARLA first.")
            return

        self.status_label.config(text="Planning trajectory...")

        try:
            if self.planner is None:
                from trajectory_planner import TrajectoryPlanner
                self.planner = TrajectoryPlanner(self.carla_mgr.get_map())
            trajectory = self.planner.plan_free_route(
                self.start_point,
                self.waypoints,
                self.end_point,
                self.speed_var.get()
            )

            # 🌟 修复：强制转换为 numpy 数组，确保画图和导出 100% 兼容！
            self.planned_trajectory = np.array(trajectory)
            self.export_data = np.array(trajectory)

            self.refresh_plot()
            self.save_btn.config(state=tk.NORMAL)

            self.status_label.config(text=f"Trajectory planning complete: {len(trajectory)} points")
            messagebox.showinfo("Success", f"Trajectory planning complete!\nPoints: {len(trajectory)}")

        except Exception as e:
            import traceback
            traceback.print_exc()
            ui_message = self.english_ui_message(e)
            messagebox.showerror("Error", f"Trajectory planning failed:\n{ui_message}")
            self.status_label.config(text="Trajectory planning failed")

    def generate_scenario_trajectory(self):
        """Generate a complete path from the independent scene/maneuver library."""
        return self.generate_library_scenario()

    def save_trajectory(self):
        if self.is_scenario_export():
            return self.save_library_scenario(Config.get_script_dir())
        """保存轨迹 - 自动保存两份到 traj 文件夹"""
        # 🌟 核心：现在依赖 export_data 而不是 planned_trajectory
        if self.export_data is None:
            return

        try:
            import datetime
            import os

            save_dir = os.path.join(Config.get_script_dir(), "traj")
            if not os.path.exists(save_dir):
                os.makedirs(save_dir)

            timestamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
            timestamped_filename = os.path.join(save_dir, f"trajectory_{timestamp}.mat")
            # 🌟 核心：保存的是 export_data
            savemat(timestamped_filename, {'trajectory_data': self.export_data})

            fixed_filename = os.path.join(save_dir, "connect2simulink.mat")
            # 🌟 核心：保存的是 export_data
            savemat(fixed_filename, {'trajectory_data': self.export_data})

            self.status_label.config(text=f"Trajectory saved: {timestamp}")
            self.show_carsim_path_dialog()

        except Exception as e:
            import traceback
            traceback.print_exc()
            messagebox.showerror("Error", f"Failed to save trajectory:\n{self.english_ui_message(e)}")


    def show_carsim_path_dialog(self):
        """显示CarSim路径数据对话框"""
        if self.planned_trajectory is None:
            return

        # 创建新窗口
        dialog = tk.Toplevel(self.root)
        dialog.title("CarSim Path Data")
        dialog.geometry("800x600")

        # 顶部提示标签
        instruction_frame = ttk.Frame(dialog, padding=10)
        instruction_frame.pack(fill=tk.X)

        instruction_text = (
            "Copy the following data into CarSim:\n"
            "Procedure Path Created in UE4 → 3D Road for UE4 → Path Taken from UE4 Project"
        )

        instruction_label = ttk.Label(
            instruction_frame,
            text=instruction_text,
            font=('Arial', 10, 'bold'),
            foreground='#175d8f',
            justify=tk.LEFT
        )
        instruction_label.pack(anchor=tk.W)

        # 分隔线
        ttk.Separator(dialog, orient=tk.HORIZONTAL).pack(fill=tk.X, pady=5)

        # 文本框框架
        text_frame = ttk.Frame(dialog, padding=10)
        text_frame.pack(fill=tk.BOTH, expand=True)

        # 滚动条
        scrollbar = ttk.Scrollbar(text_frame)
        scrollbar.pack(side=tk.RIGHT, fill=tk.Y)

        # 文本框
        text_widget = tk.Text(
            text_frame,
            wrap=tk.NONE,
            yscrollcommand=scrollbar.set,
            font=('Courier New', 9)
        )
        text_widget.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        scrollbar.config(command=text_widget.yview)

        # 生成路径数据文本
        path_data = self._generate_carsim_path_text()
        text_widget.insert('1.0', path_data)
        text_widget.config(state=tk.DISABLED)

        # 底部按钮框架
        button_frame = ttk.Frame(dialog, padding=10)
        button_frame.pack(fill=tk.X)

        # 统计信息
        point_count = len(self.planned_trajectory)
        info_label = ttk.Label(
            button_frame,
            text=f"{point_count} path points",
            foreground='gray'
        )
        info_label.pack(side=tk.LEFT, padx=10)

        # 复制到剪贴板按钮
        def copy_to_clipboard():
            dialog.clipboard_clear()
            dialog.clipboard_append(path_data)
            dialog.update()
            messagebox.showinfo("Success", "Path data copied to the clipboard!", parent=dialog)

        copy_btn = ttk.Button(
            button_frame,
            text="📋 Copy to Clipboard",
            command=copy_to_clipboard
        )
        copy_btn.pack(side=tk.RIGHT, padx=5)

        # 全选按钮
        def select_all():
            text_widget.config(state=tk.NORMAL)
            text_widget.tag_add(tk.SEL, '1.0', tk.END)
            text_widget.mark_set(tk.INSERT, '1.0')
            text_widget.see(tk.INSERT)
            text_widget.focus()
            text_widget.config(state=tk.DISABLED)

        select_all_btn = ttk.Button(
            button_frame,
            text="Select All",
            command=select_all
        )
        select_all_btn.pack(side=tk.RIGHT, padx=5)

        # 关闭按钮
        close_btn = ttk.Button(
            button_frame,
            text="Close",
            command=dialog.destroy
        )
        close_btn.pack(side=tk.RIGHT, padx=5)

        # 窗口居中显示
        dialog.update_idletasks()
        width = dialog.winfo_width()
        height = dialog.winfo_height()
        x = (dialog.winfo_screenwidth() // 2) - (width // 2)
        y = (dialog.winfo_screenheight() // 2) - (height // 2)
        dialog.geometry(f'{width}x{height}+{x}+{y}')

    def _generate_carsim_path_text(self):
        """生成CarSim路径文本（x, y, z格式）"""
        # 🌟 核心：遍历 export_data
        if self.export_data is None:
            return ""

        lines = []
        for point in self.export_data:
            x, y, z = point[0], point[1], point[2]
            lines.append(f"{x:.6f},{y:.6f},{z:.6f}")

        return "\n".join(lines)

def main():
    Config.configure_carla_imports()
    root = tk.Tk()
    app = TrajectoryPlannerGUI(root)
    root.mainloop()


if __name__ == '__main__':
    main()
