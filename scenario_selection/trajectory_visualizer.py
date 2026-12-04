# trajectory_visualizer.py
"""轨迹可视化模块"""
import matplotlib.pyplot as plt
import matplotlib
from config import Config

# 配置中文字体
matplotlib.rcParams['font.sans-serif'] = ['SimHei', 'Microsoft YaHei', 'Arial Unicode MS']
matplotlib.rcParams['axes.unicode_minus'] = False

class TrajectoryVisualizer:
    """轨迹可视化器"""

    def __init__(self, fig, ax):
        self.fig = fig
        self.ax = ax
        self.original_xlim = None
        self.original_ylim = None

    def plot_map(self, map_data, start_point=None, waypoints=None,
                 end_point=None, trajectory=None):
        """
        绘制地图和轨迹点

        Args:
            map_data: 地图数据 (N x 3 array)
            start_point: 起点 [x, y]
            waypoints: 途径点列表 [[x, y], ...]
            end_point: 终点 [x, y]
            trajectory: 规划的轨迹 (N x 6 array)
        """
        if map_data is None:
            return

        # 保存当前视图范围（如果已经设置过）
        current_xlim = self.ax.get_xlim()
        current_ylim = self.ax.get_ylim()
        preserve_view = (current_xlim != (0.0, 1.0))  # 检查是否是默认视图

        self.ax.clear()

        # 绘制地图背景
        x = map_data[:, 0]
        y = map_data[:, 1]
        z = map_data[:, 2]

        # 保存原始边界（首次绘制时）
        if self.original_xlim is None:
            self.original_xlim = (x.min(), x.max())
            self.original_ylim = (y.min(), y.max())

        self.ax.scatter(x, y, c=z, s=Config.MAP_SCATTER_SIZE,
                       cmap='terrain', alpha=Config.MAP_ALPHA)

        # 绘制起点
        if start_point:
            self.ax.plot(start_point[0], start_point[1],
                        'go', markersize=Config.START_POINT_SIZE,
                        label='起点', zorder=5)

        # 绘制途径点
        if waypoints:
            for i, wp in enumerate(waypoints):
                label = '途径点' if i == 0 else ''
                self.ax.plot(wp[0], wp[1], 'bo',
                           markersize=Config.WAYPOINT_SIZE,
                           label=label, zorder=5)

        # 绘制终点
        if end_point:
            self.ax.plot(end_point[0], end_point[1],
                        'rs', markersize=Config.END_POINT_SIZE,
                        label='终点', zorder=5)

        # 绘制轨迹
        if trajectory is not None:
            self.ax.plot(trajectory[:, 0], trajectory[:, 1], 'r-',
                        linewidth=Config.TRAJECTORY_WIDTH,
                        label='规划轨迹', zorder=4)

        self.ax.set_xlabel('X (m)')
        self.ax.set_ylabel('Y (m)')
        self.ax.set_title('CARLA Map - 点击选择轨迹点')
        self.ax.grid(True, alpha=0.3)

        # 恢复之前的视图范围（如果需要）
        if preserve_view:
            self.ax.set_xlim(current_xlim)
            self.ax.set_ylim(current_ylim)
        else:
            self.ax.axis('equal')

        # 只在有标签时显示图例
        handles, labels = self.ax.get_legend_handles_labels()
        if labels:
            self.ax.legend()

        self.fig.canvas.draw()

    def zoom_in(self, factor=0.7, center=None):
        """
        放大地图

        Args:
            factor: 缩放因子（< 1 表示放大）
            center: 缩放中心点 (x, y)，None 表示当前视图中心
        """
        xlim = self.ax.get_xlim()
        ylim = self.ax.get_ylim()

        if center is None:
            # 使用当前视图中心
            x_center = (xlim[0] + xlim[1]) / 2
            y_center = (ylim[0] + ylim[1]) / 2
        else:
            x_center, y_center = center

        x_range = (xlim[1] - xlim[0]) * factor
        y_range = (ylim[1] - ylim[0]) * factor

        self.ax.set_xlim(x_center - x_range/2, x_center + x_range/2)
        self.ax.set_ylim(y_center - y_range/2, y_center + y_range/2)
        self.fig.canvas.draw()

    def zoom_out(self, factor=1.3, center=None):
        """
        缩小地图

        Args:
            factor: 缩放因子（> 1 表示缩小）
            center: 缩放中心点 (x, y)，None 表示当前视图中心
        """
        xlim = self.ax.get_xlim()
        ylim = self.ax.get_ylim()

        if center is None:
            # 使用当前视图中心
            x_center = (xlim[0] + xlim[1]) / 2
            y_center = (ylim[0] + ylim[1]) / 2
        else:
            x_center, y_center = center

        x_range = (xlim[1] - xlim[0]) * factor
        y_range = (ylim[1] - ylim[0]) * factor

        # 限制不要缩小超过原始范围
        if self.original_xlim and self.original_ylim:
            x_range = min(x_range, (self.original_xlim[1] - self.original_xlim[0]) * 1.2)
            y_range = min(y_range, (self.original_ylim[1] - self.original_ylim[0]) * 1.2)

        self.ax.set_xlim(x_center - x_range/2, x_center + x_range/2)
        self.ax.set_ylim(y_center - y_range/2, y_center + y_range/2)
        self.fig.canvas.draw()

    def reset_view(self, map_data=None):
        """重置视图到初始状态"""
        if self.original_xlim and self.original_ylim:
            self.ax.set_xlim(self.original_xlim)
            self.ax.set_ylim(self.original_ylim)
            self.ax.axis('equal')
            self.fig.canvas.draw()
        elif map_data is not None:
            self.ax.set_xlim(map_data[:, 0].min(), map_data[:, 0].max())
            self.ax.set_ylim(map_data[:, 1].min(), map_data[:, 1].max())
            self.ax.axis('equal')
            self.fig.canvas.draw()
