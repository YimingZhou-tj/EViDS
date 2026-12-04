# trajectory_planner.py
import numpy as np
import carla


class TrajectoryPlanner:
    """轨迹规划器 - 沿道路但允许逆行"""

    def __init__(self, carla_map):
        try:
            from agents.navigation.global_route_planner import GlobalRoutePlanner
            from agents.navigation.global_route_planner_dao import GlobalRoutePlannerDAO
        except ImportError as error:
            raise RuntimeError(
                "Manual point-to-point planning requires the CARLA 0.9.11 agents "
                "and NetworkX. Set CARLA_ROOT and install networkx==2.6.3."
            ) from error
        self.carla_map = carla_map
        self.dao = GlobalRoutePlannerDAO(carla_map, sampling_resolution=1.5)
        self.grp = GlobalRoutePlanner(self.dao)
        self.grp.setup()

    def plan_free_route(self, start_point, waypoints, end_point, target_speed=30.0):
        """规划沿道路且允许逆行的轨迹"""
        all_points = [start_point] + waypoints + [end_point]

        full_path = []
        for i in range(len(all_points) - 1):
            segment_path = self._plan_road_following_path(all_points[i], all_points[i+1])
            if i > 0 and len(segment_path) > 0:
                segment_path = segment_path[1:]
            full_path.extend(segment_path)

        if len(full_path) == 0:
            raise RuntimeError("路径规划失败：无法找到有效路径")

        path_array = np.array(full_path)

        trajectory_points = []
        for point in path_array:
            trajectory_points.append([point[0], point[1], point[2], point[3]])

        trajectory_points = np.array(trajectory_points)
        curvature = self._calculate_curvature(trajectory_points[:, :2])
        speed_profile = self._calculate_speed_profile(curvature, base_speed=target_speed/3.6)

        trajectory = np.column_stack([
            trajectory_points[:, 0],
            trajectory_points[:, 1],
            trajectory_points[:, 2],
            trajectory_points[:, 3],
            curvature,
            speed_profile
        ])

        return trajectory

    def _plan_road_following_path(self, start, goal):
        """规划沿道路的路径（允许使用对向车道）"""
        start_loc = carla.Location(x=float(start[0]), y=float(start[1]), z=0.0)
        goal_loc = carla.Location(x=float(goal[0]), y=float(goal[1]), z=0.0)

        start_wp = self.carla_map.get_waypoint(start_loc, project_to_road=True)
        goal_wp = self.carla_map.get_waypoint(goal_loc, project_to_road=True)

        if not start_wp or not goal_wp:
            print("警告：无法找到有效的道路waypoint")
            return [[start[0], start[1], 0.0, 0.0], [goal[0], goal[1], 0.0, 0.0]]

        start_offset = self._calculate_lateral_offset(start, start_wp)
        goal_offset = self._calculate_lateral_offset(goal, goal_wp)

        try:
            route = self.grp.trace_route(start_wp.transform.location, goal_wp.transform.location)

            if not route or len(route) == 0:
                print("警告：路径规划返回空结果，尝试反向规划")
                route_reverse = self.grp.trace_route(goal_wp.transform.location, start_wp.transform.location)
                if route_reverse and len(route_reverse) > 0:
                    route = [(wp, cmd) for wp, cmd in reversed(route_reverse)]
                else:
                    route = None
        except Exception as e:
            print(f"路径规划异常: {e}")
            route = None

        if not route or len(route) == 0:
            print("使用后备方案：简单道路跟随")
            path = self._simple_road_following(start, goal, start_wp, goal_wp, start_offset, goal_offset)
        else:
            path = self._process_route_with_offsets(route, start, goal, start_offset, goal_offset)

        return path

    def _process_route_with_offsets(self, route, start, goal, start_offset, goal_offset):
        """处理规划的路径，应用横向偏移"""
        path = []
        n = len(route)

        for i, (waypoint, _) in enumerate(route):
            alpha = i / max(n - 1, 1)
            offset = start_offset * (1 - alpha) + goal_offset * alpha

            if i == 0:
                x, y = start[0], start[1]
                z = waypoint.transform.location.z
            elif i == n - 1:
                x, y = goal[0], goal[1]
                z = waypoint.transform.location.z
            else:
                offset_point = self._apply_lateral_offset(waypoint, offset)
                x, y = offset_point[0], offset_point[1]
                z = waypoint.transform.location.z

            if i < n - 1:
                next_wp = route[i + 1][0]
                dx = next_wp.transform.location.x - x
                dy = next_wp.transform.location.y - y
                yaw = np.arctan2(dy, dx)
            else:
                dx = goal[0] - x
                dy = goal[1] - y
                yaw = np.arctan2(dy, dx)

            path.append([x, y, z, yaw])

        return path

    def _simple_road_following(self, start, goal, start_wp, goal_wp, start_offset, goal_offset, num_steps=30):
        """后备方案：沿道路简单跟随"""
        path = []

        path.append([
            start[0],
            start[1],
            start_wp.transform.location.z,
            np.arctan2(goal[1] - start[1], goal[0] - start[0])
        ])

        current_wp = start_wp

        for step in range(num_steps):
            next_wps = current_wp.next(2.0)

            if not next_wps:
                break

            best_wp = min(next_wps, key=lambda wp:
                np.sqrt((wp.transform.location.x - goal[0])**2 +
                       (wp.transform.location.y - goal[1])**2))

            current_wp = best_wp

            dist_to_goal = np.sqrt(
                (current_wp.transform.location.x - goal[0])**2 +
                (current_wp.transform.location.y - goal[1])**2
            )

            if dist_to_goal < 3.0:
                break

            alpha = min(step / max(num_steps - 1, 1), 1.0)
            offset = start_offset * (1 - alpha) + goal_offset * alpha

            offset_point = self._apply_lateral_offset(current_wp, offset)

            dx = goal[0] - offset_point[0]
            dy = goal[1] - offset_point[1]
            yaw = np.arctan2(dy, dx)

            path.append([
                offset_point[0],
                offset_point[1],
                current_wp.transform.location.z,
                yaw
            ])

        path.append([
            goal[0],
            goal[1],
            goal_wp.transform.location.z,
            np.arctan2(goal[1] - path[-1][1], goal[0] - path[-1][0])
        ])

        return path

    def _calculate_lateral_offset(self, user_point, waypoint):
        """计算横向偏移"""
        wp_x = waypoint.transform.location.x
        wp_y = waypoint.transform.location.y
        wp_yaw = np.deg2rad(waypoint.transform.rotation.yaw)

        dx = user_point[0] - wp_x
        dy = user_point[1] - wp_y

        perp_x = -np.sin(wp_yaw)
        perp_y = np.cos(wp_yaw)

        lateral_offset = dx * perp_x + dy * perp_y

        max_offset = waypoint.lane_width / 2 - 0.5
        lateral_offset = np.clip(lateral_offset, -max_offset, max_offset)

        return lateral_offset

    def _apply_lateral_offset(self, waypoint, lateral_offset):
        """应用横向偏移"""
        wp_x = waypoint.transform.location.x
        wp_y = waypoint.transform.location.y
        wp_yaw = np.deg2rad(waypoint.transform.rotation.yaw)

        perp_x = -np.sin(wp_yaw)
        perp_y = np.cos(wp_yaw)

        new_x = wp_x + lateral_offset * perp_x
        new_y = wp_y + lateral_offset * perp_y

        return [new_x, new_y]

    def _calculate_curvature(self, points, smooth_window=5):
        """计算路径曲率"""
        n = len(points)
        curvature = np.zeros(n)

        for i in range(n):
            if i < 2 or i >= n - 2:
                curvature[i] = 0
            else:
                p1 = points[i-1]
                p2 = points[i]
                p3 = points[i+1]

                v1 = p2 - p1
                v2 = p3 - p2

                angle_diff = np.arctan2(v2[1], v2[0]) - np.arctan2(v1[1], v1[0])
                angle_diff = np.arctan2(np.sin(angle_diff), np.cos(angle_diff))

                ds = np.linalg.norm(v1) + np.linalg.norm(v2)
                if ds > 0:
                    curvature[i] = abs(angle_diff) / (ds / 2)

        if smooth_window > 1 and n > smooth_window:
            kernel = np.ones(smooth_window) / smooth_window
            curvature = np.convolve(curvature, kernel, mode='same')

        return curvature

    def _calculate_speed_profile(self, curvature, base_speed=10.0, min_speed=3.0, curvature_threshold=0.1):
        """根据曲率计算速度曲线"""
        speed = np.ones_like(curvature) * base_speed

        for i, k in enumerate(curvature):
            if k > curvature_threshold:
                reduction_factor = max(0.3, 1.0 - (k / (k + 0.5)))
                speed[i] = max(min_speed, base_speed * reduction_factor)

        speed = self._smooth_speed_profile(speed)
        return speed

    def _smooth_speed_profile(self, speed, acceleration_limit=2.0, dt=0.1):
        """平滑速度曲线"""
        smoothed = speed.copy()

        for i in range(1, len(speed)):
            max_speed_change = acceleration_limit * dt
            speed_diff = smoothed[i] - smoothed[i-1]

            if abs(speed_diff) > max_speed_change:
                smoothed[i] = smoothed[i-1] + np.sign(speed_diff) * max_speed_change

        return smoothed
