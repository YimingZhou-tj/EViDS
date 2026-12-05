import math


def wrap_to_180(angle_deg):
    return (float(angle_deg) + 180.0) % 360.0 - 180.0


class CarSimToCarlaMapper:
    """逐项复现最新版SLX中MATLAB Function块的横向镜像。

    输入位姿必须已经是 [X, Y, Z, Pitch, Roll, Yaw]，位置单位为m，
    姿态角单位为deg。CarSim DLL的rad原生值必须在进入本类前转换，
    因为这里与MATLAB中的cosd/sind和CARLA Rotation保持度制语义。
    """

    def __init__(self, mirror_sign=-1.0):
        self.mirror_sign = float(mirror_sign)
        self.reference = None

    def reset(self):
        self.reference = None

    def _ensure_reference(self, pose):
        # 与MATLAB persistent refX0/refY0/yawRef0一致：第一帧作为固定镜像参考轴。
        if self.reference is None:
            self.reference = (float(pose[0]), float(pose[1]), float(pose[5]))

    def map_point(self, x_value, y_value):
        if self.reference is None:
            raise RuntimeError("pose reference is not initialized")
        ref_x, ref_y, ref_yaw = self.reference
        yaw = math.radians(ref_yaw)
        forward = (math.cos(yaw), math.sin(yaw))
        left = (math.sin(yaw), -math.cos(yaw))
        rel_x, rel_y = float(x_value) - ref_x, float(y_value) - ref_y
        station = rel_x * forward[0] + rel_y * forward[1]
        lateral = rel_x * left[0] + rel_y * left[1]
        return (
            ref_x + station * forward[0] + self.mirror_sign * lateral * left[0],
            ref_y + station * forward[1] + self.mirror_sign * lateral * left[1],
        )

    def map_pose(self, pose):
        if len(pose) != 6:
            raise ValueError("pose must be [x, y, z, pitch, roll, yaw]")
        self._ensure_reference(pose)
        x_value, y_value = self.map_point(pose[0], pose[1])
        ref_yaw = self.reference[2]
        return (
            x_value,
            y_value,
            float(pose[2]),
            -float(pose[3]),
            float(pose[4]),
            wrap_to_180(2.0 * ref_yaw - float(pose[5])),
        )

    def map_tires(self, x_values, y_values):
        """四轮接地点与车身必须使用同一个首帧参考系。"""
        if len(x_values) != 4 or len(y_values) != 4:
            raise ValueError("four tire X and Y values are required")
        points = [self.map_point(x_value, y_value) for x_value, y_value in zip(x_values, y_values)]
        return tuple(point[0] for point in points), tuple(point[1] for point in points)
