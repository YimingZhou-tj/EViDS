class MultiRateSchedule:
    """基于CarSim原生整数步的多速率事件调度器。

    各周期先换算为“多少个CarSim原生步”。主循环只推进到最近的
    控制、路面、CARLA或记录事件，避免每1 ms都执行全部Python逻辑。
    """

    def __init__(self, solver_step_s, periods):
        self.solver_step_s = float(solver_step_s)
        if self.solver_step_s <= 0:
            raise ValueError("solver_step_s must be positive")
        self.ratios = {}
        for name, period in periods.items():
            ratio = int(round(float(period) / self.solver_step_s))
            # 禁止非整数倍周期，否则事件时刻会随仿真推进产生累计漂移。
            if ratio < 1 or abs(ratio * self.solver_step_s - float(period)) > 1e-9:
                raise ValueError("{} must be an integer multiple of solver_step_s".format(name))
            self.ratios[name] = ratio
        self.step_index = 0

    def due(self, name):
        return self.step_index == 0 or self.step_index % self.ratios[name] == 0

    def next_batch_size(self, remaining_steps):
        """返回到下一个事件前可在CarSim DLL内连续推进的步数。"""
        distances = []
        for ratio in self.ratios.values():
            remainder = self.step_index % ratio
            distances.append(ratio if remainder == 0 else ratio - remainder)
        return min([int(remaining_steps)] + distances)

    def advance(self, steps):
        if int(steps) <= 0:
            raise ValueError("steps must be positive")
        self.step_index += int(steps)
