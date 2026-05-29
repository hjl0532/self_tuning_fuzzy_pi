"""Second-order plant model."""

import numpy as np


class SecondOrderPlant:
    """Second-order process G(s)=1/(s^2+2s+1).

    State definition:
        x1 = y
        x2 = dy/dt

    Dynamics:
        x1_dot = x2
        x2_dot = -x1 - 2*x2 + u
    """

    def __init__(self, x0=(0.0, 0.0)):
        """Create the plant with an initial state."""
        # x0 保存初始状态，便于多次 reset 后回到完全相同的仿真起点。
        self.x0 = np.array(x0, dtype=float)
        # x 是当前状态向量 [y, y_dot]。
        self.x = self.x0.copy()

    def reset(self, x0=None):
        """Reset the plant state."""
        if x0 is not None:
            # 允许调用者在重置时指定新的初始条件。
            self.x0 = np.array(x0, dtype=float)
        self.x = self.x0.copy()

    def dynamics(self, x, u):
        """Return state derivatives for a given state and input."""
        # 状态方程：
        # x1_dot = x2
        # x2_dot = -x1 - 2*x2 + u
        # 其中 x1 是输出 y，x2 是输出速度 y_dot。
        return np.array([x[1], -x[0] - 2.0 * x[1] + u], dtype=float)

    def step(self, u, dt):
        """Advance the plant by one RK4 integration step."""
        # 四阶 Runge-Kutta 方法比欧拉法更稳定，适合用较小 dt 复现连续系统响应。
        # 这里假设一个采样周期内控制输入 u 保持不变，即零阶保持。
        k1 = self.dynamics(self.x, u)
        k2 = self.dynamics(self.x + 0.5 * dt * k1, u)
        k3 = self.dynamics(self.x + 0.5 * dt * k2, u)
        k4 = self.dynamics(self.x + dt * k3, u)
        # RK4 加权平均斜率更新状态。
        self.x = self.x + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4)
        return self.output()

    def output(self):
        """Return plant output y."""
        return float(self.x[0])
