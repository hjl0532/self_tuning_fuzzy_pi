"""Discrete-time closed-loop simulation utilities."""

import numpy as np

from utils.fuzzy_utils import clip


def simulate(controller, plant, reference, t_final, dt, u_min=-10.0, u_max=10.0):
    """Simulate a controller connected to a plant for a constant reference.

    Parameters
    ----------
    controller:
        Object exposing reset() and compute(reference, output, dt).
    plant:
        Object exposing reset(), output(), and step(u, dt).
    reference:
        Constant setpoint used for the step-tracking experiment.
    t_final:
        Final simulation time in seconds.
    dt:
        Simulation time step in seconds.
    u_min, u_max:
        Actuator saturation limits.
    """
    # 每次 simulate 都从同样的初始状态开始，保证两个控制器公平对比。
    plant.reset()
    controller.reset()

    # 生成仿真时间轴。加上 dt 是为了包含 t_final 这个最后采样点。
    t = np.arange(0.0, t_final + dt, dt)
    # 以下数组用于记录整个闭环过程，便于后续画图和计算指标。
    reference_history = np.full_like(t, reference, dtype=float)
    y_history = np.zeros_like(t, dtype=float)
    e_history = np.zeros_like(t, dtype=float)
    u_history = np.zeros_like(t, dtype=float)
    # 常规模糊 PI 没有 alpha，因此默认填 NaN；自整定控制器会覆盖为实际值。
    alpha_history = np.full_like(t, np.nan, dtype=float)

    for index, current_time in enumerate(t):
        del current_time
        # 先读取当前输出，再根据当前误差计算控制量。这对应数字控制中的采样-计算-保持。
        y = plant.output()
        error = reference - y
        u = controller.compute(reference, y, dt)
        # simulate 层再做一次饱和，保证任何控制器输出都不越界。
        u = clip(u, u_min, u_max)

        # 记录当前采样点的数据。注意 y 是施加本次控制输入之前的输出。
        y_history[index] = y
        e_history[index] = error
        u_history[index] = u
        if hasattr(controller, "alpha"):
            # 自整定控制器暴露 alpha 属性，用于绘制 alpha_tuning.png。
            alpha_history[index] = controller.alpha

        if index < len(t) - 1:
            # 用当前控制输入推动被控对象进入下一个采样时刻。
            plant.step(u, dt)

    # 返回字典是为了调用端按名称访问数据，避免依赖数组列顺序。
    return {
        "t": t,
        "reference": reference_history,
        "y": y_history,
        "e": e_history,
        "u": u_history,
        "alpha": alpha_history,
    }
