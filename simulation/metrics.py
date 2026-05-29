"""Closed-loop performance metrics."""

import numpy as np
from scipy.integrate import trapezoid


def compute_overshoot(y, reference):
    """Compute percent overshoot relative to the reference."""
    # 超调量只关心响应峰值超过参考值的部分。
    peak = float(np.max(y))
    if reference == 0.0 or peak <= reference:
        return 0.0
    return (peak - reference) / abs(reference) * 100.0


def compute_rise_time(t, y, reference):
    """Compute the 10%-to-90% rise time."""
    if reference == 0.0:
        # 参考值为 0 时，10%-90% 上升时间没有明确意义。
        return np.nan

    # 对单位阶跃来说，low=0.1, high=0.9。
    low = 0.1 * reference
    high = 0.9 * reference
    if reference > 0.0:
        # 正阶跃：寻找第一次超过 10% 和 90% 的采样点。
        low_indices = np.where(y >= low)[0]
        high_indices = np.where(y >= high)[0]
    else:
        # 负阶跃：方向相反，寻找第一次低于 10% 和 90% 的采样点。
        low_indices = np.where(y <= low)[0]
        high_indices = np.where(y <= high)[0]

    if len(low_indices) == 0 or len(high_indices) == 0:
        # 仿真时间内没有达到 10% 或 90%，返回 NaN 表示不可计算。
        return np.nan
    return float(t[high_indices[0]] - t[low_indices[0]])


def compute_settling_time(t, y, reference, tolerance=0.02):
    """Compute the first time after which output stays inside the tolerance band."""
    # 2% 调节带：reference ± 0.02*abs(reference)。
    # 如果 reference=0，则使用绝对误差 tolerance。
    band = tolerance * abs(reference) if reference != 0.0 else tolerance
    within_band = np.abs(y - reference) <= band

    # 从前往后找第一个采样点，使得从该点到仿真结束都在误差带内。
    for index in range(len(t)):
        if np.all(within_band[index:]):
            return float(t[index])
    return np.nan


def compute_iae(t, e):
    """Compute integral absolute error."""
    # IAE = integral |e(t)| dt，用梯形积分近似连续积分。
    return float(trapezoid(np.abs(e), t))


def compute_itae(t, e):
    """Compute integral time absolute error."""
    # ITAE = integral t*|e(t)| dt。后期误差会乘以更大的 t，因此惩罚更重。
    return float(trapezoid(t * np.abs(e), t))


def compute_all_metrics(t, y, e, reference):
    """Compute all supported closed-loop performance metrics."""
    # 统一封装所有指标，主程序只需要调用一次即可得到完整结果字典。
    return {
        "Overshoot (%)": compute_overshoot(y, reference),
        "Rise Time (s)": compute_rise_time(t, y, reference),
        "Settling Time (s)": compute_settling_time(t, y, reference),
        "IAE": compute_iae(t, e),
        "ITAE": compute_itae(t, e),
    }
