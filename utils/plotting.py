"""Plotting helpers for the fuzzy PI comparison."""

import matplotlib.pyplot as plt
import numpy as np


def _prepare_axes(title, xlabel, ylabel):
    """Create a consistently styled matplotlib axes object."""
    # 所有图片使用统一尺寸、标题、坐标轴和网格样式，便于横向比较。
    fig, ax = plt.subplots(figsize=(9, 5))
    ax.set_title(title)
    ax.set_xlabel(xlabel)
    ax.set_ylabel(ylabel)
    ax.grid(True, linestyle="--", linewidth=0.6, alpha=0.7)
    return fig, ax


def _finish_plot(fig, ax, output_path):
    """Finalize and save a figure."""
    # legend 显示曲线名称；tight_layout 防止坐标轴标签和标题被裁剪。
    ax.legend()
    fig.tight_layout()
    # dpi=200 使输出图片在报告中插入时仍然清晰。
    fig.savefig(output_path, dpi=200)
    # 关闭 figure，避免多次运行时 matplotlib 持有过多图像对象。
    plt.close(fig)


def plot_step_response(fuzzy_pi_results, self_tuning_results, output_path):
    """Plot and save the step response comparison."""
    fig, ax = _prepare_axes("Step Response", "Time / s", "Output")
    # 参考输入是单位阶跃，用黑色虚线表示目标输出。
    ax.plot(
        fuzzy_pi_results["t"],
        fuzzy_pi_results["reference"],
        "k--",
        linewidth=1.5,
        label="Reference",
    )
    # 两个控制器的输出响应 y(t) 画在同一张图上，便于比较超调和稳定速度。
    ax.plot(
        fuzzy_pi_results["t"],
        fuzzy_pi_results["y"],
        linewidth=1.8,
        label="Conventional Fuzzy PI",
    )
    ax.plot(
        self_tuning_results["t"],
        self_tuning_results["y"],
        linewidth=1.8,
        label="Self-Tuning Fuzzy PI",
    )
    _finish_plot(fig, ax, output_path)


def plot_control_input(fuzzy_pi_results, self_tuning_results, output_path):
    """Plot and save the control input comparison."""
    fig, ax = _prepare_axes("Control Input", "Time / s", "Control Input")
    # 控制输入 u(t) 反映控制器动作是否激进，以及是否存在明显振荡。
    ax.plot(
        fuzzy_pi_results["t"],
        fuzzy_pi_results["u"],
        linewidth=1.8,
        label="Conventional Fuzzy PI",
    )
    ax.plot(
        self_tuning_results["t"],
        self_tuning_results["u"],
        linewidth=1.8,
        label="Self-Tuning Fuzzy PI",
    )
    _finish_plot(fig, ax, output_path)


def plot_tracking_error(fuzzy_pi_results, self_tuning_results, output_path):
    """Plot and save the tracking error comparison."""
    fig, ax = _prepare_axes("Tracking Error", "Time / s", "Tracking Error")
    # 跟踪误差 e(t)=r(t)-y(t)。误差为负表示输出超过参考值，即发生超调。
    ax.plot(
        fuzzy_pi_results["t"],
        fuzzy_pi_results["e"],
        linewidth=1.8,
        label="Conventional Fuzzy PI",
    )
    ax.plot(
        self_tuning_results["t"],
        self_tuning_results["e"],
        linewidth=1.8,
        label="Self-Tuning Fuzzy PI",
    )
    # 零误差线帮助观察误差何时改变符号以及最终是否回到 0 附近。
    ax.axhline(0.0, color="black", linewidth=0.8)
    _finish_plot(fig, ax, output_path)


def plot_alpha(self_tuning_results, output_path):
    """Plot and save the alpha tuning factor if it is available."""
    alpha = self_tuning_results.get("alpha")
    if alpha is None or np.all(np.isnan(alpha)):
        # 常规模糊 PI 没有 alpha；如果没有有效 alpha 数据则不生成图片。
        return

    fig, ax = _prepare_axes("Self-Tuning Factor", "Time / s", "Alpha")
    # alpha(k) 展示自整定控制器如何在线改变控制增量的缩放系数。
    ax.plot(
        self_tuning_results["t"],
        alpha,
        linewidth=1.8,
        label="Alpha of Self-Tuning Fuzzy PI",
    )
    _finish_plot(fig, ax, output_path)
