"""Run the simplified self-tuning fuzzy PI control simulation."""

from pathlib import Path

import pandas as pd

from controllers.fuzzy_pi import FuzzyPIController
from controllers.self_tuning_fuzzy_pi import SelfTuningFuzzyPIController
from simulation.metrics import compute_all_metrics
from simulation.plant import SecondOrderPlant
from simulation.simulator import simulate
from utils.plotting import (
    plot_alpha,
    plot_control_input,
    plot_step_response,
    plot_tracking_error,
)


# =========================
# 1. Simulation parameters
# =========================
# DT 是离散仿真的采样周期。这里每 0.01 s 更新一次控制器和被控对象。
DT = 0.01
# T_FINAL 是仿真总时长。20 s 足够观察上升、超调和稳定过程。
T_FINAL = 20.0
# 单位阶跃参考输入，即希望系统输出最终跟踪到 y = 1。
REFERENCE = 1.0
# 二阶对象初始状态：x1 = y = 0, x2 = y_dot = 0。
X0 = (0.0, 0.0)

# ==================================
# 2. Controller and actuator parameters
# ==================================
# 对控制输入进行饱和限制，避免仿真中出现不现实的过大控制量。
U_MIN = -10.0
U_MAX = 10.0
# Tuned for this simplified teaching example. The controller class defaults
# keep the values from the problem statement, but this plant needs a smaller
# output scale to avoid excessive integral windup.
# KE: 误差 e 的归一化比例因子，决定误差映射到 [-1, 1] 的敏感程度。
KE = 1.0
# KDE: 误差变化量 de 的归一化比例因子，决定控制器对误差变化趋势的敏感程度。
KDE = 10.0
# KU: 模糊推理输出 du_norm 到实际控制增量 du 的比例因子。
KU = 0.0055
# alpha 的上下限只用于自整定模糊 PI 控制器。
ALPHA_MIN = 0.2
ALPHA_MAX = 1.2

# 所有图像和指标文件统一输出到 results/。
RESULTS_DIR = Path("results")


def dataframe_to_markdown(df: pd.DataFrame) -> str:
    """Convert a small DataFrame to a GitHub-style markdown table."""
    # pandas 的 to_markdown 依赖额外的 tabulate 包。为了保持依赖简单，
    # 这里手动把小型 DataFrame 转成 Markdown 表格。
    columns = list(df.columns)
    rows = [[str(value) for value in row] for row in df.to_numpy()]
    # 计算每一列的最大宽度，使生成的 Markdown 表格在纯文本中也对齐。
    widths = [
        max(len(str(column)), *(len(row[index]) for row in rows))
        for index, column in enumerate(columns)
    ]

    def format_row(values):
        return "| " + " | ".join(
            str(value).ljust(widths[index]) for index, value in enumerate(values)
        ) + " |"

    header = format_row(columns)
    separator = "| " + " | ".join("-" * width for width in widths) + " |"
    body = [format_row(row) for row in rows]
    return "\n".join([header, separator, *body]) + "\n"


def save_metrics_table(metrics_by_controller, output_dir):
    """Save performance metrics to CSV and markdown files."""
    # metrics_by_controller 是字典列表，每个字典对应一个控制器的指标。
    metrics_df = pd.DataFrame(metrics_by_controller)
    # 固定列顺序，保证 CSV、Markdown 和终端打印的顺序一致。
    metric_order = [
        "Controller",
        "Overshoot (%)",
        "Rise Time (s)",
        "Settling Time (s)",
        "IAE",
        "ITAE",
    ]
    metrics_df = metrics_df[metric_order]

    # 指标保留 4 位小数，便于报告阅读；内部仿真仍使用完整精度。
    numeric_columns = [column for column in metrics_df.columns if column != "Controller"]
    metrics_df[numeric_columns] = metrics_df[numeric_columns].round(4)

    csv_path = output_dir / "performance_metrics.csv"
    md_path = output_dir / "performance_metrics.md"
    metrics_df.to_csv(csv_path, index=False)
    md_path.write_text(dataframe_to_markdown(metrics_df), encoding="utf-8")
    return metrics_df


def main():
    """Run both controllers, save plots, and print the comparison table."""
    # 如果 results/ 不存在，则创建；如果已存在，则复用并覆盖同名输出文件。
    RESULTS_DIR.mkdir(exist_ok=True)

    # 两个控制器必须连接到两个独立但完全相同的被控对象。
    # 如果共用同一个 plant，第二次仿真会从第一次仿真后的状态开始，结果会错误。
    fuzzy_pi_plant = SecondOrderPlant(x0=X0)
    self_tuning_plant = SecondOrderPlant(x0=X0)

    # 常规模糊 PI：只根据 e 和 de 计算控制增量 du。
    fuzzy_pi_controller = FuzzyPIController(
        Ke=KE,
        Kde=KDE,
        Ku=KU,
        u_min=U_MIN,
        u_max=U_MAX,
    )
    # 自整定模糊 PI：先计算常规模糊 PI 的 du_norm，再乘以在线调整因子 alpha。
    self_tuning_controller = SelfTuningFuzzyPIController(
        Ke=KE,
        Kde=KDE,
        Ku=KU,
        alpha_min=ALPHA_MIN,
        alpha_max=ALPHA_MAX,
        u_min=U_MIN,
        u_max=U_MAX,
    )

    # 分别运行闭环仿真。simulate 会记录 t、reference、y、e、u 和 alpha。
    fuzzy_pi_results = simulate(
        fuzzy_pi_controller,
        fuzzy_pi_plant,
        reference=REFERENCE,
        t_final=T_FINAL,
        dt=DT,
        u_min=U_MIN,
        u_max=U_MAX,
    )
    self_tuning_results = simulate(
        self_tuning_controller,
        self_tuning_plant,
        reference=REFERENCE,
        t_final=T_FINAL,
        dt=DT,
        u_min=U_MIN,
        u_max=U_MAX,
    )

    # 对每组仿真结果计算超调、上升时间、调节时间、IAE、ITAE。
    fuzzy_pi_metrics = compute_all_metrics(
        fuzzy_pi_results["t"],
        fuzzy_pi_results["y"],
        fuzzy_pi_results["e"],
        REFERENCE,
    )
    self_tuning_metrics = compute_all_metrics(
        self_tuning_results["t"],
        self_tuning_results["y"],
        self_tuning_results["e"],
        REFERENCE,
    )

    # 保存性能指标表。CSV 方便后续数据处理，Markdown 方便写报告。
    metrics_table = save_metrics_table(
        [
            {"Controller": "Conventional Fuzzy PI", **fuzzy_pi_metrics},
            {"Controller": "Self-Tuning Fuzzy PI", **self_tuning_metrics},
        ],
        RESULTS_DIR,
    )

    # 生成三张核心对比图：阶跃响应、控制输入、跟踪误差。
    plot_step_response(
        fuzzy_pi_results,
        self_tuning_results,
        RESULTS_DIR / "step_response.png",
    )
    plot_control_input(
        fuzzy_pi_results,
        self_tuning_results,
        RESULTS_DIR / "control_input.png",
    )
    plot_tracking_error(
        fuzzy_pi_results,
        self_tuning_results,
        RESULTS_DIR / "tracking_error.png",
    )
    # 自整定控制器额外输出 alpha(k) 曲线，用于观察在线调整过程。
    plot_alpha(self_tuning_results, RESULTS_DIR / "alpha_tuning.png")

    # 在终端打印结果，方便不打开 CSV/Markdown 时快速查看。
    print("\nPerformance metrics:")
    print(metrics_table.to_string(index=False))
    print("\nGenerated result files:")
    for path in sorted(RESULTS_DIR.iterdir()):
        print(f"  {path}")


if __name__ == "__main__":
    main()
