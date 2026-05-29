"""Conventional fuzzy PI controller."""

from utils.fuzzy_utils import (
    FUZZY_LABELS,
    clip,
    defuzzify_weighted_average,
    fuzzify,
)


FUZZY_PI_RULE_TABLE = [
    ["NB", "NB", "NB", "NM", "NM", "NS", "ZE"],
    ["NB", "NB", "NM", "NM", "NS", "ZE", "PS"],
    ["NB", "NM", "NM", "NS", "ZE", "PS", "PM"],
    ["NM", "NM", "NS", "ZE", "PS", "PM", "PM"],
    ["NM", "NS", "ZE", "PS", "PM", "PM", "PB"],
    ["NS", "ZE", "PS", "PM", "PM", "PB", "PB"],
    ["ZE", "PS", "PM", "PM", "PB", "PB", "PB"],
]
# 规则表说明：
# - 行对应 e_norm 的语言变量，顺序为 FUZZY_LABELS。
# - 列对应 de_norm 的语言变量，顺序同样为 FUZZY_LABELS。
# - 单元格给出 du_norm 的语言变量。
# 例如行 PB、列 ZE 表示“误差为正大，误差变化接近零”，输出 PM：
# 控制输入还应继续增大，但不一定使用最大增量。


class FuzzyPIController:
    """Incremental PI-like fuzzy controller for step tracking.

    The controller fuzzifies normalized error and error increment, evaluates a
    7-by-7 Mamdani-style rule table, defuzzifies by weighted average, and then
    integrates the resulting control increment.
    """

    def __init__(self, Ke=1.5, Kde=8.0, Ku=0.08, u_min=-10.0, u_max=10.0):
        """Initialize controller scaling factors and saturation limits."""
        # Ke、Kde、Ku 是典型模糊 PI 控制器的三个比例因子：
        # e_norm = Ke * e, de_norm = Kde * de, du = Ku * du_norm。
        self.Ke = Ke
        self.Kde = Kde
        self.Ku = Ku
        # u_min/u_max 模拟执行器饱和，防止控制输入无限增长。
        self.u_min = u_min
        self.u_max = u_max
        # prev_error 用于计算 de(k)=e(k)-e(k-1)。
        self.prev_error = 0.0
        # u 是增量式 PI 的积分记忆：每一步用 u(k)=u(k-1)+du(k) 更新。
        self.u = 0.0

    def reset(self):
        """Reset the internal PI memory."""
        # 每次新仿真都必须重置内部状态，否则会沿用上一轮仿真的误差和控制量。
        self.prev_error = 0.0
        self.u = 0.0

    def infer_du_norm(self, e_norm, de_norm):
        """Infer the normalized control increment from fuzzy rules."""
        # 第一步：分别计算 e_norm 和 de_norm 对 7 个语言变量的隶属度。
        e_memberships = fuzzify(e_norm)
        de_memberships = fuzzify(de_norm)
        rule_outputs = []
        strengths = []

        # 第二步：遍历 7x7 规则表。每条规则的激活强度取两个前件隶属度的 min。
        for e_index, e_label in enumerate(FUZZY_LABELS):
            for de_index, de_label in enumerate(FUZZY_LABELS):
                strength = min(e_memberships[e_label], de_memberships[de_label])
                if strength <= 0.0:
                    # 激活强度为 0 的规则不会影响加权平均，可以跳过。
                    continue
                rule_outputs.append(FUZZY_PI_RULE_TABLE[e_index][de_index])
                strengths.append(strength)

        # 第三步：将所有被激活规则的输出语言变量进行中心加权平均。
        return defuzzify_weighted_average(rule_outputs, strengths)

    def compute(self, reference, output, dt):
        """Compute the saturated control input for one simulation step."""
        del dt  # The simplified incremental fuzzy PI uses e(k)-e(k-1).
        # 当前跟踪误差。参考值大于输出时，error 为正，需要增大控制输入。
        error = reference - output
        # 误差变化量。这里按题目要求使用 e(k)-e(k-1)，不是 de/dt。
        delta_error = error - self.prev_error

        # 将物理量缩放到模糊论域 [-1, 1]。
        e_norm = clip(self.Ke * error, -1.0, 1.0)
        de_norm = clip(self.Kde * delta_error, -1.0, 1.0)
        # 模糊推理得到归一化控制增量，范围大致在 [-1, 1]。
        du_norm = self.infer_du_norm(e_norm, de_norm)

        # 增量式 PI：把控制增量累加到上一时刻控制输入上，并进行饱和限制。
        self.u = clip(self.u + self.Ku * du_norm, self.u_min, self.u_max)
        # 保存当前误差，供下一步计算 delta_error。
        self.prev_error = error
        return self.u
