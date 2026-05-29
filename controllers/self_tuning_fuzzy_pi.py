"""Self-tuning fuzzy PI controller with an online gain factor."""

from controllers.fuzzy_pi import FuzzyPIController
from utils.fuzzy_utils import FUZZY_LABELS, clip, fuzzify


ALPHA_RULE_TABLE = [
    [1.2, 1.2, 1.1, 1.0, 0.8, 0.6, 0.5],
    [1.2, 1.1, 1.0, 0.9, 0.7, 0.6, 0.5],
    [1.0, 0.9, 0.8, 0.7, 0.6, 0.5, 0.4],
    [0.8, 0.7, 0.6, 0.4, 0.6, 0.7, 0.8],
    [0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0],
    [0.5, 0.6, 0.7, 0.9, 1.0, 1.1, 1.2],
    [0.5, 0.6, 0.8, 1.0, 1.1, 1.2, 1.2],
]
# alpha 规则表说明：
# - 行对应 e_norm，列对应 de_norm。
# - 单元格不是语言变量，而是 Sugeno 型规则的数值后件 alpha_i。
# - 误差大且有继续变大的趋势时，alpha 偏大；接近稳态或可能超调时，alpha 偏小。


class SelfTuningFuzzyPIController(FuzzyPIController):
    """Fuzzy PI controller whose output increment is scaled by alpha(k).

    A second Sugeno-type fuzzy system computes alpha from the same normalized
    error and error increment used by the conventional fuzzy PI controller.
    """

    def __init__(
        self,
        Ke=1.5,
        Kde=8.0,
        Ku=0.08,
        alpha_min=0.2,
        alpha_max=1.2,
        u_min=-10.0,
        u_max=10.0,
    ):
        """Initialize controller scaling factors, alpha range, and limits."""
        # 继承常规模糊 PI 的 Ke、Kde、Ku、u 和 prev_error 等基础状态。
        super().__init__(Ke=Ke, Kde=Kde, Ku=Ku, u_min=u_min, u_max=u_max)
        # alpha_min/alpha_max 限制自整定因子的范围，防止调节过弱或过强。
        self.alpha_min = alpha_min
        self.alpha_max = alpha_max
        # alpha 初值设为 1，表示刚初始化时等价于常规模糊 PI。
        self.alpha = 1.0

    def reset(self):
        """Reset PI memory and the self-tuning factor."""
        super().reset()
        # 新仿真开始时恢复默认缩放，不继承上一轮仿真的 alpha。
        self.alpha = 1.0

    def compute_alpha(self, e_norm, de_norm):
        """Compute the Sugeno weighted-average self-tuning factor."""
        # alpha 子系统使用与主模糊 PI 相同的两个输入：e_norm 和 de_norm。
        e_memberships = fuzzify(e_norm)
        de_memberships = fuzzify(de_norm)

        weighted_sum = 0.0
        strength_sum = 0.0
        # Sugeno 推理：每条规则输出一个数值 alpha_i，而不是输出语言变量。
        for e_index, e_label in enumerate(FUZZY_LABELS):
            for de_index, de_label in enumerate(FUZZY_LABELS):
                strength = min(e_memberships[e_label], de_memberships[de_label])
                if strength <= 0.0:
                    continue
                # 累加 strength_i * alpha_i。
                weighted_sum += strength * ALPHA_RULE_TABLE[e_index][de_index]
                strength_sum += strength

        if strength_sum == 0.0:
            # 防御性返回：没有规则被激活时，不改变主控制器增益。
            return 1.0
        # 加权平均后再裁剪到允许范围。
        return clip(weighted_sum / strength_sum, self.alpha_min, self.alpha_max)

    def compute(self, reference, output, dt):
        """Compute the saturated self-tuned control input."""
        del dt
        # 前半部分与常规模糊 PI 相同：计算误差、误差变化并归一化。
        error = reference - output
        delta_error = error - self.prev_error

        e_norm = clip(self.Ke * error, -1.0, 1.0)
        de_norm = clip(self.Kde * delta_error, -1.0, 1.0)
        # 主模糊 PI 给出基础控制增量方向和大小。
        du_norm = self.infer_du_norm(e_norm, de_norm)
        # 额外的自整定模糊系统给出在线增益 alpha(k)。
        self.alpha = self.compute_alpha(e_norm, de_norm)

        # 与常规模糊 PI 的唯一区别：控制增量被 alpha(k) 动态缩放。
        self.u = clip(
            self.u + self.alpha * self.Ku * du_norm,
            self.u_min,
            self.u_max,
        )
        self.prev_error = error
        return self.u
