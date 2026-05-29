"""Small fuzzy-logic helper functions used by the controllers."""

# 7 个模糊语言变量的中心值。所有输入和输出模糊变量都定义在 [-1, 1]。
# NB/NM/NS 表示负大/负中/负小，ZE 表示零，PS/PM/PB 表示正小/正中/正大。
FUZZY_CENTERS = {
    "NB": -1.0,
    "NM": -2.0 / 3.0,
    "NS": -1.0 / 3.0,
    "ZE": 0.0,
    "PS": 1.0 / 3.0,
    "PM": 2.0 / 3.0,
    "PB": 1.0,
}

# 保持标签顺序非常重要：控制规则表的行列顺序依赖这个列表。
FUZZY_LABELS = list(FUZZY_CENTERS.keys())


def clip(value, lower, upper):
    """Clip value into [lower, upper]."""
    # 模糊控制器输入需要限制在论域 [-1, 1]；
    # 控制输入 u 也需要限制在执行器允许范围内。
    return max(lower, min(upper, value))


def triangular_mf(x, a, b, c):
    """Evaluate a triangular or shoulder membership function.

    If a == b, the function is treated as a left-shoulder set. If b == c, it
    is treated as a right-shoulder set.
    """
    # 左肩型：NB 使用这种形式。x 小于中心时隶属度保持为 1，
    # 然后向右线性下降到 0。
    if a == b:
        if x <= b:
            return 1.0
        if x >= c:
            return 0.0
        return (c - x) / (c - b)

    # 右肩型：PB 使用这种形式。x 大于中心时隶属度保持为 1，
    # 从左侧线性上升到中心。
    if b == c:
        if x >= b:
            return 1.0
        if x <= a:
            return 0.0
        return (x - a) / (b - a)

    # 普通三角形隶属函数：a 和 c 是左右端点，b 是峰值位置。
    if x <= a or x >= c:
        return 0.0
    if x == b:
        return 1.0
    if x < b:
        return (x - a) / (b - a)
    return (c - x) / (c - b)


def fuzzify(x):
    """Fuzzify a scalar in [-1, 1] into the seven linguistic memberships."""
    # 先裁剪到模糊变量论域，避免超过 [-1, 1] 后所有隶属度都为 0。
    x = clip(x, -1.0, 1.0)
    labels = FUZZY_LABELS
    centers = FUZZY_CENTERS
    memberships = {}

    for index, label in enumerate(labels):
        center = centers[label]
        if index == 0:
            # 最左侧 NB 用左肩型函数，覆盖 x = -1 的边界情况。
            right = centers[labels[index + 1]]
            memberships[label] = triangular_mf(x, center, center, right)
        elif index == len(labels) - 1:
            # 最右侧 PB 用右肩型函数，覆盖 x = 1 的边界情况。
            left = centers[labels[index - 1]]
            memberships[label] = triangular_mf(x, left, center, center)
        else:
            # 中间语言变量使用标准三角形隶属函数。
            left = centers[labels[index - 1]]
            right = centers[labels[index + 1]]
            memberships[label] = triangular_mf(x, left, center, right)

    return memberships


def defuzzify_weighted_average(rule_outputs, strengths):
    """Defuzzify linguistic rule outputs using center weighted average."""
    # 加权平均法：sum(strength_i * center_i) / sum(strength_i)。
    # 这里 rule_outputs 是语言变量名称，例如 "NS"、"ZE"、"PM"。
    strength_sum = sum(strengths)
    if strength_sum == 0.0:
        # 理论上 fuzzify 后至少会有一个非零隶属度；这里作为防御性处理。
        return 0.0

    weighted_sum = sum(
        strength * FUZZY_CENTERS[output_label]
        for output_label, strength in zip(rule_outputs, strengths)
    )
    return weighted_sum / strength_sum
