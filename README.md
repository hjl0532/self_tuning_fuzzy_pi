# Simplified Self-Tuning Fuzzy PI Control

本项目用于课堂讲解一个简化版的“二阶过程的自整定模糊 PI 控制”仿真实例。思想参考 Rajani K. Mudi 和 Nikhil R. Pal 在 IEEE Transactions on Fuzzy Systems, 1999 发表的论文 “A Robust Self-Tuning Scheme for PI- and PD-Type Fuzzy Controllers”。

注意：本项目是对论文思想的教学化、简化复现，不是对原论文所有实验、对象和参数的逐项复现。

## 1. 项目背景

模糊 PI 控制器常用于无法精确建模或希望以规则形式描述控制经验的系统。常规模糊 PI 控制器通过误差 `e` 和误差变化量 `de` 推理得到控制增量 `du`，再累加得到控制输入 `u`。

自整定模糊 PI 控制器在此基础上增加在线调整因子 `alpha(k)`。当误差较大时，`alpha` 增大，使控制更积极；当系统接近目标值时，`alpha` 减小，使控制动作更温和，从而降低超调和误差积分指标。

## 2. 被控对象模型

仿真对象为二阶系统：

```text
G(s) = 1 / (s^2 + 2s + 1)
```

对应时域方程：

```text
y'' + 2y' + y = u
```

令：

```text
x1 = y
x2 = y'
```

得到状态空间模型：

```text
x1' = x2
x2' = -x1 - 2x2 + u
```

代码中使用 RK4 方法进行离散时间仿真，默认参数为：

```python
dt = 0.01
t_final = 20.0
reference = 1.0
x0 = [0.0, 0.0]
u_min = -10.0
u_max = 10.0
```

## 3. 常规模糊 PI 控制原理

控制器输入为：

```text
e(k) = r(k) - y(k)
de(k) = e(k) - e(k-1)
```

归一化后：

```text
e_norm = Ke * e(k)
de_norm = Kde * de(k)
```

并限制在 `[-1, 1]`。模糊推理输出归一化控制增量 `du_norm`：

```text
du(k) = Ku * du_norm
u(k) = u(k-1) + du(k)
```

控制器类中的参考默认参数：

```python
Ke = 1.5
Kde = 8.0
Ku = 0.08
```

本项目的 `main.py` 为了让该简化二阶对象呈现更适合课堂观察的响应，集中使用了较温和的一组仿真参数：

```python
KE = 1.0
KDE = 10.0
KU = 0.0055
```

## 4. 自整定模糊 PI 控制原理

自整定控制器使用同一个模糊 PI 推理核心，但增加在线调整因子：

```text
du(k) = alpha(k) * Ku * du_norm
u(k) = u(k-1) + du(k)
```

`alpha(k)` 由另一个 Sugeno 型模糊系统根据 `e_norm` 和 `de_norm` 生成，默认范围为：

```python
alpha_min = 0.2
alpha_max = 1.2
```

规则含义：

- 误差绝对值越大，`alpha` 越大。
- 误差接近零时，`alpha` 越小。
- `e` 和 `de` 同号时，误差有变大趋势，适当增大 `alpha`。
- `e` 和 `de` 异号时，误差有减小趋势，适当减小 `alpha`，降低超调风险。

## 5. 模糊规则表说明

输入 `e_norm`、`de_norm` 和输出 `du_norm` 均使用 7 个语言变量：

```text
NB, NM, NS, ZE, PS, PM, PB
```

其中心均匀分布在 `[-1, 1]`：

```python
NB = -1.0
NM = -2/3
NS = -1/3
ZE = 0.0
PS = 1/3
PM = 2/3
PB = 1.0
```

常规模糊 PI 的规则表为：

```text
          de
        NB   NM   NS   ZE   PS   PM   PB
e NB    NB   NB   NB   NM   NM   NS   ZE
e NM    NB   NB   NM   NM   NS   ZE   PS
e NS    NB   NM   NM   NS   ZE   PS   PM
e ZE    NM   NM   NS   ZE   PS   PM   PM
e PS    NM   NS   ZE   PS   PM   PM   PB
e PM    NS   ZE   PS   PM   PM   PB   PB
e PB    ZE   PS   PM   PM   PB   PB   PB
```

自整定 `alpha` 的 Sugeno 数值规则表为：

```text
          de
        NB    NM    NS    ZE    PS    PM    PB
e NB   1.2   1.2   1.1   1.0   0.8   0.6   0.5
e NM   1.2   1.1   1.0   0.9   0.7   0.6   0.5
e NS   1.0   0.9   0.8   0.7   0.6   0.5   0.4
e ZE   0.8   0.7   0.6   0.4   0.6   0.7   0.8
e PS   0.4   0.5   0.6   0.7   0.8   0.9   1.0
e PM   0.5   0.6   0.7   0.9   1.0   1.1   1.2
e PB   0.5   0.6   0.8   1.0   1.1   1.2   1.2
```

推理过程：

1. 对 `e_norm` 和 `de_norm` 计算隶属度。
2. 每条规则的激活强度为两个输入隶属度的最小值。
3. 常规模糊 PI 用输出语言变量中心加权平均解模糊。
4. `alpha` 用数值后件加权平均得到。

## 6. 项目结构

```text
self_tuning_fuzzy_pi/
├── main.py
├── README.md
├── requirements.txt
├── controllers/
│   ├── __init__.py
│   ├── fuzzy_pi.py
│   └── self_tuning_fuzzy_pi.py
├── simulation/
│   ├── __init__.py
│   ├── plant.py
│   ├── simulator.py
│   └── metrics.py
├── utils/
│   ├── __init__.py
│   ├── fuzzy_utils.py
│   └── plotting.py
└── results/
```

## 7. 运行方法

安装依赖：

```bash
pip install -r requirements.txt
```

运行仿真：

```bash
python main.py
```

## 8. 输出结果说明

运行后会在 `results/` 文件夹下生成：

```text
step_response.png
control_input.png
tracking_error.png
alpha_tuning.png
performance_metrics.csv
performance_metrics.md
```

其中：

- `step_response.png`：单位阶跃响应对比。
- `control_input.png`：控制输入对比。
- `tracking_error.png`：跟踪误差对比。
- `alpha_tuning.png`：自整定控制器的 `alpha(k)` 变化。
- `performance_metrics.csv`：性能指标表格。
- `performance_metrics.md`：Markdown 格式性能指标表格。

性能指标包括：

- Overshoot：超调量。
- Rise Time：10% 到 90% 上升时间。
- Settling Time：进入并保持在 2% 误差带内的调节时间。
- IAE：积分绝对误差。
- ITAE：积分时间绝对误差。

## 9. 如何调整参数

主要参数集中在 `main.py` 顶部：

```python
DT = 0.01
T_FINAL = 20.0
REFERENCE = 1.0
KE = 1.0
KDE = 10.0
KU = 0.0055
ALPHA_MIN = 0.2
ALPHA_MAX = 1.2
U_MIN = -10.0
U_MAX = 10.0
```

调参建议：

- 增大 `KU`：控制增量更大，响应可能更快，但更容易超调。
- 增大 `KE`：误差归一化更敏感，大误差阶段更容易激活强控制规则。
- 增大 `KDE`：误差变化对规则推理影响更强。
- 调整 `ALPHA_MIN`：改变接近稳态时自整定控制器的保守程度。
- 调整 `ALPHA_MAX`：改变大误差阶段自整定控制器的积极程度。

如果希望强化两种控制器的差异，可以优先微调 `KU`、`ALPHA_MIN` 和 `ALPHA_MAX`，但不需要改变整体控制结构。
