# FNN搭建案例：学习MMG的力与力矩残差

这是一个可以直接运行的教学案例，展示网络搭建、归一化、反向传播、Adam训练、验证集选模、保存、加载和推理。数据是独立生成的合成样本，不包含真实MMG仿真或实船测量；它对应已有方案的“等效力残差预训练”，没有实现多步动力学训练或闭环控制。

## 1. 输入、输出与网络结构

采用单桨单舵示例。特征顺序固定，不能交换列，也不能直接将双桨数据映射成单桨：

| 位置 | 特征 | 单位 |
| --- | --- | --- |
| 0 | 纵向对水速度 `u_water_mps` | m/s |
| 1 | 横向对水速度 `v_water_mps` | m/s |
| 2 | 转艏角速度 `r_radps` | rad/s |
| 3 | 实际舵角 `rudder_actual_rad` | rad |
| 4 | 实际单轴转速 `shaft_rps` | rev/s |

`shaft_rps`是本教学数据的字段，不是将现有采集协议的左右轴转速任取一侧重命名。30 kn约为15.433 m/s；实际舵角和转艏率若以度记录，必须先转弧度。

```mermaid
flowchart LR
    A[5个原始特征] --> B[训练集均值和标准差归一化]
    B --> C[全连接 5→32 + tanh]
    C --> D[全连接 32→32 + tanh]
    D --> E[全连接 32→3 + tanh]
    E --> F[乘各轴力和力矩尺度]
    F --> G[ΔX N / ΔY N / ΔN Nm]
    G --> H[与物理模型受力相加]
```

三层仿射变换：

```text
z  = (x - mean_train) / std_train
h1 = tanh(z  @ W1 + b1)       W1: 5×32
h2 = tanh(h1 @ W2 + b2)       W2: 32×32
q  = tanh(h2 @ W3 + b3)       W3: 32×3
Δτ = [sX, sY, sN] * q
```

共1347个参数，矩阵部分每次推理约1280次乘加。float32参数净存储约5.26 KiB，不含归一化、激活、运行时、OOD参考库或积分。这些是算术估计，不能据此断言目标板满足20 Hz。

隐藏层随机初始化，只有最后一层权重和偏置初始化为零，因此初始修正恰为零。不能把所有层置零。

## 2. 训练目标与损失

真实标签应在同一原点、坐标和单位下建立：

```text
目标力残差 = M × 实测/估计加速度 + 科氏等已知项 - 物理模型力 - 已知环境力
```

这里的M须保留实际耦合项；不能仅把每轴加速度分别乘一个猜测质量。若缺少可靠横荡观测或力残差标签，应先完善状态估计，或使用后续的可微多步状态损失，不应填零冒充真实标签。

本例用明确的人工非线性函数生成残差标签。教学尺度为 `[20000 N, 15000 N, 30000 N·m]`，不能作为目标船配置。网络预测无量纲q，目标归一化为 `y/SCALE`：

```text
L_data = sum_i,j w_j × (q_ij - y_ij / SCALE_j)^2 / (B × sum_j w_j)
L      = L_data + 1e-5 × (sum W1² + sum W2² + sum W3²)
w      = [1, 1, 2]
```

权重2仅用于演示提高艏摇通道权重，不是经过优化的工程参数。损失曲线和验证选模使用L_data；L2只用于训练正则。数据量6000，按4200/900/900划分训练、验证、测试；输入均值和标准差只从4200个训练样本计算。训练120轮，batch=128，Adam学习率0.002。

**仅因为样本独立合成，这里才随机划分。真实航次数据必须先按航次/日期/工况分组，再在各分区内生成标签和窗口，防止相邻帧泄漏。**

## 3. 运行NumPy版

从仓库根目录运行，需要NumPy；Matplotlib仅用于绘图，缺少它仍能完成训练和模型保存。

```bash
python3 control/examples/mmg_fnn/check_example.py
python3 control/examples/mmg_fnn/fnn_numpy.py --epochs 120 --out /tmp/mmg_fnn_numpy_case
```

输出：

- `model.npz`：权重、偏置、归一化统计、物理尺度、特征和输出字段顺序。
- `metrics.json`：测试集每通道RMSE、零残差对照、饱和率、示例输入与预测。
- `loss.csv`：每轮训练和验证误差。
- `training.png`：学习曲线与测试集预测散点图（有Matplotlib时）。

加载后推理：

```python
import sys
import numpy as np
sys.path.insert(0, "control/examples/mmg_fnn")
from fnn_numpy import FNN

model = FNN.load("/tmp/mmg_fnn_numpy_case/model.npz")
x = np.array([[15.43332, 0.2, 0.01, 0.05, 12.0]])
delta_tau = model.predict(x)[0]   # [ΔX(N), ΔY(N), ΔN(Nm)]
print(delta_tau)

# 对接已校准物理内核时：tau_hybrid = tau_physics + delta_tau
# 再由同一质量阵/动力学方程求状态导数；不要把delta_tau直接当舵令。
```

`forward()`展示矩阵乘法；`loss_and_grads()`展示链式求导；`train()`展示Adam更新与验证选模。数值梯度检查覆盖隐藏层和输出层，防止仅凭“loss下降”判断反向传播正确。

## 4. PyTorch版

`fnn_torch.py`使用相同数据、结构、归一化和尺度化损失，自动求导代替手写反向传播。需要NumPy及PyTorch，在已安装相应依赖的环境运行：

```bash
python3 control/examples/mmg_fnn/fnn_torch.py --epochs 120 --out /tmp/mmg_fnn_torch_case
```

选择尚不存在的输出目录。最佳验证模型保存为 `best.pt`，归一化和物理尺度注册为buffer随权重保存，重新加载后才计算测试误差。两个版本的数值精度和随机初始化不同，不能要求权重逐位相同。

网络核心为：

```python
nn.Sequential(
    nn.Linear(5, 32), nn.Tanh(),
    nn.Linear(32, 32), nn.Tanh(),
    nn.Linear(32, 3), nn.Tanh(),
)
```

模块组合与反向传播用法参照 [PyTorch网络搭建教程](https://docs.pytorch.org/tutorials/beginner/basics/buildmodel_tutorial.html)和[训练循环教程](https://docs.pytorch.org/tutorials/beginner/basics/optimization_tutorial.html)。

## 5. 本次实际运行结果

2026-11-10运行NumPy版120轮，测试集为900个合成样本：

| 通道 | 零残差对照RMSE | FNN残差RMSE |
| --- | ---: | ---: |
| ΔX | 3840.65 N | 215.89 N |
| ΔY | 2349.94 N | 158.34 N |
| ΔN | 6508.08 N·m | 318.05 N·m |

这些结果只证明模型学到了本例的人工映射，不能称为真实MMG精度改善。保存/加载预测逐值一致；18个中心差分梯度检查最大绝对误差约9.53e-12；非有限输入和中间溢出拒绝、零残差初始化、输出边界检查通过。PyTorch未安装，仅完成其语法检查，未运行PyTorch训练。

![合成案例训练与测试结果](../../../docs/mmg_vis_accuracy_research/mmg_fnn_implementation/fnn_example_results/training.png)

完整数值结果位于 `docs/mmg_vis_accuracy_research/mmg_fnn_implementation/fnn_example_results/`。

## 6. 换成真实船舶数据时

1. 校准并冻结目标船物理模型，固定模型原点、单位和版本。
2. 按航次划分数据，构造因果输入与可靠标签；替换 `make_dataset()`，并替换随机划分逻辑。
3. 用目标船数据确定输入有效域、残差尺度与训练权重；当前示例常数不用于部署。
4. 完成多步轨迹训练与留出航次评价，再加入经校准的OOD门控和异常回退。
5. 导出到目标实现后验证float32误差、最坏执行时间和完整预测支路预算。本例不接入U2A16实时任务。

tanh只保证残差有界，不保证方向或物理意义正确。本例检查数值有限性，但没有实现kNN OOD、多步积分或船舶运行包络。完整上下文见[MMG＋FNN实现文档](../../../docs/mmg_vis_accuracy_research/MMG_FNN高速船舶混合模型实现文档.md)。
