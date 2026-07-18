# LQR 控制算法学习笔记

LQR（Linear Quadratic Regulator，线性二次型调节器）是一种经典的最优控制方法。它用于线性系统，通过最小化“状态偏离目标的代价”和“控制输入能量的代价”，求出一个最优状态反馈控制律。


## 1. LQR 的基本思想

LQR 要解决的问题是：对于一个线性系统，如何选择控制输入 $u$，让系统状态 $x$ 尽快回到目标点，同时又不要使用过大的控制量。

线性系统写作：

$$
\dot{x}=Ax+Bu
$$

LQR 设计一个状态反馈控制律：

$$
u=-Kx
$$

如果目标状态不是零，而是 $x_{\mathrm{ref}}$，则通常写成：

$$
u=-K(x-x_{\mathrm{ref}})+u_{\mathrm{ref}}
$$

其中：

- $x$：系统状态。
- $u$：控制输入。
- $K$：LQR 反馈增益矩阵。
- $x_{\mathrm{ref}}$：目标状态。
- $u_{\mathrm{ref}}$：目标平衡输入。


## 2. LQR 的二次型代价函数

LQR 中的“Q”和“R”来自二次型代价函数。

连续时间无限时域 LQR 的目标是最小化：

$$
J=\int_0^\infty
\left(
x(t)^TQx(t)+u(t)^TRu(t)
\right)dt
$$

其中：

- $x^TQx$：状态偏离目标的代价。
- $u^TRu$：控制输入能量的代价。
- $Q$：状态权重矩阵，通常半正定。
- $R$：控制权重矩阵，必须正定。


## 3. Riccati 方程与反馈增益

LQR 的目标是找到最优控制律：

$$
u=-Kx
$$

对于连续时间无限时域 LQR，反馈增益为：

$$
K=R^{-1}B^TP
$$

其中 $P$ 是连续代数 Riccati 方程（CARE）的正定解：

$$
A^TP+PA-PBR^{-1}B^TP+Q=0
$$

将 $K$ 代入闭环系统：

$$
\dot{x}=Ax+B(-Kx)
$$

得到：

$$
\dot{x}=(A-BK)x
$$

如果 $A-BK$ 的所有特征值实部都小于 0，则闭环系统渐近稳定。

这就是 LQR 的核心：通过解 Riccati 方程，得到一个能在二次型代价意义下最优的状态反馈矩阵 $K$。


## 4. 离散时间 LQR

数字控制器按固定采样周期 $T_s$ 运行，因此实际实现时常使用离散模型：

$$
x_{k+1}=A_dx_k+B_du_k
$$

离散无限时域 LQR 的代价函数为：

$$
J=\sum_{k=0}^{\infty}
\left(
x_k^TQx_k+u_k^TRu_k
\right)
$$

最优控制律为：

$$
u_k=-Kx_k
$$

反馈增益：

$$
K=(R+B_d^TPB_d)^{-1}B_d^TPA_d
$$

其中 $P$ 满足离散代数 Riccati 方程（DARE）：

$$
P=A_d^TPA_d
-A_d^TPB_d(R+B_d^TPB_d)^{-1}B_d^TPA_d
+Q
$$

离散闭环系统为：

$$
x_{k+1}=(A_d-B_dK)x_k
$$

如果 $A_d-B_dK$ 的所有特征值模长都小于 1，则离散闭环系统稳定。

## 5. 连续模型离散化

若已经得到连续模型：

$$
\dot{x}=A_cx+B_cu
$$

需要先离散化成：

$$
x_{k+1}=A_dx_k+B_du_k
$$

### 5.1 前向欧拉离散化

简单近似为：

$$
A_d=I+T_sA_c
$$

$$
B_d=T_sB_c
$$

欧拉法实现简单，但采样周期较大时精度不高。

### 5.2 精确离散化

对线性系统，精确离散化为：

$$
A_d=e^{A_cT_s}
$$

$$
B_d=\int_0^{T_s}e^{A_c\tau}B_c\,d\tau
$$

工程中可以通过矩阵指数计算：

$$
\exp\left(
\begin{bmatrix}
A_c&B_c\\
0&0
\end{bmatrix}T_s
\right)
=
\begin{bmatrix}
A_d&B_d\\
0&I
\end{bmatrix}
$$


## 6. 总结

LQR 是一种基于线性状态空间模型和二次型代价函数的最优状态反馈控制方法。它的核心问题是：

$$
\min_u
\int_0^\infty
\left(
x^TQx+u^TRu
\right)dt
$$

对于连续系统：

$$
\dot{x}=Ax+Bu
$$

最优控制律为：

$$
u=-Kx
$$

其中：

$$
K=R^{-1}B^TP
$$

$P$ 满足 Riccati 方程：

$$
A^TP+PA-PBR^{-1}B^TP+Q=0
$$

LQR 介于 PID 和 MPC 之间：它比 PID 更依赖模型、更系统化；比 MPC 更简单、更快，但不能显式处理复杂约束，也主要适用于平衡点附近的线性化控制。
