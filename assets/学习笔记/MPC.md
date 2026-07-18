# MPC 控制算法学习笔记
>由于本题第三问是设计一个MPC控制器，故本学习笔记主要结合第三问进行叙述

MPC（Model Predictive Control，模型预测控制）是一类基于系统模型进行在线优化的控制方法。它的核心思想是：在每个控制时刻，根据当前状态预测未来一段时间内系统的运动，并求解一个带约束的优化问题，得到未来一串控制输入；实际执行时只施加第一个控制输入，然后在下一时刻重新测量状态、重新预测、重新优化。

## 1. MPC 的基本思想

MPC 的控制过程可以概括为三步：

1. **预测**：利用系统模型，从当前状态出发预测未来 $N$ 步状态。
2. **优化**：在未来 $N$ 步内寻找最优控制序列，使状态接近目标，同时满足约束。
3. **滚动执行**：只执行最优控制序列的第一个控制量，下一时刻重新测量并再次优化。

![MPC 滚动时域控制示意图](../../assets/images/mpc-receding-horizon.svg)

## 2. 为什么需要状态空间(回答第三问的问题)

控制算法必须知道系统“现在处于什么状态”。对于简单系统，可能只看一个输出量就够；但对于像题目中倒立摆这样的动态系统，只知道位置或角度是不够的，还必须知道速度、角速度等动态信息。

状态空间模型用一组状态变量描述系统：

$$
x=
\begin{bmatrix}
x_1\\
x_2\\
\vdots\\
x_n
\end{bmatrix}
$$

控制输入为：

$$
u=
\begin{bmatrix}
u_1\\
u_2\\
\vdots\\
u_m
\end{bmatrix}
$$

连续时间状态空间模型一般写为：

$$
\dot{x}(t)=f(x(t),u(t))
$$

输出方程为：

$$
y(t)=h(x(t),u(t))
$$

如果系统是线性的，则可以写成：

$$
\dot{x}(t)=Ax(t)+Bu(t)
$$

$$
y(t)=Cx(t)+Du(t)
$$

其中：

- $x$：状态向量
- $u$：控制输入
- $y$：系统输出
- $A$：状态矩阵，描述状态之间的自然演化
- $B$：输入矩阵，描述控制输入如何影响状态
- $C$：输出矩阵，描述哪些状态被观测或作为输出
- $D$：输入到输出的直接传递矩阵

### 2.1 倒立摆的状态空间定义

本项目中的倒立摆状态定义为：

$$
x=
\begin{bmatrix}
y\\
\theta\\
\dot{y}\\
\dot{\theta}
\end{bmatrix}
$$

其中：

- $y$：小车水平位移，单位 m。
- $\theta$：摆杆相对竖直向上的角度，单位 rad，项目中顺时针为正。
- $\dot{y}$：小车水平速度，单位 m/s。
- $\dot{\theta}$：摆杆角速度，单位 rad/s。

控制输入为小车水平推力：

$$
u=F
$$


目标平衡点为：

$$
x_{\mathrm{ref}}=
\begin{bmatrix}
0\\
0\\
0\\
0
\end{bmatrix}
$$

含义是小车位于原点、摆杆竖直向上、小车速度为零、摆杆角速度为零。

### 2.2 倒立摆非线性动力学模型

项目中使用的倒立摆动力学方程为：(相关推导过程见`/assets/推导过程`)

$$
\begin{cases}
(I+mL^2)\ddot{\theta}
=
mgL\sin\theta
-
mL\cos\theta\,\ddot{y}, \\[6pt]

(M+m)\ddot{y}
+
mL\cos\theta\,\ddot{\theta}
-
mL\sin\theta\,\dot{\theta}^{2}
+
k\dot{y}
=
F.
\end{cases}
$$

参数含义：

- $M$：小车质量
- $m$：摆杆质量
- $L$：摆杆质心到支点距离
- $I$：摆杆绕质心转动惯量
- $k$：小车阻尼系数
- $g$：重力加速度
- $F$：小车水平推力

为了写成状态空间形式，需要解出 $\ddot{y}$ 和 $\ddot{\theta}$。

令：

$$
A=I+mL^2,\qquad B=mL
$$

由第一式可得：

$$
\ddot{\theta}=\frac{mgL\sin\theta-B\cos\theta\,\ddot{y}}{A}
$$

代入第二式：

$$
(M+m)\ddot{y}
+B\cos\theta
\frac{mgL\sin\theta-B\cos\theta\,\ddot{y}}{A}
-B\sin\theta\,\dot{\theta}^2
+k\dot{y}
=F
$$

整理得到：

$$
\left(M+m-\frac{B^2\cos^2\theta}{A}\right)\ddot{y}
=
F
+B\sin\theta\,\dot{\theta}^2
-k\dot{y}
-\frac{B\cos\theta\,mgL\sin\theta}{A}
$$

因此：

$$
\ddot{y}
=
\frac{
F+B\sin\theta\,\dot{\theta}^2-k\dot{y}
-\frac{B\cos\theta\,mgL\sin\theta}{A}
}{
M+m-\frac{B^2\cos^2\theta}{A}
}
$$

再回代得到：

$$
\ddot{\theta}
=
\frac{mgL\sin\theta-B\cos\theta\,\ddot{y}}{A}
$$

于是连续时间非线性状态方程为：

$$
\dot{x}
=
f(x,u)
=
\begin{bmatrix}
\dot{y}\\
\dot{\theta}\\
\ddot{y}\\
\ddot{\theta}
\end{bmatrix}
$$

其中 $\ddot{y}$ 和 $\ddot{\theta}$ 由上面的非线性表达式计算。

### 2.3 平衡点线性化

在直立平衡点附近：

$$
\theta\approx 0,\qquad \sin\theta\approx\theta,\qquad \cos\theta\approx 1
$$

并忽略 $\dot{\theta}^2$ 等二阶小量。原系统可近似为：

$$
\begin{cases}
(I+mL^2)\ddot{\theta}
=
mgL\theta
-
mL\ddot{y}, \\[6pt]
(M+m)\ddot{y}
+
mL\ddot{\theta}
+
k\dot{y}
=
F.
\end{cases}
$$

继续令：

$$
A=I+mL^2,\qquad B=mL,\qquad M_t=M+m
$$

定义：

$$
\Delta=A M_t-B^2
$$

联立消元得到：

$$
\ddot{y}
=
\frac{-Ak\dot{y}+BmgL\theta}{\Delta}
+
\frac{A}{\Delta}F
$$

$$
\ddot{\theta}
=
\frac{M_tmgL\theta+Bk\dot{y}}{\Delta}
-
\frac{B}{\Delta}F
$$

所以线性状态空间模型为：

$$
\dot{x}=A_cx+B_cu
$$

其中：

$$
A_c=
\begin{bmatrix}
0&0&1&0\\
0&0&0&1\\
0&\frac{BmgL}{\Delta}&-\frac{Ak}{\Delta}&0\\
0&\frac{M_tmgL}{\Delta}&\frac{Bk}{\Delta}&0
\end{bmatrix}
$$

$$
B_c=
\begin{bmatrix}
0\\
0\\
\frac{A}{\Delta}\\
-\frac{B}{\Delta}
\end{bmatrix}
$$

这个线性模型适合在平衡点附近设计线性 MPC 或 LQR。如果希望处理较大角度和非线性约束，则应使用非线性 MPC。

## 3. MPC 的预测模型

给定当前状态 $x_0$ 和未来控制序列：

$$
U=
\begin{bmatrix}
u_0\\
u_1\\
\vdots\\
u_{N-1}
\end{bmatrix}
$$

MPC 使用模型递推预测未来状态：

$$
x_1=f_d(x_0,u_0)
$$

$$
x_2=f_d(x_1,u_1)
$$

$$
\cdots
$$

$$
x_N=f_d(x_{N-1},u_{N-1})
$$

其中 $N$ 是预测步长，也叫预测时域长度。若采样周期为 $T_s$，则预测时间范围为：

$$
T_{\mathrm{horizon}}=NT_s
$$

预测时域需要足够长，才能让优化器“看到”控制输入对未来状态的影响；但 $N$ 过大又会增加计算量。

## 4. MPC 的代价函数

MPC 通过最小化代价函数来决定什么是“最优控制”。常见二次型代价函数为：

$$
J=
\sum_{k=0}^{N-1}
\left[
(x_k-x_{\mathrm{ref}})^TQ(x_k-x_{\mathrm{ref}})
+
(u_k-u_{\mathrm{ref}})^TR(u_k-u_{\mathrm{ref}})
\right]
+
(x_N-x_{\mathrm{ref}})^TQ_f(x_N-x_{\mathrm{ref}})
$$

其中：

- $Q$：状态误差权重矩阵。
- $R$：控制输入权重矩阵。
- $Q_f$：终端状态权重矩阵。
- $x_{\mathrm{ref}}$：目标状态。
- $u_{\mathrm{ref}}$：目标输入，平衡点附近通常为 0。
- $N$：预测步长。

对于本项目倒立摆，状态误差为：

$$
x_k-x_{\mathrm{ref}}
=
\begin{bmatrix}
y_k\\
\theta_k\\
\dot{y}_k\\
\dot{\theta}_k
\end{bmatrix}
$$

可以选取对角权重：

$$
Q=
\begin{bmatrix}
q_y&0&0&0\\
0&q_\theta&0&0\\
0&0&q_{\dot{y}}&0\\
0&0&0&q_{\dot{\theta}}
\end{bmatrix}
$$

$$
R=
\begin{bmatrix}
r_F
\end{bmatrix}
$$

各权重的直观含义：

- $q_y$ 大：更重视小车回到原点。
- $q_\theta$ 大：更重视摆杆竖直稳定。
- $q_{\dot{y}}$ 大：更不希望小车高速运动。
- $q_{\dot{\theta}}$ 大：更不希望摆杆快速转动。
- $r_F$ 大：更不希望使用过大的推力，控制更温和。


## 5. MPC 的约束

MPC 的一个重要优势是可以显式处理约束。

### 5.1 输入约束

小车推力有限：

$$
F_{\min}\le F_k\le F_{\max}
$$

写成控制输入约束：

$$
u_{\min}\le u_k\le u_{\max}
$$

### 5.2 状态约束

例如小车轨道长度有限：

$$
y_{\min}\le y_k\le y_{\max}
$$

摆杆角度不能太大：

$$
\theta_{\min}\le \theta_k\le \theta_{\max}
$$

速度也可以加限制：

$$
\dot{y}_{\min}\le\dot{y}_k\le\dot{y}_{\max}
$$

$$
\dot{\theta}_{\min}\le\dot{\theta}_k\le\dot{\theta}_{\max}
$$

### 5.3 软约束

如果某些约束过于严格，可能导致优化问题无解。可以引入松弛变量 $\epsilon$：

$$
\theta_{\min}-\epsilon\le \theta_k\le \theta_{\max}+\epsilon
$$

$$
\epsilon\ge 0
$$

并在代价函数中惩罚松弛变量：

$$
J_{\mathrm{soft}}=J+\rho\epsilon^2
$$

这样优化器在实在无法满足约束时，可以轻微违反约束，但会付出很大代价。


## 6. 标准 MPC 优化问题

综合模型、代价函数和约束，离散 MPC 可以写成：

$$
\begin{aligned}
\min_{x_0,\ldots,x_N,u_0,\ldots,u_{N-1}}\quad
&
\sum_{k=0}^{N-1}
\left[
(x_k-x_{\mathrm{ref}})^TQ(x_k-x_{\mathrm{ref}})
+
(u_k-u_{\mathrm{ref}})^TR(u_k-u_{\mathrm{ref}})
\right]\\
&+
(x_N-x_{\mathrm{ref}})^TQ_f(x_N-x_{\mathrm{ref}})
\\[4pt]
\mathrm{s.t.}\quad
&
x_{k+1}=f_d(x_k,u_k),\qquad k=0,\ldots,N-1
\\
&
x_0=x_{\mathrm{measured}}
\\
&
u_{\min}\le u_k\le u_{\max}
\\
&
x_{\min}\le x_k\le x_{\max}
\end{aligned}
$$

其中 $x_0=x_{\mathrm{measured}}$ 表示优化问题的初始状态必须等于当前测量状态。

每次求解后得到：

$$
U^\star=
\{u_0^\star,u_1^\star,\ldots,u_{N-1}^\star\}
$$

实际只执行：

$$
u(t)=u_0^\star
$$

下一采样时刻重新测量状态并再次求解。


## 7. 线性 MPC 与非线性 MPC

### 7.1 线性 MPC

若使用线性离散模型：

$$
x_{k+1}=A_dx_k+B_du_k
$$

并使用二次型代价、线性约束，则 MPC 问题通常是 QP（Quadratic Programming，二次规划）：

$$
\min \frac{1}{2}z^THz+g^Tz
$$

$$
\mathrm{s.t.}\quad l\le Cz\le u
$$

线性 MPC 的优点：

- 求解速度快。
- 数值稳定性较好。
- 工程实现相对简单。

缺点：

- 只在平衡点附近模型准确。
- 对大角度倒立摆运动效果有限。

### 7.2 非线性 MPC

若使用非线性模型：

$$
x_{k+1}=f_d(x_k,u_k)
$$

则优化问题一般是 NLP（Nonlinear Programming，非线性规划）。

非线性 MPC 的优点：

- 可以直接使用真实非线性动力学。
- 对较大角度、强非线性运动更准确。
- 更适合倒立摆这类非线性系统。

缺点：

- 计算量更大。
- 需要更好的初值和求解器配置。
- 实时性要求更高。

acados 支持非线性模型、自动代码生成和实时优化，因此适合本项目后续实现 C/C++ 可执行程序。

