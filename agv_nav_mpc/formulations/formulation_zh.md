---
title: "模型预测控制的数学推导"
lang: zh-CN
---

# 线性化

给定如下非线性微分方程

$$
\dot{\boldsymbol{q}}(t) = \boldsymbol{f}(\boldsymbol{q}(t),\boldsymbol{v}(t)),
$$

其中 $\boldsymbol{f} : \mathbb{R}^{n_q} \to \mathbb{R}^{n_q}$, 则称 $\boldsymbol{q}^r(t) : \mathbb{R}_{+}
\to \mathbb{R}^{n_q}$ 为可行轨迹，条件是存在 $\boldsymbol{v}^r(t) : \mathbb{R}_{+} \to
\mathbb{R}^{n_u}$ 使得

$$
\dot{\boldsymbol{q}}^r(t) = \boldsymbol{f}(\boldsymbol{q}^r(t),\boldsymbol{v}^r(t)).
$$

如果$\boldsymbol{q}^r(t)$ "接近于" $\boldsymbol{q}(t)$, 则有（以下省略对 $t$ 的依赖关系以简化表述）

$$
\begin{aligned}
\boldsymbol{f}(\boldsymbol{q},\boldsymbol{v}) \approx \boldsymbol{f}(\boldsymbol{q}^r,\boldsymbol{v}^r) + 
\nabla_{q}\boldsymbol{f}(\boldsymbol{q}^r,\boldsymbol{v}^r)(\boldsymbol{q}-\boldsymbol{q}^r) + \nabla_v\boldsymbol{f}(\boldsymbol{q}^r,\boldsymbol{v}^r)(\boldsymbol{v}-\boldsymbol{v}^r), 
\end{aligned}
$$

其中 $\nabla_{q}\boldsymbol{f}(\boldsymbol{q}^r,\boldsymbol{v}^r)$ 表示 $\nabla_{q}\boldsymbol{f}(\boldsymbol{q},\boldsymbol{v})$ 在以下条件下的取值： $\boldsymbol{q} = \boldsymbol{q}^r$，且$\boldsymbol{v} = \boldsymbol{v}^r$ （同样的记法也适用于 $\nabla_v\boldsymbol{f}$）。 因此，

$$
\begin{aligned}
\dot{\boldsymbol{q}} - \dot{\boldsymbol{q}}^r = \boldsymbol{f}(\boldsymbol{q},\boldsymbol{v}) - \boldsymbol{f}(\boldsymbol{q}^r,\boldsymbol{v}^r)
\approx \nabla_{q}\boldsymbol{f}(\boldsymbol{q}^r,\boldsymbol{v}^r)(\boldsymbol{q}-\boldsymbol{q}^r) + \nabla_v\boldsymbol{f}(\boldsymbol{q}^r,\boldsymbol{v}^r)(\boldsymbol{v}-\boldsymbol{v}^r). 
\end{aligned}
$$

对于类汽车机器人， $\boldsymbol{q}^r(t) = (x^r(t),y^r(t),\theta^r(t),\phi^r(t))$，且$\boldsymbol{v}^r(t) = (v^r(t),\omega^r(t))$, 因此

$$
\nabla_{q}\boldsymbol{f}(\boldsymbol{q}^r,\boldsymbol{v}^r) = 
\left[
\begin{array}{cccc}
0 & 0 &-\sin(\theta^r)v^r &                 0  \\
0 & 0 & \cos(\theta^r)v^r &                 0  \\
0 & 0 &            0  & \frac{v^r}{l\cos(\phi^r)^2} \\
0 & 0 &            0  &                 0    
\end{array}
\right], \quad
\nabla_v\boldsymbol{f}(\boldsymbol{q}^r,\boldsymbol{v}^r) = 
\left[
\begin{array}{cc}
\cos(\theta^r)  &  0 \\
\sin(\theta^r)  &  0 \\
\frac{\tan(\phi^r)}{l} & 0 \\
0 & 1
\end{array}
\right]
$$

采用前向差分进行离散化，得到

$$
\begin{aligned}
\frac{\boldsymbol{q}_{k+1} - \boldsymbol{q}_k}{\Delta T} - \frac{\boldsymbol{q}_{k+1}^{r} - \boldsymbol{q}_k^{r}}{\Delta T} \approx 
\nabla_{q}\boldsymbol{f}(\boldsymbol{q}^r_k,\boldsymbol{v}^r_k)(\boldsymbol{q}_k-\boldsymbol{q}^r_k) + 
\nabla_v\boldsymbol{f}(\boldsymbol{q}^r_k,\boldsymbol{v}^r_k)(\boldsymbol{v}_k-\boldsymbol{v}^r_k). 
\end{aligned}
$$

$$
\begin{aligned}
\boldsymbol{q}_{k+1} - \boldsymbol{q}_{k+1}^{r} + \boldsymbol{q}_k^{r}  - \boldsymbol{q}_k \approx 
\Delta T\nabla_{q}\boldsymbol{f}(\boldsymbol{q}^r_k,\boldsymbol{v}^r_k)(\boldsymbol{q}_k-\boldsymbol{q}^r_k) + 
\Delta T\nabla_v\boldsymbol{f}(\boldsymbol{q}^r_k,\boldsymbol{v}^r_k)
(\boldsymbol{v}_k-\boldsymbol{v}^r_k). 
\end{aligned}
$$

$$
\begin{aligned}
\underbrace{\boldsymbol{q}_{k+1} - \boldsymbol{q}_{k+1}^{r}}_{\boldsymbol{x}_{k+1}} \approx 
\underbrace{\left(\Delta T\nabla_{q}\boldsymbol{f}(\boldsymbol{q}^r_k,\boldsymbol{v}^r_k) + \boldsymbol{I} \right)}_{\boldsymbol{A}_k}\underbrace{(\boldsymbol{q}_k-\boldsymbol{q}^r_k)}_{\boldsymbol{x}_k} + 
\underbrace{\Delta T\nabla_v\boldsymbol{f}(\boldsymbol{q}^r_k,\boldsymbol{v}^r_k)}_{\boldsymbol{B}_k}
\underbrace{(\boldsymbol{v}_k-\boldsymbol{v}^r_k)}_{\boldsymbol{u}_k}. 
\end{aligned}
$$

将近似等号写为等号，得到如下线性时变动力系统

$$
\begin{aligned}
\boldsymbol{x}_{k+1} = \boldsymbol{A}_{k}\boldsymbol{x}_k + \boldsymbol{B}_k\boldsymbol{u}_k, \quad k=0,\dots,D-1. 
\end{aligned}
$$

$$
\begin{aligned}
  \mathop{\mbox{最小化}} \:\: & \sum_{k=1}^{D}\boldsymbol{x}_k^T\boldsymbol{Q}_k\boldsymbol{x}_k + \sum_{k=0}^{D-1}\boldsymbol{u}_k^T\boldsymbol{R}_k\boldsymbol{u}_k  \\
  \mbox{约束条件} \ \ &  \boldsymbol{x}_{k+1} = \boldsymbol{A}_k\boldsymbol{x}_k + \boldsymbol{B}_k\boldsymbol{u}_k, \quad k = 0, \dots, D-1  \\
  & \boldsymbol{x}_0 \, \, \mbox{已知},  \\
  & \boldsymbol{G}_k\boldsymbol{x}_k \leq \boldsymbol{g}_k - \boldsymbol{G}_k\boldsymbol{\boldsymbol{q}_k^{r}}, \quad k = 1, \dots, D  \\
  & \boldsymbol{H}_k\boldsymbol{u}_k \leq \boldsymbol{h}_k - \boldsymbol{H}_k\boldsymbol{\boldsymbol{v}_k^{r}}, \quad k = 0, \dots, D-1 
\end{aligned}
$$

其中 $\boldsymbol{x}_k$（$k=1,\dots,D$），且$\boldsymbol{u}_k$（$k=0,\dots,D-1$） 为决策变量。 $\boldsymbol{Q}_k$（$k=1,\dots,D$） 用于惩罚状态偏差，且$\boldsymbol{R}_k$（$k=0,\dots,D-1$） 用于惩罚控制输入偏差。

# 稠密形式

令 $\boldsymbol{X} = (\boldsymbol{x}_1,\dots,\boldsymbol{x}_N)$, $\boldsymbol{U} = (\boldsymbol{u}_0,\dots,\boldsymbol{u}_{N-1})$, $\boldsymbol{Q} = \mbox{diag}(\boldsymbol{Q}_1,\dots,\boldsymbol{Q}_N)$，且$\boldsymbol{R} =
\mbox{diag}(\boldsymbol{R}_{0},\dots,\boldsymbol{R}_{N-1})$, 则目标函数可表示为（式（1））

$$
\begin{aligned}
J(\boldsymbol{X},\boldsymbol{U}) = \boldsymbol{X}^T\boldsymbol{Q}\boldsymbol{X} + \boldsymbol{U}^T\boldsymbol{R}\boldsymbol{U}. \tag{1}
\end{aligned}
$$

系统动力学可写为（式（2））

$$
\begin{aligned}
\boldsymbol{X} = \boldsymbol{S}\boldsymbol{x}_0 + \boldsymbol{T}\boldsymbol{U}, \tag{2}
\end{aligned}
$$

其中 $\boldsymbol{T}$ 为 Toeplitz 矩阵，且$\boldsymbol{S} = (\boldsymbol{A}_0, \: \boldsymbol{A}_1\boldsymbol{A}_0, \: \boldsymbol{A}_2\boldsymbol{A}_1\boldsymbol{A}_0, \: \dots, \: \boldsymbol{A}_{N-1}\dots\boldsymbol{A}_0)$.

例如，当 $D=3$ 时，有

$$
\begin{aligned}
\boldsymbol{x}_{1} &= {\boldsymbol{A}_{0}\boldsymbol{x}_0 + \boldsymbol{B}_0\boldsymbol{u}_0}  \\
\boldsymbol{x}_{2} &= \boldsymbol{A}_{1}\boldsymbol{x}_1 + \boldsymbol{B}_1\boldsymbol{u}_1  \\
&= \boldsymbol{A}_{1}(\boldsymbol{A}_{0}\boldsymbol{x}_0 + \boldsymbol{B}_0\boldsymbol{u}_0) + \boldsymbol{B}_1\boldsymbol{u}_1  \\
&= {\boldsymbol{A}_{1}\boldsymbol{A}_{0}\boldsymbol{x}_0 + \boldsymbol{A}_{1}\boldsymbol{B}_0\boldsymbol{u}_0 + \boldsymbol{B}_1\boldsymbol{u}_1}  \\
\boldsymbol{x}_{3} &= \boldsymbol{A}_{2}\boldsymbol{x}_2 + \boldsymbol{B}_2\boldsymbol{u}_2  \\
&= \boldsymbol{A}_{2}(\boldsymbol{A}_{1}\boldsymbol{A}_{0}\boldsymbol{x}_0 + \boldsymbol{A}_{1}\boldsymbol{B}_0\boldsymbol{u}_0 + \boldsymbol{B}_1\boldsymbol{u}_1) + \boldsymbol{B}_2\boldsymbol{u}_2  \\
& = {\boldsymbol{A}_{2}\boldsymbol{A}_{1}\boldsymbol{A}_{0}\boldsymbol{x}_0 + \boldsymbol{A}_{2}\boldsymbol{A}_{1}\boldsymbol{B}_0\boldsymbol{u}_0 + \boldsymbol{A}_{2}\boldsymbol{B}_1\boldsymbol{u}_1 + \boldsymbol{B}_2\boldsymbol{u}_2}  \\
\boldsymbol{x}_{4} &= \boldsymbol{A}_{3}\boldsymbol{x}_3 + \boldsymbol{B}_3\boldsymbol{u}_3  \\
&= \boldsymbol{A}_{3}(\boldsymbol{A}_{2}\boldsymbol{A}_{1}\boldsymbol{A}_{0}\boldsymbol{x}_0 + \boldsymbol{A}_{2}\boldsymbol{A}_{1}\boldsymbol{B}_0\boldsymbol{u}_0 + \boldsymbol{A}_{2}\boldsymbol{B}_1\boldsymbol{u}_1 + \boldsymbol{B}_2\boldsymbol{u}_2) + \boldsymbol{B}_3\boldsymbol{u}_3  \\
&= {\boldsymbol{A}_{3}\boldsymbol{A}_{2}\boldsymbol{A}_{1}\boldsymbol{A}_{0}\boldsymbol{x}_0 + \boldsymbol{A}_{3}\boldsymbol{A}_{2}\boldsymbol{A}_{1}\boldsymbol{B}_0\boldsymbol{u}_0 + \boldsymbol{A}_{3}\boldsymbol{A}_{2}\boldsymbol{B}_1\boldsymbol{u}_1 + \boldsymbol{A}_{3}\boldsymbol{B}_2\boldsymbol{u}_2 + \boldsymbol{B}_3\boldsymbol{u}_3}. 
\end{aligned}
$$

因此，

$$
\begin{aligned}
\underbrace{\left[\begin{array}{c} \boldsymbol{x}_1 \\ \boldsymbol{x}_2 \\ \boldsymbol{x}_3 \\ \boldsymbol{x}_4\end{array}\right]}_{\boldsymbol{X}} = 
\underbrace{\left[\begin{array}{c} 
    \boldsymbol{A}_0 \\ 
    \boldsymbol{A}_1\boldsymbol{A}_0 \\ 
    \boldsymbol{A}_2\boldsymbol{A}_1\boldsymbol{A}_0 \\ 
    \boldsymbol{A}_3\boldsymbol{A}_2\boldsymbol{A}_1\boldsymbol{A}_0 
  \end{array}\right]}_{\boldsymbol{S}}\boldsymbol{x}_0 + 
\underbrace{\left[\begin{array}{cccc} 
    \boldsymbol{B}_0 & \boldsymbol{0} & \boldsymbol{0} & \boldsymbol{0} \\ 
    \boldsymbol{A}_1\boldsymbol{B}_0 & \boldsymbol{B}_1 & \boldsymbol{0} & \boldsymbol{0} \\ 
    \boldsymbol{A}_2\boldsymbol{A}_1\boldsymbol{B}_0 & \boldsymbol{A}_2\boldsymbol{B}_1 & \boldsymbol{B}_2 & \boldsymbol{0} \\ 
    \boldsymbol{A}_3\boldsymbol{A}_2\boldsymbol{A}_1\boldsymbol{B}_0 & \boldsymbol{A}_3\boldsymbol{A}_2\boldsymbol{B}_1 & \boldsymbol{A}_3\boldsymbol{B}_2 & \boldsymbol{B}_3 
\end{array}\right]}_{\boldsymbol{T}}
\underbrace{\left[\begin{array}{c} \boldsymbol{u}_0 \\ \boldsymbol{u}_1 \\ \boldsymbol{u}_2 \\ \boldsymbol{u}_3 \end{array}\right]}_{\boldsymbol{U}} 
\end{aligned}
$$

利用式（2），从式（1）中消去 $\boldsymbol{X}$，可得

$$
\begin{aligned}
  J(\boldsymbol{U}) = (\boldsymbol{S}\boldsymbol{x}_0 + \boldsymbol{T}\boldsymbol{U})^T\boldsymbol{Q}(\boldsymbol{S}\boldsymbol{x}_0 + \boldsymbol{T}\boldsymbol{U}) + \boldsymbol{U}^T\boldsymbol{R}\boldsymbol{U} = 
  \boldsymbol{U}^T\underbrace{(\boldsymbol{T}^T\boldsymbol{Q}\boldsymbol{T}+\boldsymbol{R})}_{\boldsymbol{P}}\boldsymbol{U} + \boldsymbol{U}^T\underbrace{(2\boldsymbol{T}^T\boldsymbol{Q}\boldsymbol{S}\boldsymbol{x}_0)}_{\boldsymbol{p}}.
\end{aligned}
$$

约束 $\boldsymbol{G}\boldsymbol{X} \leq \boldsymbol{g}$ 变为 $\boldsymbol{G}\boldsymbol{T}\boldsymbol{U} \leq \boldsymbol{g} -
\boldsymbol{G}\boldsymbol{S}\boldsymbol{x}_0$. 因此，得到如下二次规划（QP）问题：

$$
\begin{aligned}
  \mathop{\mbox{最小化}}_{\boldsymbol{U}\in\mathbb{R}^{2D}} \:\: &  J(\boldsymbol{U}) = \boldsymbol{U}^T\boldsymbol{P}\boldsymbol{U} + \boldsymbol{U}^T\boldsymbol{p}  \\
  \mbox{约束条件} \ \ & 
  \left[\begin{array}{c}\boldsymbol{G}\boldsymbol{T} \\ \boldsymbol{H} \end{array}\right]\boldsymbol{U} \leq 
  \left[\begin{array}{c}\boldsymbol{g} - \boldsymbol{G}\boldsymbol{S}\boldsymbol{x}_0 \\  \boldsymbol{h}\end{array}\right]. 
\end{aligned}
$$

# 约束

## 速度上下界

速度的上下界为 $\boldsymbol{v}_{min} \le \boldsymbol{v} \le \boldsymbol{v}_{max}$. 线性化后得到 

$$
\boldsymbol{v}_{min} - \boldsymbol{v}_k^r \le \boldsymbol{v}_k - \boldsymbol{v}_k^r \le \boldsymbol{v}_{max} - \boldsymbol{v}_k^r
\quad
\mbox{或} 
\quad
\boldsymbol{v}_{min} - \boldsymbol{v}_k^r \le \boldsymbol{u}_k \le \boldsymbol{v}_{max} - \boldsymbol{v}_k^r,
$$

 其中 $k = 0..D-1$.

## 转向角上下界

该模型存在奇异点，其位置为 $\phi = \pi/2$. 为避开该奇异点，需要对 $\phi$ 施加显式的上下界约束。 加入这些约束的另一个原因是转向机构存在机械限位，不过测试车辆的转向极限大于 $\pi/2$. 考虑如下上下界 $\phi_{min} \le \phi \le \phi_{max}$ ，线性化后得到： 

$$
\boldsymbol{1}\phi_{min} - \begin{bmatrix} \phi^r_1\\ \vdots \\ \phi^r_{D} \end{bmatrix}
\le
\boldsymbol{G} \boldsymbol{X} 
\le 
\boldsymbol{1}\phi_{max} - \begin{bmatrix} \phi^r_1\\ \vdots \\ \phi^r_{D} \end{bmatrix},
\quad
\mbox{其中}
\quad
\boldsymbol{G} = 
\begin{bmatrix}
    0       & 0 & 0 & 1 &  \dots    & \boldsymbol{0}  & \boldsymbol{0}  & \boldsymbol{0}  & \boldsymbol{0} \\
    \vdots  &   &   &   &           &   &   &   & \vdots \\
    \boldsymbol{0} & \boldsymbol{0}  & \boldsymbol{0}  & \boldsymbol{0}  &  \dots    & 0 & 0 & 0 & 1\\
\end{bmatrix}.
$$

注意，由于 $\boldsymbol{T}$ 的结构，$\boldsymbol{G}\boldsymbol{T}$ 为常量，仅取决于采样周期 $\Delta T$: 

$$
\boldsymbol{G}\boldsymbol{T} = 
\begin{bmatrix}
    0       & \Delta T & 0      & 0         & \dots & 0         & 0 \\
    0       & \Delta T & 0      & \Delta T  &       & \vdots    & \vdots \\
    \vdots  & \vdots   & \vdots & \vdots    &       & 0         & 0 \\
    0       & \Delta T & 0      & \Delta T  & \dots & 0         & \Delta T\\
\end{bmatrix}.
$$

## 航向角上下界

航向角约束有助于避免相对参考轨迹产生过大的偏差。 其推导较为直接，与 $\phi$ 的上下界约束类似，但$\boldsymbol{G}\boldsymbol{T}$ 随时间变化。

## 位置的空间约束

可以直接处理，无需特殊操作。

## 加速度约束

车辆沿曲线轨迹行驶时，其加速度包含切向加速度和向心加速度两个分量。 可以分别对这两个加速度分量施加约束。

可以利用切向速度的差分估计切向加速度： $a_k^t = (v_k - v_{k-1})/\Delta T$, 其中 $k=0..D-1$，且$v_{-1}$ 为上一次迭代中实际施加的速度。 线性化系统的控制输入约束推导如下 

$$
\Delta T a^t_{min} - v_k^r + v_{k-1}^r 
\le 
(v_k - v_k^r) - (v_{k-1} - v_{k-1}^r)
\le
\Delta T a^t_{max} - v_k^r + v_{k-1}^r.
$$

 第一个约束对应于 $k=0$，其形式为 

$$
\Delta T a^t_{min} - v_0^r + v_{-1}
\le 
\begin{bmatrix} 1 & 0 \end{bmatrix} \boldsymbol{u}_0
\le
\Delta T a^t_{max} - v_0^r + v_{-1}.
$$

 其余约束的形式为 

$$
\boldsymbol{1} \Delta T a^t_{min} 
    - \begin{bmatrix} v_1^r \\ \vdots \\ v_{D-1}^r \end{bmatrix}
    + \begin{bmatrix} v_0^r \\ \vdots \\ v_{D-2}^r \end{bmatrix}
\le 
\boldsymbol{H}\boldsymbol{U}
\le
\boldsymbol{1}\Delta T a^t_{max}
    - \begin{bmatrix} v_1^r \\ \vdots \\ v_{D-1}^r \end{bmatrix}
    + \begin{bmatrix} v_0^r \\ \vdots \\ v_{D-2}^r \end{bmatrix},
$$

 其中 

$$
\boldsymbol{H} = 
\begin{bmatrix}
    -1      & 0      & 1      & 0      & \dots  & 0      & 0      & 0      & 0 \\
    0       & 0      & -1     & 0      & \dots  & 0      & 0      & 0      & 0 \\
    \vdots  & \vdots & \vdots & \vdots & \dots  & \vdots & \vdots & \vdots & \vdots \\
    0       & 0      & 0      & 0      & \dots  & -1     & 0      & 1      & 0 \\
\end{bmatrix}.
$$

向心加速度的大小可表示为 

$$
a^c = \frac{v^2}{R} = \lvert v\rvert \lvert\omega\rvert,
$$

 其中 $R$ 为曲线的曲率半径，且$\omega$ 为车辆的角速度。 假设曲率半径 $R = \lvert v^r\rvert/\lvert\omega^r\rvert$ 不随控制输入的变化而变化。 可以利用一个采样周期内参考航向角 $\theta$ 的变化量估计角速度。

由

$$
a^c_{max} = \frac{v^2 \lvert\omega^r\rvert}{\lvert v^r\rvert}
$$

 可以计算切向速度的上下界 

$$
v_{max} = \sqrt{\frac{a^c_{max} \lvert v^r\rvert}{\lvert\omega^r\rvert}},
\quad
v_{min} = -\sqrt{\frac{a^c_{max} \lvert v^r\rvert}{\lvert\omega^r\rvert}}.
$$

切向速度约束的离散形式为 

$$
-\sqrt{\frac{a^c_{max} \lvert v^r_k\rvert}{\lvert\omega^r_k\rvert}}
\le
v_k
\le
\sqrt{\frac{a^c_{max} \lvert v^r_k\rvert}{\lvert\omega^r_k\rvert}},
\quad
\mbox{其中}
\quad
\omega^r_k = \frac{\theta_{k+1}^r - \theta_{k}^r}{\Delta T},
\quad k = 0..D-1.
$$

减去参考速度后，得到线性化问题的控制输入约束： 

$$
-\sqrt{\frac{a^c_{max} \lvert v^r_k\rvert}{\lvert\omega^r_k\rvert}} - v^r_k
\le
u_k
\le
\sqrt{\frac{a^c_{max} \lvert v^r_k\rvert}{\lvert\omega^r_k\rvert}} - v^r_k,
\quad
\quad k = 0..D-1.
$$

$\omega^r$ 在车辆沿直线行驶时为零，此时不存在向心加速度。 因此，这些约束仅在以下条件下适用： $\omega^r_k \neq 0$.

注意，切向加速度的第一个约束，以及向心加速度的全部约束，均属于控制变量的上下界约束。

# 加入吸引项（尚未实现）

$$
\begin{aligned}
  \sum_{k=1}^{D}(\boldsymbol{q}_k - \boldsymbol{q}_k^r + \boldsymbol{q}_k^r - \boldsymbol{q}_k^d)^T\boldsymbol{D}_k(\boldsymbol{q}_k - \boldsymbol{q}_k^r + \boldsymbol{q}_k^r - \boldsymbol{q}_k^d) =  \\
  \sum_{k=1}^{D}(\boldsymbol{x}_k + \boldsymbol{q}_k^r - \boldsymbol{q}_k^d)^T\boldsymbol{D}_k(\boldsymbol{x}_k + \boldsymbol{q}_k^r - \boldsymbol{q}_k^d) =  \\
  \sum_{k=1}^{D}(\boldsymbol{x}_k + \boldsymbol{q}_k^{\Delta})^T\boldsymbol{D}_k(\boldsymbol{x}_k + \boldsymbol{q}_k^{\Delta}) =  \\
  \sum_{k=1}^{D}\left[\boldsymbol{x}_k^T\boldsymbol{D}_k\boldsymbol{x}_k + \boldsymbol{x}_k^T\underbrace{2\boldsymbol{D}_k\boldsymbol{q}_k^{\Delta}}_{\boldsymbol{d}_k} + 
    \underbrace{(\boldsymbol{q}_k^{\Delta})^T\boldsymbol{D}_k\boldsymbol{q}_k^{\Delta}}_{\mbox{常数}}\right]. 
\end{aligned}
$$

$$
\begin{aligned}
  \sum_{k=1}^{D}\boldsymbol{x}_k^T\boldsymbol{D}_k\boldsymbol{x}_k + \sum_{k=1}^{D}\boldsymbol{x}_k^T\boldsymbol{d}_k. 
\end{aligned}
$$

因此，在原目标函数中加入吸引项后，得到

$$
\begin{aligned}
  \sum_{k=1}^{D}\boldsymbol{x}_k^T\boldsymbol{Q}_k\boldsymbol{x}_k + \sum_{k=0}^{D-1}\boldsymbol{u}_k^T\boldsymbol{R}_k\boldsymbol{u}_k + 
  \sum_{k=1}^{D}\boldsymbol{x}_k^T\boldsymbol{D}_k\boldsymbol{x}_k + \sum_{k=1}^{D}\boldsymbol{x}_k^T\boldsymbol{d}_k. 
\end{aligned}
$$

等价地，可写为

$$
\begin{aligned}
  \sum_{k=1}^{D}\boldsymbol{x}_k^T(\boldsymbol{Q}_k + \boldsymbol{D}_k)\boldsymbol{x}_k + \sum_{k=0}^{D-1}\boldsymbol{u}_k^T\boldsymbol{R}_k\boldsymbol{u}_k + \sum_{k=1}^{D}\boldsymbol{x}_k^T\boldsymbol{d}_k. 
\end{aligned}
$$

因此，

$$
\begin{aligned}
J_d(\boldsymbol{X},\boldsymbol{U}) = \boldsymbol{X}^T(\boldsymbol{Q}+\boldsymbol{D})\boldsymbol{X} + \boldsymbol{U}^T\boldsymbol{R}\boldsymbol{U} + \boldsymbol{X}^T\boldsymbol{d}.
\end{aligned}
$$

$$
\begin{aligned}
  J_d(\boldsymbol{U}) &= (\boldsymbol{S}\boldsymbol{x}_0 + \boldsymbol{T}\boldsymbol{U})^T(\boldsymbol{Q}+\boldsymbol{D})(\boldsymbol{S}\boldsymbol{x}_0 + \boldsymbol{T}\boldsymbol{U}) + \boldsymbol{U}^T\boldsymbol{R}\boldsymbol{U} + 
  (\boldsymbol{S}\boldsymbol{x}_0 + \boldsymbol{T}\boldsymbol{U})^T\boldsymbol{d}  \\
  &= \boldsymbol{U}^T\boldsymbol{T}^T(\boldsymbol{Q}+\boldsymbol{D})\boldsymbol{T}\boldsymbol{U} + 
  2\boldsymbol{U}^T\boldsymbol{T}^T(\boldsymbol{Q}+\boldsymbol{D})\boldsymbol{S}\boldsymbol{x}_0 + 
  \boldsymbol{U}^T\boldsymbol{R}\boldsymbol{U} + \boldsymbol{U}^T\boldsymbol{T}^T\boldsymbol{d}  \\
  &= \boldsymbol{U}^T\left[\boldsymbol{T}^T(\boldsymbol{Q}+\boldsymbol{D})\boldsymbol{T}+\boldsymbol{R}\right]\boldsymbol{U} + 
  \boldsymbol{U}^T\left[\boldsymbol{T}^T(2(\boldsymbol{Q}+\boldsymbol{D})\boldsymbol{S}\boldsymbol{x}_0 + \boldsymbol{d})\right]. 
\end{aligned}
$$

上述推导省略了两个常数项。

$$
\begin{aligned}
  J_d(\boldsymbol{U}) = 
  \boldsymbol{U}^T\underbrace{\left[\boldsymbol{T}^T(\boldsymbol{Q}+\boldsymbol{D})\boldsymbol{T}+\boldsymbol{R}\right]}_{\boldsymbol{P}_d}\boldsymbol{U} + 
  \boldsymbol{U}^T\underbrace{\left[\boldsymbol{T}^T(2(\boldsymbol{Q}+\boldsymbol{D})\boldsymbol{S}\boldsymbol{x}_0+\boldsymbol{d})\right]}_{\boldsymbol{p}_d},
\end{aligned}
$$

$$
\begin{aligned}
  \mathop{\mbox{最小化}}_{\boldsymbol{U}\in\mathbb{R}^{2D}} \:\: &  J_d(\boldsymbol{U}) = \boldsymbol{U}^T\boldsymbol{P}_d\boldsymbol{U} + \boldsymbol{U}^T\boldsymbol{p}_d  \\
  \mbox{约束条件} \ \ & 
  \left[\begin{array}{c}\bar{\boldsymbol{G}} \\ \boldsymbol{H} \end{array}\right]\boldsymbol{U} \leq 
  \left[\begin{array}{c}\bar{\boldsymbol{g}} \\  \boldsymbol{h}\end{array}\right]. 
\end{aligned}
$$

- $\bar{\boldsymbol{G}} = \boldsymbol{G}\boldsymbol{T}$

- $\bar{\boldsymbol{g}} = \boldsymbol{g} - \boldsymbol{G}\boldsymbol{S}\boldsymbol{x}_0$

- $\boldsymbol{P}_d = \boldsymbol{T}^T(\boldsymbol{Q}+\boldsymbol{D})\boldsymbol{T}+\boldsymbol{R}$

- $\boldsymbol{p}_d = \boldsymbol{T}^T(2(\boldsymbol{Q}+\boldsymbol{D})\boldsymbol{S}\boldsymbol{x}_0+\boldsymbol{d})$

- $\boldsymbol{Q}$ 用于惩罚相对于参考状态轨迹 $\boldsymbol{q}_k^{r}$ 的偏差 ($k=1,\dots,D$)

- $\boldsymbol{R}$ 用于惩罚相对于参考控制轨迹 $\boldsymbol{v}_k^{r}$ 的偏差 ($k=0,\dots,D-1$)

- $\boldsymbol{D}$ 用于惩罚相对于目标状态 $\boldsymbol{q}_k^{d}$ 的偏差 ($k=1,\dots,D$)

目前考虑采用如下形式的 $\boldsymbol{q}_k^{d}$ ：

$$
\boldsymbol{q}_k^{d} = \left[\begin{array}{c} x^d_k \\ y^d_k \\ 0 \\ 0 \end{array} \right],
$$

原因是尚不清楚如何为 $\theta^d_k$，且$\phi^d_k$ 设定具有明确意义的值。

如果控制作用仅具有简单的上下界约束，则有

$$
\begin{aligned}
  \mathop{\mbox{最小化}}_{\boldsymbol{U}\in\mathbb{R}^{2D}} \:\: &  J_d(\boldsymbol{U}) = \boldsymbol{U}^T\boldsymbol{P}_d\boldsymbol{U} + \boldsymbol{U}^T\boldsymbol{p}_d  \\
  \mbox{约束条件} \ \ & 
  \bar{\boldsymbol{G}}\boldsymbol{U} \leq \bar{\boldsymbol{g}}  \\
  & \underline{\boldsymbol{v}} - \boldsymbol{v}_{k}^r \leq \boldsymbol{u}_k \leq \overline{\boldsymbol{v}} - \boldsymbol{v}_{k}^r, \quad k=0,\dots, D-1. 
\end{aligned}
$$

可以考虑令 $\underline{\boldsymbol{v}}$ 和 $\overline{\boldsymbol{v}}$ 随 $k$ 变化 （不过，为简化处理，当前实现将其视为常量）。

如果没有状态约束，则得到

$$
\begin{aligned}
  \mathop{\mbox{最小化}}_{\boldsymbol{U}\in\mathbb{R}^{2D}} \:\: &  J_d(\boldsymbol{U}) = \boldsymbol{U}^T\boldsymbol{P}_d\boldsymbol{U} + \boldsymbol{U}^T\boldsymbol{p}_d  \\
  \mbox{约束条件} \ \ 
  & \underline{\boldsymbol{v}} - \boldsymbol{v}_{k}^r \leq \boldsymbol{u}_k \leq \overline{\boldsymbol{v}} - \boldsymbol{v}_{k}^r, \quad k=0,\dots, D-1. 
\end{aligned}
$$

注意，真实的非线性模型可能会违反状态约束。

# 附录：原文件末尾的未编译推导草稿

译注：以下内容位于原文件的文档结束命令之后，不参与原文编译。为保留文件中的全部推导，译文将其作为附录收录；公式按原文保留。

递推关系 

$$
\begin{aligned}
\boldsymbol{x}_{k+1} = \boldsymbol{A}_k\boldsymbol{x}_k + \boldsymbol{B}_k\boldsymbol{x}_k, \quad k = 0, \dots, D-1
\end{aligned}
$$

 可以表示为 

$$
\begin{aligned}
\boldsymbol{E}_x\boldsymbol{z}_x + \boldsymbol{E}_u\boldsymbol{z}_u = \boldsymbol{e}, 
\end{aligned}
$$

 其中 

$$
\begin{aligned}
  \boldsymbol{E}_x &= 
  \left[\hspace{-0.05cm}
    \begin{array}{cccccc} 
      -\boldsymbol{I}    &  \boldsymbol{0}    &  \boldsymbol{0}  & \dots  & \boldsymbol{0}    & \boldsymbol{0}  \\
       \boldsymbol{A}_1 & -\boldsymbol{I}    &  \boldsymbol{0}  & \dots  & \boldsymbol{0}    & \boldsymbol{0}  \\
       \boldsymbol{0}    &  \boldsymbol{A}_2 & -\boldsymbol{I}  & \dots  & \boldsymbol{0}    & \boldsymbol{0}  \\
       \vdots     &  \vdots     &  \vdots   & \ddots & \vdots     & \vdots   \\
       \boldsymbol{0}    &  \boldsymbol{0}    &  \boldsymbol{0}  & \dots  & \boldsymbol{A}_{D-1} & -\boldsymbol{I} \\
    \end{array}
  \hspace{-0.05cm}\right],  \\
  \boldsymbol{E}_u &= 
  \left[\hspace{-0.05cm}
    \begin{array}{cccccc} 
      \boldsymbol{B}_{0} & \boldsymbol{0}    & \boldsymbol{0}    & \dots  & \boldsymbol{0} \\
      \boldsymbol{0}    & \boldsymbol{B}_{1} & \boldsymbol{0}    & \dots  & \boldsymbol{0} \\
      \boldsymbol{0}    & \boldsymbol{0}    & \boldsymbol{B}_{2} & \dots  & \boldsymbol{0} \\
      \vdots     & \vdots     &  \vdots    & \ddots & \vdots  \\
      \boldsymbol{0}    & \boldsymbol{0}    & \boldsymbol{0}    & \dots  & \boldsymbol{B}_{D-1} \\
    \end{array}
  \hspace{-0.05cm}\right], \quad \boldsymbol{e} = 
  \left[\hspace{-0.05cm}
    \begin{array}{c}
      -\boldsymbol{A}_0\boldsymbol{x}_0 \\ \boldsymbol{0} \\ \boldsymbol{0} \\ \vdots \\ \boldsymbol{0} 
    \end{array}
  \hspace{-0.05cm}\right]. 
\end{aligned}
$$

$$
\boldsymbol{z}_x = (\boldsymbol{x}_1,\dots,\boldsymbol{x}_D), \quad \boldsymbol{z}_u = (\boldsymbol{u}_0,\dots,\boldsymbol{u}_{D-1}).
$$

$$
\begin{aligned}
\mathop{\mbox{最小化}}_{\boldsymbol{z}_x,\, \boldsymbol{z}_u} \:\: & 
\left[\begin{array}{c} \boldsymbol{z}_x \\ \boldsymbol{z}_u \end{array}\right]^T
\left[\begin{array}{cc} \boldsymbol{H}_x & \boldsymbol{0} \\ \boldsymbol{0} & \boldsymbol{H}_u\end{array}\right]
\left[\begin{array}{c} \boldsymbol{z}_x \\ \boldsymbol{z}_u \end{array}\right], 
\end{aligned}
$$

$$
\boldsymbol{S} = \left[\begin{array}{c}\boldsymbol{A}_0 \\ \boldsymbol{A}_1\boldsymbol{A}_0 \\ \boldsymbol{A}_2\boldsymbol{A}_1\boldsymbol{A}_0 \\ \vdots \\ \boldsymbol{A}_{N-1}\dots\boldsymbol{A}_0 \end{array}\right].
$$


# 翻译与转换说明

本文根据本地 `formulation.tex` 全文翻译，保留原有推导顺序、符号及“尚未实现”的说明。附录来自原文件文档结束命令后的草稿。为适配 Markdown 和 Word，去除了装饰性方框与颜色，将自定义向量、范数命令转换为标准数学命令；正文中两处公式引用标为式（1）和式（2）。Word 中的公式使用可编辑的 Office Math 格式。

以下是原文已有的记号或推导问题，译文保留原式，未据此修改模型：

- 预测时域长度混用 $D$ 和 $N$；稠密形式的示例写为 $D=3$，实际展开至 $\boldsymbol{x}_4$。
- 原文将 $\boldsymbol{T}$ 称为 Toeplitz 矩阵；一般线性时变系统的该矩阵未必具有 Toeplitz 结构。
- 稠密目标函数的展开省略了与决策变量无关的常数项，原文仍使用等号连接。
- 线性化部分控制向量中的 $\omega$ 与向心加速度部分由航向角变化定义的 $\omega$ 含义可能不同，应结合模型实现区分。
- 附录第一条递推式中的输入项原写为 $\boldsymbol{B}_k\boldsymbol{x}_k$，与正文的 $\boldsymbol{B}_k\boldsymbol{u}_k$ 不一致；附录矩阵中的列数声明与部分行的实际列数亦不完全一致。

| 英文术语 | 中文译法 |
| --- | --- |
| linearization | 线性化 |
| admissible trajectory | 可行轨迹 |
| linear time-varying dynamical system | 线性时变动力系统 |
| dense formulation | 稠密形式 |
| quadratic programming (QP) | 二次规划 |
| steering angle | 转向角 |
| orientation angle | 航向角 |
| tangential acceleration | 切向加速度 |
| centripetal acceleration | 向心加速度 |
| attractor | 吸引项 |
