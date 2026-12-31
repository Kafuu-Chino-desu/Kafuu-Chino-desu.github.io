---
title: "SLAM-三维刚体运动描述"
published: 2026-09-23
updated: 2026-09-23
pinned: false
description: "高翔SLAM十四讲-三维刚体运动描述部分笔记"
image: "./cover.jpeg"
tags: ["SLAM", "四元数", "旋转矩阵"]
category: SLAM笔记
draft: false
---

::: warning 阅前须知

本文大量使用了《视觉SLAM十四讲》中原文内容，添加了部分公式推导，若侵权请联系我删除

:::

# 三维刚体运动

## 1.旋转矩阵

​	三维空间中某个点坐标可以使用$\R^3$来描述，如$[x,y,z]^{\mathsf{T}}$，显然，这里的坐标与我们选取的坐标系相关。在坐标系中选取一组线性无关向量$(e_1,e_2,e_3)$作为基（也称基底），则对于向量$\bold{a}=[a_1,a_2,a_3]^{\mathsf{T}}$，在基$(e_1,e_2,e_3)$下可以表示为：

$$
a^{'}=[e_1,e_2,e_3]\begin{bmatrix}
 a_1\\
 a_2\\
a_3
\end{bmatrix}
$$

> 在实际场景中，我们需要从一个坐标系变换到另一个坐标系（例如从世界坐标系到机器人坐标系），直观上看，两个坐标系之间的运动由一个旋转加上一个平移组成，这种运动称为**刚体运动**。显然，在我们这个世界中，物体（刚体）在运动中仅有空间位置和姿态变化，其本身形态不变（当然，不考虑相对论的情况），那么对于一向量$\bold a$，在经过上述变换后其模长$||\bold a||$是不变的。我们称这种变换为**欧氏变换**（Euclidean Transform）

> ​	欧氏变换由旋转和平移组成。我们首先考虑旋转。设某个单位正交基$e=(e_1,e_2,e_3)$经过一次旋转变成了$e^{'}=(e_1^{'},e_2^{'},e_3^{'})$。那么，对于同一个向量（该向量并没有随着坐标系的旋转而发生运动），它在两个坐标系下的坐标分别为$[a_1,a_2,a_3]^{\mathsf{T}}$和$[a_1^{'},a_2^{'},a_3^{'}]^{\mathsf{T}}$。因为向量本身没变，根据坐标的定义，有：

$$
[e_1,e_2,e_3]
\begin{bmatrix}
 a_1\\
 a_2\\
 a_3
\end{bmatrix} = 
[e_1^{'},e_2^{'},e_3^{'}]
\begin{bmatrix}
 a_1^{'}\\
 a_2^{'}\\
 a_3^{'}
\end{bmatrix}
$$

同时左乘$[e_1,e_2,e_3]^\mathsf{T}$，即$\begin{bmatrix}
 e_1^{\mathsf{T}}\\
 e_2^{\mathsf{T}}\\
 e_3^{\mathsf{T}}
\end{bmatrix}$ :
$$
\begin{bmatrix}
 a_1\\
 a_2\\
 a_3
\end{bmatrix} = 
\begin{bmatrix}
 e_1^\mathsf{T}e_1^{'} &  e_1^\mathsf{T}e_2^{'} &  e_1^\mathsf{T}e_3^{'}\\
 e_2^\mathsf{T}e_1^{'} &  e_2^\mathsf{T}e_2^{'} &  e_2^\mathsf{T}e_3^{'}\\
 e_3^\mathsf{T}e_1^{'} &  e_3^\mathsf{T}e_2^{'} &  e_3^\mathsf{T}e_3^{'}\\
\end{bmatrix}
\begin{bmatrix}
 a_1^{'}\\
 a_2^{'}\\
 a_3^{'}
\end{bmatrix} = Ra^{'}
$$

> ​	把中间的矩阵拿出来，定义成一个矩阵$\bold R$。这个矩阵由两组基之间的内积组成，刻画了旋转前后同一个向量的坐标变换关系。

​	显然$\bold R$也是一个单位正交矩阵，且$\operatorname{det}(R)=1$：正交基$e,e'$均为单位正交矩阵，有$ee^{\mathsf{T}}=I, e'e'^{\mathsf{T}}=I$，则：
$$
\begin{aligned}
 R &= e^\mathsf{T}e' \\
RR^\mathsf{T} &= e^\mathsf{T}e' e'^\mathsf{T} e \\
&= e^\mathsf{T}I e=I
\end{aligned}
$$
同理$R^\mathsf{T}R=I$，$R$为正交矩阵，又因为$|R|=|e||e'|=1$，故$R$为单位正交矩阵。

> ​	这个矩阵由两组基之间的内积组成，刻画了旋转前后同一个向量的坐标变换关系。只要旋转是一样的，那么这个矩阵也是一样的。可以说，矩阵$R$描述了旋转本身。因此称为**旋转矩阵**（Rotation matrix）。同时，该矩阵各分量是两个坐标系基的内积，由于基向量的长度为1，所以实际上是各基向量的夹角之余弦。所以这个矩阵也叫**方向余弦矩阵**（Direction Cosinematrix）

$$
e_1^\mathsf{T}e_1' = \|e_1\|\,\|e_1'\|\cos\langle e_1,e_1'\rangle = \cos\langle e_1,e_1'\rangle
$$

上述$R$中元素为对应基底的余弦。

对于$a=Ra'$，有$R^{-1}a = R^\mathsf{T}a=a'$，即$R^{-1},R^\mathsf{T}$是与$R$相反的一个旋转。

- **内旋和外旋：**

对于欧拉角来说，roll/pitch/yaw可以看作分别绕每个轴旋转的角度，即等效于$roll_x,roll_y,roll_z$（右手坐标系）。对于每一个轴的旋转可以表示如下（约定逆时针旋转$\theta$为正，坐标系为右手系；实际上就是原基向量旋转后的位置）：
$$
\begin{aligned}
R_z = R_{yaw}&=
\begin{bmatrix}
 \cos{\theta} & -\sin{\theta} & 0\\
 \sin{\theta} & \cos{\theta} & 0\\
 0 & 0 & 1 
\end{bmatrix}
\\
R_y = R_{pitch}&=
\begin{bmatrix}
 \cos{\theta} & 0 & \sin{\theta}\\
 0 & 1 & 0\\
 -\sin{\theta} & 0 & \cos{\theta} 
\end{bmatrix}
\\
R_x = R_{roll}&=
\begin{bmatrix}
 1 & 0 & 0\\
 0 & \cos{\theta} & -\sin{\theta}\\
 0 & \sin{\theta} & \cos{\theta} 
\end{bmatrix}
\end{aligned}
$$
![fig1](./fig1.png)

​	每次旋转是绕固定轴（一个固定参考系，比如世界坐标系）旋转，称为**外旋**。对于一向量$a$，其外旋即为左乘旋转矩阵，按r-p-y顺序旋转时最终的旋转矩阵如下：
$$
R = R_{yaw}(\theta_y) R_{pitch}(\theta_p) R_{roll}(\theta_r)
$$
![fig2](./fig2.png)

​	每次旋转是绕自身旋转之后的轴旋转，称为**内旋**。对于一向量$a$，其内旋为右乘旋转矩阵，按r-p-y顺序旋转时最终的旋转矩阵如下：
$$
R = R_{roll}(\theta_r) R_{pitch}(\theta_p) R_{yaw}(\theta_y)
$$
![fig.3](./fig3.png)

​	这里来看看右乘的实际含义，第二次及之后的内旋会作用在旋转后的坐标轴上，当前姿态是 $R$，本体系中的旋转轴$e_i$在世界系中已经变成了:
$$
e_i'=Re_i
$$
那么绕$e_i'$旋转$\theta$的旋转矩阵可以表示为：
$$
R_{Axis}(e_i',\theta)=RR_i(\theta)R^\mathsf{T}
$$
为什么是$RR_i(\theta)R^\mathsf{T}$呢？若直接计算绕当前轴的旋转矩阵会比较困难，我们先把坐标系从当前姿态$R$变换回世界坐标系，即左乘$R^\mathsf{T}=R^{-1}$；接下来，在世界坐标系中绕旋转轴旋转$\theta$，即为左乘$R_i(\theta)$；最后我们需要回到当前姿态下，那么再左乘一个$R$。假设旋转前的向量为$v$，即:
$$
v' = RR_i(\theta)R^\mathsf{T}v
$$
回到内旋上来，这个旋转可以表示为当前姿态$R$左乘上绕当前轴$e_i'$的旋转矩阵$R_{Axis}(e_i',\theta)$：
$$
\begin{aligned}
R_{Axis}(e_i',\theta)R&=(RR_i(\theta)R^\mathsf{T})R \\
&=RR_i(\theta)
\end{aligned}
$$
这样从形式上看，新的旋转矩阵$R_i(\theta)$就是右乘在上一次的旋转矩阵$R$后面了，即右乘。

​	对于内旋和外旋，当外旋按照y-p-r轴序旋转时（左乘）：
$$
R_{\mathsf{ex}}=R_{roll}R_{pitch}R_{yaw}=R_{X}R_{Y}R_{Z}
$$
内旋按照r-p-y轴序旋转（右乘）:
$$
R_{\mathsf{in}}=R_{roll}R_{pitch}R_{yaw}=R_{X}R_{Y}R_{Z}
$$
这里两者是相同的。也就是说，**同一姿态可以用内旋或外旋描述，但轴序要反过来**。
*****

## 2.变换矩阵

​	向量$a$，经过一次旋转$R$和一次平移$t$后，得到了$a'$，那么把旋转和平移合到一起，有：
$$
a'=Ra+t
$$
值得注意的是，这里的平移和旋转不能交换顺序，显然一般情况下$Ra+t \neq R(a+t)$。后续均使用先旋转后平移。多次变换后表达式会变得比较臃肿，因此，引入齐次坐标和变换矩阵如下：
$$
\begin{bmatrix}
 a'\\
 1
\end{bmatrix}=
\begin{bmatrix}
 R & t\\
 0^\mathsf{T} & 1
\end{bmatrix}
\begin{bmatrix}
 a\\
 1
\end{bmatrix}=T
\begin{bmatrix}
 a\\
 1
\end{bmatrix}
$$

同旋转矩阵，变换矩阵的逆表示一个反向的变换（显然一般情况$T$不会是一个正交矩阵，即$T^{\mathsf{T}} \ne T^{-1}$）：
$$
T^{-1}=\begin{bmatrix}
R^{\mathsf{T}} & -R^{\mathsf{T}}t \\
0^{\mathsf{T}} & 1
\end{bmatrix}
$$
*****

## 3.旋转向量和欧拉角
​    任意旋转都可以用**一个旋转轴和一个旋转角**来刻画。考虑某个用$R$表示的旋转，假设旋转轴为一个单位长度的向量$\mathbf k$，旋转角度为$\theta$，那么该向量与旋转角也可以描述这个旋转，其与旋转矩阵之间的转换可以用**罗德里格斯公式**（Rodrigues’s Formula ）表示：
$$
\begin{aligned}
R=\cos{\theta}I+(1-\cos{\theta})\mathbf{kk}^{\mathsf{T}}+\sin{\theta}\mathbf{k}^{\wedge} \\
\text{其中 } \mathbf k^\wedge \mathbf v=\mathbf k\times\mathbf v \\
\mathbf{k}^{\wedge}=\begin{bmatrix}
0 & -k_3 & k_2\\
k_3 & 0 & -k_1\\
-k_2 & k_1 & 0
\end{bmatrix}
\end{aligned}
$$
怎样得到这个公式呢？设旋转轴为$\mathbf k$，旋转角为$\theta$，待旋转向量为$\mathbf v$，如下图所示（证明思路与图源[Rodrigues' rotation formula - Wikipedia](https://en.wikipedia.org/wiki/Rodrigues'_rotation_formula))）

![Rodrigues  w-60%](./rodrigues_rotation_formula.svg.webp)

设待旋转向量为$\mathbf v$，将其分解为平行于$\mathbf k$的向量$\mathbf v_{\parallel}$和垂直于$\mathbf k$的向量$\mathbf v_{\perp}$，有：
$$
\begin{aligned}
\mathbf v_{\parallel} &=\mathbf k\cos\alpha =\mathbf k(\mathbf k \cdot \mathbf v) \\
\mathbf v_{\perp} &= -\mathbf k \times (\mathbf k\times \mathbf v) = \mathbf v-\mathbf k(\mathbf k\cdot  \mathbf v)
\end{aligned}
$$
令$\mathbf v_{\perp}$为一条垂直于$\mathbf k$的坐标轴，则另一条坐标轴可表示为$\mathbf k \times \mathbf v$。由于$\mathbf v$绕$\mathbf k$旋转了$\theta$，显然$\mathbf v$在平行于$\mathbf k$上的分量$\mathbf v_{\parallel}$是不变的，而垂直分量$\mathbf v_{\perp}$旋转了$\theta$。旋转后的$\mathbf v_{\perp}'$可表示为：
$$
\begin{aligned}
\mathbf v_{\perp}'
&=\mathbf v_{\perp}\cos\theta
  +(\mathbf k\times\mathbf v)\sin\theta \\
&=\left[\mathbf v-\mathbf k(\mathbf k\cdot\mathbf v)\right]\cos\theta
  +(\mathbf k\times\mathbf v)\sin\theta.
\end{aligned}
$$
那么旋转后的$\mathbf v'$为：
$$
\begin{aligned}
\mathbf v' &= \mathbf v_{\perp}' + \mathbf v_{\parallel} \\
&=\mathbf v\cos\theta -\mathbf k(\mathbf k \cdot \mathbf v)\cos\theta+ \mathbf k \times \mathbf v\sin\theta + \mathbf k(\mathbf k \cdot \mathbf v) \\
&= \mathbf v\cos\theta +\mathbf k(\mathbf k \cdot \mathbf v)(1-\cos\theta) + \mathbf k^{\wedge} \mathbf v\sin\theta
\end{aligned}
$$
这样就可以求得旋转矩阵$R$：
$$
\begin{aligned}
\mathbf v' = R\mathbf v &= \mathbf v\cos\theta +\mathbf k(\mathbf k \cdot \mathbf v)(1-\cos\theta) + \mathbf k^{\wedge} \mathbf v\sin\theta \\
&=\mathbf v\cos\theta +\mathbf k\mathbf k^{\mathsf T} \mathbf v(1-\cos\theta) + \mathbf k^{\wedge} \mathbf v\sin\theta
\end{aligned}
$$
消去$\mathbf v$，得到最终的公式：
$$
R = \cos\theta I +(1-\cos\theta)\mathbf {kk}^{\mathsf T} + \sin\theta\mathbf k^{\wedge}
$$
在已知旋转矩阵$R$时，也可以反求$\theta$。将公式两边同取迹：
$$
\begin{aligned}
\operatorname{tr}(R) &= \cos\theta \operatorname{tr}(I)
+ (1-\cos\theta)\operatorname{tr}(\mathbf {kk}^{\mathsf T}) 
+ \sin\theta \operatorname{tr}(\mathbf k^{\wedge}) \\
&=3\cos\theta+1-\cos\theta \\
&=2\cos\theta+1
\end{aligned}
$$

$$
\theta = \arccos(\frac{\operatorname{tr}(R)-1}{2})
$$

关于转轴，由于旋转轴$\mathbf k$上的向量在旋转后不发生改变，说明：
$$
R\mathbf k = \mathbf k
$$
熟悉的形式，显然$\mathbf k$是$R$的特征值为1时对应的特征向量。

关于旋转矩阵就先写到这里，下一篇应该要到四元数了，先拖一会。



**参考文献 Reference**

[1] 高翔等. 视觉SLAM十四讲：从理论到实践[M]. 北京: 电子工业出版社, 2017.

[2] 欧拉角和旋转矩阵之间的转换 - 江南古镇 https://zhuanlan.zhihu.com/p/144032401

[3] Rodrigues' rotation formula - Wikipedia [https://en.wikipedia.org/wiki/Rodrigues'_rotation_formula](https://en.wikipedia.org/wiki/Rodrigues'_rotation_formula)

