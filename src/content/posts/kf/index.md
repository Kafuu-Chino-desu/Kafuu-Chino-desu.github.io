---
title: "卡尔曼滤波公式推导与实现"
published: 2026-09-23
updated: 2026-09-23
pinned: false
description: "简要推导卡尔曼滤波公式并在c++中实现"
image: "./cover.jpeg"
tags: ["卡尔曼滤波"]
category: SLAM笔记
draft: false
---

# 卡尔曼滤波

## 1.原理推导

​	卡尔曼滤波（Kalman Filter）是一种状态最优估计。简要来说，就是将模型的**预测值**与传感器的**观测值**按照一定权重相加，计算出最接近系统真实运行的状态**估计值**，也就是最小化估计值和真实值之间的误差协方差。

四个值：真实值$x_t$；预测值$\hat{x}_t$；观测值$z_t$；后验估计值$x^-_t$

*****

## 2.代码实现

​	



**参考文献 Reference**

[1] https://kalmanfilter.net/CN/default_cn.aspx
