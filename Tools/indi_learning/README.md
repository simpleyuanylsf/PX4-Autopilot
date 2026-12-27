# PX4 x500 INDI 学习实验

基于 PX4 `800ebfed5c88416def790bd3e5ab0a9d86f1f1ef` 的角速度环 INDI 教学原型。分支：`learn/indi-rate-sitl`。

## 从哪里开始

1. [学习说明：控制链、改动与运行](学习说明.md)
2. [IndiRateControl.hpp 逐行讲解与参数辨识](INDI逐行讲解与辨识.md)
3. [仿真验证结果与限制](验证结果.md)
4. [INDI 控制律](../../src/modules/mc_rate_control/IndiRateControl.hpp)
5. [PX4 接入位置](../../src/modules/mc_rate_control/MulticopterRateControl.cpp)

## 实现范围

- 默认 PID；`MC_INDI_EN=1` 选择实验控制器。
- 仅 PX4 SITL 构建允许启用，参数在未解锁时读取，离地后接管。
- 对角控制效能、近似一阶执行器、配对低通、分配饱和反馈与输出限幅。
- 不更改位置/姿态外环、DDS、Gazebo 模型或硬件驱动。
- **G=[100,100,15] 和 tau=0.02 s 是实验初值，尚未完成参数辨识。**

## 验证

PX4 编译和控制律单元验证通过；PID/INDI 均完成无扰动与外扰条件下的起飞、悬停、降落和上锁。

在单次 6 秒的 2 N 外力 + 0.08 N*m 外力矩对照中，角速度误差 RMS 为 PID 0.03907、INDI 0.01996 rad/s；水平位置误差 RMS 为 PID 0.20261、INDI 0.20480 m。位置保持未改善，不能称为完整抗风控制或普适性能结论。

![仿真对照](comparison.png)

复现方法见学习说明。完整 ULog 保存在实验机器，仓库不包含个人凭据、私钥或整个构建目录。

## Git 分支安排

在个人 GitHub Fork 下保留 `learn/indi-rate-sitl` 学习分支，保留 PX4 官方仓库作为上游。个人 Fork 是远程仓库副本，分支是其中一条开发线，二者可以同时使用。后续原理学习、辨识与外环扩展可以在此基础上继续分支开发。
