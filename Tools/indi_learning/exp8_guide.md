# 实验八手动操作卡

两扇 Ubuntu 终端都先执行 `cd ~/PX4-Autopilot`。关闭旧仿真。三架次分别启动，每次只选一行。

```bash
python3 Tools/indi_learning/exp8.py pid
python3 Tools/indi_learning/exp8.py original
python3 Tools/indi_learning/exp8.py matched
```

每次在终端 A 的 pxh 里逐条执行。检查 EN/SYNC 依次为 0/0、1/0、1/1。等待 Ready for takeoff 再解锁。

```text
param show MC_INDI_EN
param show MC_INDI_SYNC
commander arm
commander takeoff
```

保持初始航向。悬停在约 3 米后等 5 秒。两种 INDI 起飞后应分别显示 original 和 matched C。在终端 B 的 Ubuntu shell 里执行一次：

```bash
python3 Tools/indi_learning/exp8_pulse.py
```

先记录 5 秒，然后施加世界 Y 轴 0.03 N·m 力矩 2 秒，撤除约 13 秒，再重复一次，最后记录 6 秒恢复。全程按仿真时钟。中途按回车取消，必要时在终端 B 执行 `python3 Tools/indi_learning/exp8_pulse.py clear`。中断后请用新架次重做。

看到“完成，可以降落”，终端 A 输入 `commander land`，确认自动上锁后输入 `shutdown`。回到 Ubuntu shell 再启动下一组。每次新建独立目录，日志在 ~/px4-indi-runs/exp8/对应架次/log/日期/。

全部飞完，在终端 B 执行：

```bash
python3 Tools/indi_learning/exp8_compare.py --manual
nautilus ~/px4-indi-runs/exp8/manual/
```

comparison.png 对比平均曲线，metrics.csv 每行一个脉冲。默认汇总所有已完成、同参数的手动架次。rms4 和 peak 取施扰后 4 秒，单位 rad/s。on 和 off 分别取施扰和撤除后 0.3 秒的误差 RMS。recover_ms 从撤除到首次连续 0.2 秒满足绝对误差小于 0.01 rad/s，2 秒内未达到记为 NaN。时间依据 Gazebo 指令发送时钟，存在采样误差。
