# beta — 阿克曼小车控制固件快照

这是“无人机 × 阿克曼小车”协同项目中车端控制软件的工程快照，基于 Infineon CYT 系列 MCU、IAR 工程和厂商 SDK。仓库同时包含实验分支和第三方库，不是所有文件都属于本项目。

## 我的工作

我在这个项目中负责车端控制与全闭环仿真，主要包括：

- 横向三状态 LQR、前馈与增益调度；
- 纵向 LADRC/降阶 LESO；
- VST 参考轨迹跟踪与仿真中的时序对齐；
- 轮胎侧偏力、执行器延迟、航向噪声等实车等效模型；
- 全闭环仿真工具链和参数整定工具。

## 代码结构

```text
project/code/
  app/      任务调度、跨单元通信、规划器任务
  core/     状态估计、LQR、LADRC、运动学、规划与神经网络模型
  hal/      IMU、电机、编码器、舵机、UART 等外设封装
tools/
  full_sim.py       全闭环仿真
  sim_compare.py    仿真 vs 实车对比
  gen_lqr.py        LQR 增益表生成
  tune_lqr.py       LQR 权重扫描
  ...
```

`tools/README.md` 里有仿真命令、数据文件说明和一次绕圈问题的定位记录。

## 结果

- 实车横向跟踪误差约 1.4 cm RMS（49 s 数据，见控制系统综合设计报告）。
- 全闭环仿真包含规划器、VST、LQR、LADRC 和车辆动力学。

## 说明

- `libraries/` 主要是厂商 SDK 和第三方库，不应视为本项目的原创代码。
- 本仓库是竞赛/课程设计阶段的快照，仍保留实验分支、调试脚本和部分未清理的依赖路径；不是可直接烧录的量产发布包。
- 硬件设计由团队其他成员完成；本仓库只对应车端软件。

## 相关链接

- 强化学习规划器：[rl-pipeline](https://github.com/sq4250/rl-pipeline)
- 飞控软件快照：[schuk](https://github.com/sq4250/schuk)
- 项目视频：[B站技术分享](https://www.bilibili.com/video/BV1RtbS6METf/)
