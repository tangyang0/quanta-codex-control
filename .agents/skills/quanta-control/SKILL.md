---
name: quanta-control
description: 在 quanta-codex-control 项目中迁移或诊断 Quanta EX001 轮式和 DESKTOP 桌面双臂、离线验证轨迹、通过机器人端 SDK 会话执行已授权的动作。适用于固定安装版本接入与金属称重案例。
---

先定位含 server.py、planning.py、config/desktop.json 的仓库根，读 README.md 的两端部署和会话协议。区分用户在询问方案、要求只读检查或已授权实机操作。迁移和归档不包含实机动作。

- 本机运行 doctor.py 和 rehearse.py。后者按历史起点重建轨迹，只能验证数值生成。禁止去掉 reference_only 后重放。
- 新机先在机器人端使用 doctor.py --identify，核对型号后用 doctor.py --robot --profile wheeled 或 desktop，核实 SDK 版本、ROS 话题顺序与时效、容器、控制权、相机及安装几何。订阅通过共享 ROS 进程，避免逐周期创建 SDK。固定双臂的基座、TCP、相机和工作台均需复核。
- 实机任务采用 client.py 的 SSH 会话。ready 后依据当前姿态和场景重新规划。以米和弧度计算，调用 fk 和 solve 时传入当前机型对应侧的 arm 参数，不再手工叠加基座偏移。计划带 profile 字段，切换前退出原会话。保留 MoveIt 检查。核实桌面、盒沿与工具在碰撞场景中的覆盖。控制权冲突、状态过期、路径异常时检查原因，勿盲重试或自动回零。
- 称重时批量投料并按稳定读数修正，夹爪离开秤后多帧核对含符号的数字。试提后检查是否滑脱，倾倒时让自由边保持在接料盒内。区分倒前称重、右盒实收与可见撒漏。回零以 home_confirmed 为准。
