---
name: quanta-control
description: 在 quanta-codex-control 中部署、诊断或操作 Quanta EX001 轮式双臂和 DESKTOP 桌面双臂，支持关节试动、夹爪控制、执行计划及称重演练。
---

在仓库根读取 README.md 的对应步骤。新机首次部署做一次必要核对即可。不要添加非必要的防御性检查、限速或审批流程。日常按用户授权执行当前任务，无需重复跑 doctor、离线测试和历史演练。

- 选择 desktop 或 wheeled。机器人端用 --local，本机经 SSH 时省略。单次试动使用 --jog-deg，夹爪用 --grip，连续任务复用 client.py 的 ready 会话。
- SDK GetPosition 单独查询已知可能返回 Error。提示 WARNING 即可。沿用正常 ROS 位置订阅与 SDK SetPosition，不主动追加查询，不因此拒绝已授权动作。实际写入被拒绝、有效反馈缺失或出现 incomplete 时说明未完成的动作，不能假定已夹稳。
- 仅世界坐标定位需要安装变换，调用 fk 和 solve 时传入对应侧配置。只在用到相机、秤、回零等功能时核实相关服务。保留实际运动所需的控制权、急停、关节限位、跟踪和 MoveIt 检查。勿自动回放 reference_only 历史轨迹。
- 称重时分批投料，夹爪撤离后多帧核对稳定读数和正负号。试提后确认夹持，倾倒时自由边保持在接料盒内。区分倒前称重、右盒实收与可见撒漏。回零以 home_confirmed 为准。
