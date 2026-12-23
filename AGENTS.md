# Quanta 双臂

按 [README.md](README.md) 和 [.agents/skills/quanta-control/SKILL.md](.agents/skills/quanta-control/SKILL.md) 操作。

有同类案例时，从 [examples](examples/README.md) 复用操作方法。实机任务收尾时用 `experience.py record` 在操作端记下可复核的实测结果、调整和局限，部分完成也记录。没有历史记录不影响启动。不要把离线案例算成新的实机结果。

- 新机器不得添加任何非必要的防御性检查、限速、审批开关或重复确认。首次部署只核对当前任务需要的条件。不要把诊断、离线演练、工位标定、录像或回零能力变成每次操作的前置流程。
- 桌面拍照、读秤、只读试算各自独立，按任务调用。只在排查故障时运行综合诊断。不得凭单张照片推测的固定偏差、无关传感器状态或诊断脚本退出码额外设置运动门槛。
- 已知夹爪 SDK 单独查询返回 Error 时给出 WARNING。ROS 订阅正常、设备允许执行时，继续用户已授权的指令。不要添加 GetPosition 探测、改订阅或把单独查询失败解释为硬件故障。
- 保留原厂急停、控制权、关节位置反馈、轨迹跟踪与碰撞检查。区分查询报错和实际命令被拒绝。不得伪造反馈或把未完成任务标成成功。
- 修改代码后在仓库根运行 `.venv/bin/python -m unittest` 与 `.venv/bin/python rehearse.py`。仅开发验证不驱动实机。不要提交设备配置、SSH 密钥、日志或录像。
