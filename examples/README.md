# 任务经验与正式案例

## 自动建立任务上下文

匹配按机型、任务、工位和场景进行。新记录不保存设备编号。读取旧记录时忽略原 device 字段，原文件保留。不同控制端之间不会自动上传数据，同类设备可以共享同一仓库内的案例。

- profile 取 SDK 机型。查询失败或与控制配置冲突时记为 unknown，仅参考方法。设备控制及厂家的主机校验仍使用原配置。
- task 来自计划、任务描述或配置。Codex 在首段提供用户任务中的相关描述，可通过 client.py 的 --task-description 或计划中的 task_description 传入。支持称重、称量及铝颗粒、镁铌等关键词。只传本轮任务，不传历史聊天。
- setup 按物料、工具和容器组合生成。缺少工具说明时尝试使用双臂 TCP 配置摘要。物料由任务描述或观察确定，不从设备编号或颜色猜测合金。
- scene 按布局、标定和已有 TCP 参数生成。固定双臂称量任务在首次缺少布局时尝试读取正面实时画面，识别绿色桌面上的三个白盒。像素位置只用于匹配，不用于控制。标定取当前观察、工位配置或双臂基座外参。遮挡、缺失或不适用时保留 unknown。

首段计划可包含以下字段。Codex 根据本次任务和实测填写，不要求用户手动指定 setup 和 scene。observation 也可以通过 client.py --observation 传入 JSON。示例只展示格式。

```json
{
  "task_description": "铝颗粒定量称重与转移",
  "observation": {
    "material": "al-pellets",
    "tool": "g1-pads-a",
    "containers": "three-white-trays",
    "calibration": "mount-tcp-v1"
  }
}
```

同一任务复用初始观察。移动盒子、换料或重新开始时提供 new_scene=true 和新描述，或更新 observation。可直接给 layout 传入当前识别的盒沿位置，适用于其他工位。不能沿用过期的观察。显式指定 setup 和 scene 可覆盖自动值，适用于已确认的旧工位。缺失值见 experience_match 的 missing 列表。

同机型、同任务的案例通过 method_ids 提供方法参考。工位或场景变化时重新采样和定位。四项都匹配才使用有效实测批次，当前读数优先。已识别场景也要核对本次动作和落点。

## 自动记录

- server.py 每次执行计划前打印 experience_match，给出机型、场景键、精确匹配数量、历史编号和复核项目。退出该计划时将 experience_result 写入机器人 runs/experience/。client.py 经 SSH 收到结果后在操作端保存同一份记录。使用裸 SSH 直接运行 server.py 时只在机器人端保存。
- 每个控制计划一条，session 关联同一连接内的多段。记录阶段时间、关节与开度反馈、回零确认、失败原因和计划摘要。控制器完成动作不能证明已夹稳、称准或倒空。缺少场景的记录仍可查询，不能参与数值复用。断电、强杀或写盘失败可能缺记录。
- [称量策略](weigh/strategy.py) 读取操作端的实测批次。实机使用策略时加 --live，可直接用 --session 指定 experience_match 输出的会话编号，从本地回执读取机型和场景。会话中出现多个场景时改用完整的当前条件。请提供本轮之前的 --batch、最新 --picks 和三组真实读数。达到目标、超重或取量无增长时自动记下称量结果。该命令只处理读数，不控制机械臂。仅运行运动计划不会自动读秤。离线回放省略 --live。
- 历史投料量仅用于批次建议。动作仍按当前视觉和关节反馈重新规划，核对盒沿、出料点、试提稳定性、碰撞检查和跟踪。匹配失败或同条件下出现更新的失败记录时重新采样。不同设备可以参考方法，禁止直接套用深度、绝对位姿或关节轨迹。
- 旧案例无法核实场景时标为 archive，仅供离线参考。新正式案例和本地记录使用相同匹配逻辑，按 id 去重。数据保留在写入它的仓库中，无自动上传或提交。

## 检索和归档

以下查询只读。使用实际 experience_match 给出的 setup 和 scene 替换示例值。

```bash
.venv/bin/python experience.py list weigh
.venv/bin/python experience.py match weigh --profile desktop --setup bench-a-aluminium --scene tray-v1
.venv/bin/python -m examples.weigh.strategy --profile desktop --setup bench-a-aluminium --scene tray-v1 --target-g 10 --tolerance-g 0.5 --readings 0 0 0
```

需要补充真实观察时使用 experience.py record，使用 --session 会话编号或指定机型和已知工位场景、--outcome、--lesson 和可选的 --facts。称量的 batches 每项为本批新增抓取次数和累计净重，不能填预测值。倾倒完成、残留、撒漏及右盒实收分别按证据填写。

确认记录可分享且已脱敏后，运行 `.venv/bin/python experience.py curate 记录ID` 将本地观察或称量记录复制到 examples/<任务>/cases/。保留原 id，不覆盖已有文件。控制器回执不能直接转为正式案例。旧案例和实机标定无需写入新的设备配置。
