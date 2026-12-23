# 让下次任务复用本次经验

先看[称量示例](weigh/README.md)或[通用几何与操作函数](geometry.md)。以下命令在仓库根执行，均不连接机器人。

## 1. 查相关案例

```bash
.venv/bin/python experience.py list
.venv/bin/python experience.py list weigh
.venv/bin/python experience.py list weigh --profile wheeled --setup metals-1215
```

结果来自本机 `runs/experience/*.json` 和仓库的 `examples/*/cases/*.json`，按记录时间倒序展示。同一条记录归档后按 id 去重。可以跨机型参考思路。估计取料量时，称量程序只用任务、机型和 setup 都匹配且标记为 completed 的有效批次。

`setup` 是你给一套实验条件取的简短名字。抓取工具、物料粒度或取料方法显著改变时另起名字，以免混用。没有匹配记录仍可从现场观察开始。

## 2. 在操作端保存实测结果

一次实际任务写一条。在运行 Codex 的那份仓库执行即可。下面演示格式，数值和文字要替换成当次实测，勿重复录入示例。

```bash
.venv/bin/python experience.py record weigh --profile desktop --setup bench-a-metal \
  --outcome completed --lesson '实测取量变化后采用小批补投。右盒未复称。' \
  --facts '{"batches":[[8,12.4],[4,19.2]],"received_g":null}'
```

- 任务名自由选择。结果用 `completed`、`partial` 或 `failed`。记录观察、采取的调整和证据边界。失败经验很有价值，写明停止的位置与原因。
- `--facts` 是可选 JSON 对象，字段随任务定义。称量的 `batches` 每项为本批新增次数和秤上累计净重，单位克。只记录夹爪移开后的稳定测量。未知量可省略或记为 null，不能把预测重量当成实测。
- 指令只写入本地忽略目录，返回文件路径。新会话打开同一份仓库即可查询。离线运行、询问代码或模拟数据不产生实机记录。没有模型训练、后台服务和自动上传。

## 3. 让另一台机器也能用

1. 在 `examples/<任务>/` 写清输入、动作顺序、成功依据、失败教训和适用工位。新任务不需要改注册表。
2. 筛选有用的案例，把脱敏后的 JSON 放到 `examples/<任务>/cases/`，保留原 id。去掉机密、主机名、账户、现场原图、绝对路径和设备专用点位。需要在其他机器共享时再按仓库流程交付。
3. 把常用几何算法放进 `vision/`，可迁移的动作放进 `manipulation/`，特定策略和数据格式留给该任务。附上能重现结果或失败的离线测试。只有新操作方法需要额外指引时才修改[项目 Skill](../.agents/skills/quanta-control/SKILL.md)。

例如把称量换成分拣，可以沿用相机定位、夹持判断和搬运函数，在 `examples/sort/` 里单独记录分类依据、落点规划和分拣结果。原工位绝对坐标留在操作端。
