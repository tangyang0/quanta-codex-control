# 金属颗粒称量与转移

目标是让新会话能用本次观察规划动作，按稳定重量调整投料，再试提、倾倒、归位。当前包含算法、可组合的分段计划和历史演练。确定像素、判断盒子有没有随夹爪移动、确认落点和选择下一段动作仍由 Codex 结合现场反馈完成。

## 先看可运行的离线示例

在仓库根执行，以下命令均不驱动硬件。

```bash
.venv/bin/python -m examples.weigh
.venv/bin/python experience.py list weigh
.venv/bin/python rehearse.py
```

- [preview.py](preview.py) 用 19.42 g 这次记录回测批次选择，再在轮式模型上分别规划六处取料和一个假设的盒子搬运场景。输出的偏差是平滑后的轨迹在模型中的几何误差，未包含夹爪滑动、实际跟踪误差或物料飞行。
- [cases](cases) 有两次称量结果，以及一次疑似撒漏的教训。右盒没有单独复称，倒前称重无法证明右盒实收。
- [rehearse.py](../../rehearse.py) 用历史起点重建原版 12 段。历史生成器写入 `reference_only`，它只标记来源，控制端不会据此拦截。

## 同一工位如何决定下一批

以下三条分别模拟零位、第一批后和第二批后。旧案例缺少可比的场景信息，首批会建议试取。要复现历史 16 次、再 2 次的离线回放，运行上面的 examples.weigh。实机匹配和自动记录见[经验说明](../README.md)。

```bash
.venv/bin/python -m examples.weigh.strategy --profile wheeled --setup metals-1215 --readings 0 0 0
.venv/bin/python -m examples.weigh.strategy --profile wheeled --setup metals-1215 --picks 16 --readings 16.78 16.76 16.76
.venv/bin/python -m examples.weigh.strategy --profile wheeled --setup metals-1215 --batch 16 16.76 --picks 2 --readings 19.42 19.42 19.42
```

`--batch` 可重复，参数是之前每一批的新增抓取次数与当时累计净重。最新一批用 `--picks` 和 `--readings`，勿重复计入。读数先减 `--tare-g` 指定的空盒读数，已去皮时默认为零。`--target-g` 和 `--tolerance-g` 默认 20 和 2。

**从画面读秤**。夹爪移开后，可用 `--stream 文件路径` 替代 `--readings`，读取 front.mjpg 最新的完整 JPEG。最多取 19 帧分三组聚合亮段，三组的最大差值不超过 `--spread-g`（默认 0.02 g）时取中位数。先确定这段图像来自本次投料后。原机使用 `--roi 527 369 637 412`，只适合原数码管布局。换相机后重选左上、右下像素，确认正负号和小数位。改变 ROI 无法修复不同段码、透视或不同小数位。

| 返回动作 | 含义 |
|---|---|
| `sample` | 没有同工位数据，先实测一次 |
| `dose` | `picks` 给出下一批建议，`predicted_g` 仅为预估 |
| `read_again`、`check_tare` | 读数不稳定或空盒偏离零点，重新读秤或核对去皮 |
| `inspect_pick`、`smaller_pick` | 重量没有增加或余量不足一整夹，检查取料结果或调整单次取量 |
| `in_range`、`overweight` | 分别表示达标或超重，均不再补料 |

[策略](strategy.py) 以当前总净重除以实际抓取次数估计单次平均取量。还未投料时才用同机型、同任务、同 setup 和 scene 的有效成功历史初始化。按达到下界所需的次数和按最高批均值估算的余量，两者取小。只有一次新批次且无历史时，用本批次数与预计次数的几何平均值控制放大幅度。最早试验中首夹仅有 0.16 g，直接线性外推容易严重高估所需次数。历史最高批均值也可能被新一批超过。

## 从观察规划动作

见 [workflow.py](workflow.py) 和[几何函数](../geometry.md)。每段计划用当前机型配置、最近的 `ready` 和当前实测目标生成。用 `json.dumps(plan)` 保存单段计划，在已授权的 `client.py` 会话中输入文件路径。程序不会自行下发后续步骤。

1. 左臂到达料盒上方后，`batch` 依次访问候选点。用 `offset` 延续上次循环。悬停和接触姿态分开指定，接近颗粒时减速。批次结束移开夹爪，核对稳定重量。
2. 右臂接近盒沿，用 `rim_grasp` 算接触点，`trial` 完成夹持和试提。19.42 g 那次右爪开度从 0.07916 变为 0.03681，搬运时约为 0.01202。结合实测空夹和画面判断，勿把这三个数写成其他机器的固定阈值。
3. 用 `pivot_path` 计算对齐和倾倒姿态。确认夹持后用 `move_box` 移至 `arc[0]`，核实夹爪对侧的出料边在接料盒内部，降低落差。固定双臂按[连续倾倒流程](../../docs/weigh203.md)用 `tilt` 一次提交完整弧线，保持夹紧，不分角度发送。观察颗粒落点、残留及撒漏，确认夹持姿态后用最新反馈和 `reverse=True` 连续扶正。
4. 用 `move_box` 把盒子放回实测座位。确认已支撑后 `release`，核对空盒读数，撤臂后按任务要求回零。原厂 Mode 9 以 `home_confirmed` 为准。最后按[记录说明](../README.md)保存本次实测。

## 六组参考路点的来历

2026 年 12 月 14 日，先前试抓的 pick4 和搬运的 carry 提供基本路径。在原工位把取料位置沿 X 轴错开，通过逆运动学生成不同的接近和退出路点。第二批实机执行后，显示值从 6.32 g 升至 11.02 g。每个位置的单独重量未知。

- [reference.json](reference.json) 的 `b2` 与历史 `demo/b2.json` 的 120 个关节目标逐点相同。每组含 7 个取料路点、10 个离开和搬运路点、3 个投料后撤离路点。关节目标来自计划，实测反馈另存在原机实验记录中。
- 六个抓取目标的 X 坐标依次为 670、675、669、673、666、678 mm，Y 为 266 mm，Z 为 780 mm，末端俯角约 73°。旧悬停姿态约 50°。这些量只说明历史来源，新工位要重新观察和规划。
- [build.py](build.py) 循环利用六组路点，[transfer.py](transfer.py) 结合偏移和逆运动学计算夹盒与倾倒。[starts.json](starts.json) 记录 12 月 15 日每段开始时左右两臂的 12 个关节角。该轮先投 16 次至 16.76 g，再投 2 次至 19.42 g。

| 原始阶段 | 内容 |
|---|---|
| batch1、batch2、park | 首批、补料、左臂撤离 |
| approach、clamp、lift | 右臂接近、夹持试提、提起 |
| cross、pour、return | 移至目标盒、向左倾倒、扶正放回 |
| settle、release、finish | 调整落位、松开撤离、收臂与回零 |
