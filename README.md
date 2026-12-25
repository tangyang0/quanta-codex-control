# Quanta Codex Control

Control Quanta wheeled and desktop dual-arm robots with Codex. Plan motions locally and run joint control at 200 Hz on the robot.

支持轮式双臂和桌面双臂。可在机器人主机上直接运行，也可以从另一台电脑通过 SSH 发计划。机器人端用厂家 SDK 发指令，用 ROS 2 持续订阅关节和夹爪位置。

| 机型 | 参数 | SDK 型号 | 默认 SSH 别名 |
|---|---|---|---|
| 桌面双臂 | `--profile desktop` | DESKTOP (3) | `quanta-desktop` |
| 轮式双臂 | `--profile wheeled` | EX001 (2) | `Quanta_X1_Pro` |

**新机器不要添加任何非必要的防御性检查。** 首次部署按下面的步骤做一次。日常直接执行任务，无需重复诊断、确认工位标记、检查全套相机或跑历史演练，也不要额外添加限速。已知 SDK 单独查询夹爪返回 Error 时，若 ROS 开度正常、设备接受指令，给出 WARNING 并继续。无需反复调用 `GetPosition`，也无需改订阅。

**桌面版日常使用**。直接执行任务。只拍照用 `./desktop_check.sh --photos`，只读秤用 `./desktop_check.sh --scale`，均无需先跑综合预检。`--verbose` 只用于排查故障。两种机型都调用标准 MoveIt 服务 `/check_state_validity`。见[执行流程](docs/desktop_workcell.md#与原轮式脚本的对应关系)。

## 旧机器更新

在每个用 Git 安装的副本中执行。若当前使用另一台电脑遥控，记得同步更新机器人端。

```bash
cd ~/quanta-codex-control
git pull --ff-only
```

**升级注意** 实机执行只使用命令行选定的机型。旧配置中的 `motion_enabled: false`、`motion.mode9: false`、`hostname` 以及计划里的 `reference_only`、`profile` 和令牌都不会阻止执行。不要依赖这些字段锁定设备。旧的 `desktop_workcell` 开关和工位文件不再参与碰撞检查。旧版专用服务若仍在运行，新代码不会连接它。

## 从任务经验开始

实机控制按计划自动记录，称量策略按机型、任务、工位和场景匹配，不保存设备编号。使用前看[经验配置与自动记录](examples/README.md)。

已经装好依赖时，在仓库根运行下面两条命令即可了解以往任务。两条命令都离线运行。

```bash
.venv/bin/python experience.py list weigh
.venv/bin/python -m examples.weigh
```

| 你要做什么 | 入口 |
|---|---|
| 让新会话继承操作方法，记录本次经验 | [项目 Skill](.agents/skills/quanta-control/SKILL.md) 和 [任务记录](examples/README.md) |
| 读秤、估算下一批次数、生成取放计划 | [称量示例](examples/weigh/README.md) |
| 从标定、像素和深度计算坐标，规划夹取和倾倒 | [视觉和操作函数](examples/geometry.md) |
| 换机器人、对照 URDF、换算安装位置 | [机型和机械参数](config/README.md) |
| 断网计算双臂 TCP、夹指和相机位置 | [标称模型与规划示例](config/README.md#不接机器人时怎样规划) · [坐标系与零位](docs/coordinate_frames.md) · [模型来源](docs/model_sources.md) |

每次任务结束，Codex 按项目 Skill 把结果记在本机。新会话可查询同一副本的记录。随仓库分发的案例单独整理，原始视频、日志和实机配置不随 Git 传输。没有后台训练进程。直接调用控制脚本时不会自动写入任务结论。

没有实机时运行 `.venv/bin/python arm_model.py --profile desktop --nominal` 即可算出双臂零位。桌面版使用厂家 FX001 从臂装配，暂按原机六轴和 G1 夹爪计算。轮式版换成 `wheeled`，称量参考升降位置为 0.40 m。离线标称值不会写入设备配置。

## 1. 在机器人主机安装

以下命令在**机器人 Linux 主机**上执行。需要 Python 3.11 或 3.12、Git、Docker 执行权限和厂家现有的 SDK、ROS 2 及 MoveIt 服务。已有服务时不要另起一套。无需云端模型密钥。

```bash
cd ~
git clone https://github.com/tangyang0/quanta-codex-control.git
cd ~/quanta-codex-control
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
```

使用 ZIP 时解压到同一路径，从 `cd ~/quanta-codex-control` 开始执行。

## 2. 首次确认机型和反馈

下文以桌面版为例。轮式版把命令和文件名中的 `desktop` 换成 `wheeled`。

```bash
.venv/bin/python doctor.py --robot --profile desktop
```

这条只读命令不切控制模式。能看到 SDK 机型、急停和控制权状态、双臂与夹爪的 ROS 读数，以及配置的 MoveIt 服务。只想识别机型可用 `doctor.py --identify`。想检查相机与已开启的回零服务才加 `--all`。运行任务不要求先通过诊断脚本。

两款机型的控制会话都需要双臂关节控制器和安全控制器。纯关节动作不要求夹爪控制器。发夹爪指令只要求该侧夹爪控制器，回零要求两侧。控制器和开度反馈是两回事。机械臂轨迹检查用 MoveIt 的实测关节状态。纯夹爪动作不调用 MoveIt，不检查另一侧开度。

若程序提示 `Set containers.sdk` 或 `Set containers.tools`，用 `docker ps --format '{{.Names}}'` 查看当前容器，按下一步填入实际名称。配置留空时会自动匹配唯一的 `sdk_server` 和 `tools` 容器。

## 3. 按需覆盖设备参数

普通控制可以直接跳到第 4 步。桌面模型不再由本项目修正安装间距或添加障碍物，详见[桌面工位](docs/desktop_workcell.md)。

机器人端按机型读取 `config/desktop.local.json` 或 `config/wheeled.local.json`。本地文件只写要覆盖的字段。容器自动匹配成功就不用补写名称。手工指定时可参考下面的结构，名称换成实际值。

```json
{
  "containers": {
    "sdk": "desktop-sdk_server-1",
    "tools": "desktop-tools-1"
  }
}
```

两种机型的配置独立，配置变更在下次启动生效。

## 4. 执行任务

以下是**独立的实机命令**，按需要选一条。先确认对应动作有空间，没有其他程序占用控制权。首次可在空载状态做小幅往返。关节试动不需要相机、秤、工位坐标或手写 JSON。

在机器人主机上，右臂第 1 关节从当前位置增加 2 度，然后回到起点。参数依次为侧别、关节编号 1–6 和带符号的角度增量。

```bash
.venv/bin/python client.py --local --profile desktop --live --jog-deg right 1 2
```

看到 `end jog` 表示这次往返执行结束。这里回到试动前的姿态，不调用 Mode 9。

单独把左夹爪设为 0.20 rad。两机型开合用时均为 0.5 秒。目标范围由 `motion.grip_max` 指定，轮式模板上限为原称量值 0.31 rad，桌面模板为 G1 上限 1.526 rad。长行程同样在 0.5 秒内执行，峰值速度随行程增加，实际到位以反馈为准。

```bash
.venv/bin/python client.py --local --profile desktop --live --grip left 0.20
```

看到 `gap` 可核对 ROS 实测值。`end grip` 表示指令流程结束，不能单凭它判断已夹住物体。

### 从另一台电脑运行

在本机也按第 1 步安装 Python 项目，本机无需 ROS、Docker 或机器人 SDK 服务。配置 SSH 密钥和别名，使 `ssh -o BatchMode=yes quanta-desktop hostname` 可直接返回机器人主机名。机器人端项目路径为 `~/quanta-codex-control`。本机执行命令时去掉 `--local`，可用 `--host` 指定不同的 SSH 别名。机型要选对，设备限位以机器人端配置为准。

```bash
.venv/bin/python client.py --profile desktop --live --jog-deg right 1 2
```

轮式版同样使用 `--profile wheeled`。切换前退出上一会话。

## 5. 连续任务和标定

连续执行多段任务时，省略单次动作参数，复用一个会话。以下是本机经 SSH 连接的例子。

```bash
.venv/bin/python client.py --profile desktop --live
```

1. 收到 `ready` 后取当前 12 个关节角，按左六右六排列。
2. 根据当前场景生成计划。把 JSON 文件路径输入客户端，每行一份。单次执行已有计划可用 `--plan 文件路径`。
3. 等待 `end` 和新的 `ready` 再发下一段。输入 `exit` 退出，不自动回零。会话在等待输入时保持控制权，任务结束请退出。连接断开时终止会话。

| JSON 字段 | 用途 |
|---|---|
| `profile`、`name` | 机型备注和本段名称 |
| `start` | 最近一次 ready 的双臂关节角，单位 rad |
| `arm` | 0 为左臂，1 为右臂 |
| `parts` | 按顺序排列的动作。移动为 `[动作名, [[速度 m/s, 六关节目标 rad], ...]]`，夹爪为 `[动作名, 目标开度]` |

**只有涉及工作坐标的动作才需要对应标定。** 按工作台坐标抓取时，在规划端填写对应侧的 `base_xyz`（运动学参考点，米）、`base_rpy`（XYZ 外旋，弧度）及 `tool_xyz`（工具偏移，米）。本仓库 EX001 模型的参考点位于安装座局部 Z 轴上方 115.5 mm，见[换算说明](config/README.md)。给 `box.fk` 和 `box.solve` 传入所选臂配置，两端自定义工具偏移保持一致。视觉定位另用现场相机标定。桌面版不要套用轮式版的工位和历史轨迹。

**只有用到回零才需要回零服务。** 两款配置都允许请求厂家 Mode 9，先撤到近零位，再在计划末尾使用 `["home", 0]`，以 `home_confirmed` 为准。桌面实机是否支持取决于厂家服务。仅在回零容器无法自动匹配时才需要填写 `containers.client`。

## 遇到报错时

| 现象 | 如何处理 |
|---|---|
| SDK 单独查询夹爪状态出现 Error | 当前程序通过 ROS 读位置，通过 SDK SetPosition 写目标。ROS 正常时继续任务，禁止临时再加 SDK 查询关卡。 |
| 日志出现 WARNING | 查看来源。附加诊断和日志读取失败只提示，不终止动作。 |
| 出现 incomplete | 实际写入被拒绝或依赖的夹持结果无法确认。当前段未完成，不继续提盒。交互会话仍可接收下一段，单次命令返回非零。 |
| No feedback | 关节订阅不比较消息头时间戳。检查对应话题、位置数据流和机器人端 logs/feedback.stderr.log。不要用零值代替实际位置。 |
| SDK 拒绝控制、急停、轨迹碰撞或跟踪异常 | 检查对应故障。人员在场急停和程序保护各有作用。MoveIt 只能识别已建模的障碍。 |

固定双臂称量按[阶段速度与连续倾倒流程](docs/weigh203.md)下发，计划使用 `task=weigh`，低于目标峰值的 90% 记录提示。

沿用称重程序的 200 Hz 插值、0.30 m/s 末端目标峰值、1.12 rad/s 关节规划速度、3.91 rad/s² 关节规划加速度、关节界限和设备保护。ROS 反馈由常驻订阅复用，200 Hz 指指令周期。两机型共享六轴模型和控制接口，桌面版尚未在目标设备上实测。

## 可选工具

- 在仓库根运行 `.venv/bin/python -m unittest` 和 `.venv/bin/python rehearse.py` 做离线开发验证。历史称重演示为 19.42 g，演练只重建 12 段数值轨迹。`reference_only` 仅作资料标记，不要把历史轨迹作为当前工位的指令。
- 需要录像时在机器人端新建空目录，运行 `~/quanta-codex-control/.venv/bin/python ~/quanta-codex-control/backup.py --profile desktop`。依赖 curl 和三路相机 HTTP 服务。在录像目录创建 `end` 文件结束采集。输出 MJPEG 和时间戳 CSV。

### 桌面实机接入

[桌面工位与实测记录](docs/desktop_workcell.md) 说明标准 MoveIt 服务、空载试动、读秤及三路录像。日常使用沿用上面的通用会话及命令。
