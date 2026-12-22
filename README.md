# Quanta X1 Pro 双臂控制

本项目从 19.42 g 称重演示中提取控制程序，适用于同型号设备的迁移起点。新封装通过离线测试，尚未在第二台机器人上试机。

| 位置 | 运行内容 |
|---|---|
| 本机 | Codex、项目 Skill、视觉判断、动作规划、client.py。SSH 每次发送一段计划 |
| 机器人主机 | server.py 常驻会话、200 Hz 关节插值、SDK 心跳与关节位置下发、状态监测、可选录像 |
| 机器人已有容器 | SDK 服务、ROS 2 关节订阅、MoveIt 状态检查、原厂 Mode 9 |

两边部署同一版本。SDK 仅连接机器人本机 127.0.0.1:50051。无需 Wall-X 模型、云端密钥、dream_quanta 或网页操作。录像使用额外的 8088 相机服务。

## 本机离线验证

解压后在项目根目录执行。建议 Python 3.11 或 3.12。两端各自创建环境，不复制虚拟环境。

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python doctor.py
.venv/bin/python -m unittest -v
.venv/bin/python rehearse.py
```

rehearse.py 用历史起点生成两批投料、提盒、倾倒、放回和收臂等 12 段参考计划，在临时目录检查轨迹和关节界限。无网络、无 ROS、无实机动作，不验证真实碰撞、夹持或回零。examples/weigh 的参考坐标、16+2 抓取次数、秤区像素仅用于重建旧案例。led.py 不检测负号，须复核图像。

## 第二台机器人

先在本机 SSH 配置中给新设备设置独立别名，例如 quanta2，核对主机指纹与设备身份。将项目放在机器人主机的 ~/quanta-codex-control。以下命令用于首次部署，目标目录已存在时先核对版本。归档仅含 Git 已提交文件。

```bash
git archive --prefix=quanta-codex-control/ HEAD | ssh quanta2 'cd ~ && test ! -e quanta-codex-control && tar -xf -'
```

若从 ZIP 部署，直接将 ZIP 解压至机器人家目录。机器人上执行以下步骤。只读诊断会启动临时 ROS 订阅并在本地写诊断日志，不申请控制权、不切模式、不下发运动。

```bash
cd ~/quanta-codex-control
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
cp -n config/example.json config/local.json
.venv/bin/python doctor.py --robot
```

核查下列内容，保留本机独立的 config/local.json。

1. 对照 hostname、厂家版本及接口描述。robot_sdk/sdk_descriptor.pb 来自第一台，协议不同时应从目标设备重新导出并核对。容器名可配置，环境脚本路径与 ROS 服务名见 doctor.py、server.py 和 home.py。需要 Docker 访问权限。相机缺失不影响纯关节诊断。
2. 实测左右臂关节顺序、方向、零位、上下界、夹爪开度和 TCP。box.py 的历史 FK 使用右臂基座参数，左臂在同一坐标系下额外加 [0, 0.532, 0] m，左臂 IK 反向减去该偏移。固定版需要对照 URDF 和实测，安装高度变化会影响桌面坐标。只有核对并修正后才设置 geometry_verified。
3. 标定相机与工作台，核对原厂保护、现场急停、夹爪负载、回零路径和 MoveIt 场景。check_path.py 对轨迹抽样，无法感知未建模的障碍和手持盒。重新规划后确认 scene_verified。工位变动时清除此标志。
4. 现场具备运行条件、有明确运动任务时，填入机器人实际 hostname 并设置 motion_enabled 为 true。首次试机先验证低速、短距离空载运动，后续逐一验证夹爪和回零。示例限值来自旧程序，不能替代设备规格。停止调试后关闭 motion_enabled。

## 实机协议

在本机运行 `.venv/bin/python client.py --live quanta2` 会申请控制权、切换模式。仅在已授权的实机任务中使用。机器人端会话通过 SSH 启动，无须手动启动第二个服务。每次收到 ready 后，在客户端标准输入传入一个本机 JSON 文件路径。空闲约 60 秒结束，输入 exit 退出，不自动回零。每次启动都重读配置。会话断开后重新读取设备状态。网络中断检测存在延迟，不能代替现场急停。不要依靠会话超时维持带载夹持。

| JSON 字段 | 含义 |
|---|---|
| name | 计划名称 |
| start | 依据最新 ready 生成的 12 个关节角，左六右六，rad |
| arm | 0 左臂，1 右臂，每段计划只动一臂，回零例外 |
| parts | 有序动作列表。轨迹项为 [动作名, [[速度 m/s, 六关节目标 rad], ...]]，夹爪项为 [动作名, SDK 开度]。末项可用 ["home", 0] 请求双臂 Mode 9 |

client.py 自动绑定本轮令牌，不重发失败计划。服务端启动及执行会改变设备状态。运动目标峰值 0.30 m/s，关节规划 1.12 rad/s，加速度规划 3.91 rad/s²，夹爪开合各 0.5 s。反馈 worker 每个话题最多约 50 Hz，200 Hz 控制循环复用最新样本。默认 SDK 开度指令限定 0–0.31，未换算为毫米。回零前要先撤到近零位，home.py 使用原厂到位服务。日志由标准输出及机器人 logs/ticks.log 提供。

可选录像在机器人端新的空目录运行项目的 backup.py，通过 curl 采集 front、left、right，创建 end 文件停止。输出 MJPEG 和接收时间戳 CSV。原 Demo 的后期合成和特定时段剪辑未包含在本仓库。
