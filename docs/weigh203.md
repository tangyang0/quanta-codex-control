# 固定双臂称量与连续倾倒

在设备端 config/desktop.local.json 中设置 `"weigh_policy": "desktop"`，计划标记 `task = weigh`。控制端核对 SDK 机型，按当前工位生成路径。称量策略不读取主机名或设备编号。旧配置 weigh202、weigh203 仍可使用，前者继续要求厂家规划接口。修改配置后重新建立常驻会话。

标准检查接口默认使用 /check_state_validity，也可设置 validity_service。选用厂家接口时设置 planner = trajectory_planning 并配置 planner 容器。每个会话复用客户端，每份计划重新获取关节反馈并检查轨迹。

控制端从 config/weigh203.json 读取各阶段的速度，替换计划中的手填速度。夹爪单次 0.50 秒，关节速度上限 1.12 rad/s，加速度上限 3.91 rad/s²，插值频率 200 Hz。沿用轮式原版的自适应高斯平滑。左臂投料用 workflow.batch 一次提交已确定的批次。

| 阶段 | 末端目标 mm/s |
| --- | ---: |
| 空载、移开、撤离到近零位 | 300 |
| 取料末段 | 53 |
| 左臂带料 | 100 → 170 → 230 → 300 → 200 |
| 右沿下降、试提、起升 | 43、26、35 |
| 持盒横移、送回 | 145、150 |
| 初倾、出料、反转 | 54、29、90 |
| 降低、落座、退出盒沿 | 41、14、65 |

用当前画面确认位置，求解各段关节路径。相邻观察点之间只发一条计划。不要逐路点等待 ready。举例，已确认右爪试提稳定后，可由调用端组合起升与横移。

```python
from weigh203 import sequence
plan = sequence(ready_joints, 1, "move_box", [
    ("lift", lift_waypoints),
    ("cross", cross_waypoints),
])
```

## 一次提交完整倾倒弧线

根据当前画面的夹持点、出料边、目标盒中心和净空求解。试提稳定并确认横移对准后，保持夹紧，将同一方向的全部路点放进一次请求。以下示例只生成计划。

```python
from manipulation.pour import pivot_path
from examples.weigh import workflow

arc = pivot_path(grasp, free_edge, receiver_rim_center,
                 clearance_m=clearance, angle_deg=angle, samples=26)
pour = workflow.tilt(cfg, ready_joints, arc)
```

arc[0] 是已对准的起点。后面 26 个路点组成一个运动块，前 14 点上限 54 mm/s，其余上限 29 mm/s。扶正上限 90 mm/s。实际规划沿用轮式计时，按相邻关节目标间估算的末端距离除以 0.36 秒（倾倒）或 0.19 秒（扶正），在阶段上限内取值。最终用实测起点计算，整段平滑后进行碰撞检查。

倾倒后检查残留和夹持姿态。确认几何关系仍成立后，用最新反馈调用 `workflow.tilt(cfg, latest_joints, arc, reverse=True)`，一次完成扶正。夹持变化或跟踪中断时重新定位和规划。同一请求中的相邻 tilt_start、finish_pour 可自动衔接。独立请求无法跨越等待合并，夹爪动作、试提、称重、换向和落座仍分开处理。

tcp_speed 记录最快 100 ms 窗口的末端速度、最大跟踪滞后 peak_lag_rad 和播放暂停时长 hold_s。below_90pct 是诊断提示。观察和请求之间的等待不计入 hold_s。
