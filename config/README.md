# 机型、机械结构和现场参数

| 参数 | 位置 | 使用方法 |
|---|---|---|
| 轮式和桌面双臂的 SDK 型号、关节名、操作限位、控制器、容器和运动参数 | [wheeled.json](wheeled.json)、[desktop.json](desktop.json)、[settings.py](../settings.py) | 用 `--profile` 选择 |
| 原 EX001 的六个关节轴、父坐标系平移、原厂 URDF 限位和名义工具偏移 | [arm6.json](arm6.json) | 离线对照。执行时仍用机型配置和 [box.py](../box.py) 的解析运动学 |
| 双臂间距、安装座、升降关系、前相机 | [assemblies.json](assemblies.json) | [坐标系与零位](../docs/coordinate_frames.md) |
| G1 夹指、传动、TCP、腕相机 | [gripper.json](gripper.json) | [来源与不同开度范围](../docs/model_sources.md) |
| 安装位置、工具、容器覆盖项、运动开关 | `config/<机型>.local.json` | 按设备部分覆盖，机器人端可显式禁用运动，规划端需要对应的安装与工具参数 |
| 完整机型 URDF、网格、现场相机标定、工位点位 | 原机或 `config/local/` | 现场单独保留，该目录不提交 |

原机的完整 URDF 引用了底盘、升降、相机和夹爪等组件的外部网格。单独复制 XML 无法重建整机碰撞模型。现有控制调用机器人上的 MoveIt 服务，运行关节试动无需下载 URDF。实验室另做离线碰撞仿真时，应从对应机器配套取得展开后的 URDF、网格、SRDF 和场景配置。桌面版沿用六轴结构的假设尚待目标机器验证。

## 不接机器人时怎样规划

下面的命令从仓库根运行。两套标称模型都可以直接计算，不需要现场文件。桌面版的安装座采用厂家的 FX001 从臂装配，六轴和夹具采用与原机相同的假设。

```bash
.venv/bin/python arm_model.py --profile desktop --nominal
.venv/bin/python arm_model.py --profile wheeled --nominal --lift-m 0.4 --right 0.2 1.6 -1.3 0.6 0.1 0.2
.venv/bin/python arm_model.py --profile wheeled --grip-rad 0.31
```

第一条给出两臂全零时的基座、末端和相机位姿。第二条指定升降位移和右臂六个关节角。第三条显示 G1 指尖原点间距与开度参数。以下 Python 例子将右侧 TCP 沿根坐标系 X 方向移动 8 mm、Z 方向抬高 4 mm，生成离线关节轨迹。

```python
import numpy as np
from arm_model import nominal_profile
from box import fk, solve
from planning import path

c = nominal_profile("desktop")
arm = c["arms"]["right"]
q = np.array([0.24, 1.6, -1.3, 0.63, 0.1, 0.2])
p, r = fk(q, arm)
goal, residual = solve(q, p + [0.008, 0, 0.004], r, arm)
print("IK residual", residual)
samples = path(q, [[0.1, goal]], arm, c["motion"])
print(len(samples), fk(samples[-1], arm)[0])
```

`nominal_profile` 仅读取标称装配和仓库模板，忽略本机覆盖项。实机规划使用 `settings.profile(name="desktop")` 及自己的 `desktop.local.json`。在 `arms.left` 和 `arms.right` 中分别填写换算后的基座参数和实际 `tool_xyz`。与现场无关的纯关节试动仍可直接运行。

## 可选的离线对照

如果已有该机型的展开版 URDF，可以放在 `config/local/` 后对照。工具只读本地文件，不接管机器人，不写入配置。

```bash
.venv/bin/python arm_model.py
.venv/bin/python arm_model.py --profile desktop --urdf config/local/desktop.urdf
```

第二条自动区分 FX001 从臂装配文件和完整六轴链，见[版本与复核方法](../docs/model_sources.md)。原机 URDF 的 J2 上限为 3.6652 rad，历史工作配置为 3.44 rad。报告列出差异，保持已有配置不变。若实际轴向、连杆或中间固定关节不同，应依据目标模型调整运动学。修改参考 JSON 不会重写 `box.py`。

## 从安装座 TF 得到运动学参考点

`box.fk` 把前两段沿 J1 轴的位移合并到了参考点里。原 EX001 的两段长度为 61.3 mm 和 54.2 mm。

```text
base_xyz = 安装座平移 + 安装座旋转矩阵 × [0, 0, 0.1155]
base_rpy = 安装座朝向转成 XYZ 外旋弧度
```

已知参考结构一致时，把 `base_link ← left_arm_base_link` 或右侧的 TF 传给下列命令，顺序为 x y z qx qy qz qw。倾斜安装时也沿安装座自己的 Z 轴换算。下面是旧轮式左臂的示例。

```bash
.venv/bin/python arm_model.py --mount 0.192 0.266 0.760 0 0 0 1
```

结果的 `base_xyz` 为 `[0.192, 0.266, 0.8755]`。将现场换算的结果分别写到对应机型本地文件的 `arms.left`、`arms.right`。若输入来自已经换算好的参考点，请勿重复加偏移。升降轴或安装位置改变后，世界坐标也会变化。

`tool_xyz` 是末级连杆到所选 TCP 的局部偏移，单位米。原称量模型使用 `[0.217, 0, -0.010]`。夹爪开度和接触位置会影响实际抓持点。相机坐标要用光学坐标系的外参，不能用 TCP 代替。详见[视觉和操作](../examples/geometry.md)。
