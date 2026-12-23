# 模型来源与适用范围

[两种装配](../config/assemblies.json)和[G1 夹爪](../config/gripper.json)只用于离线计算。仓库保留任务需要的运动学参数，原厂文件及网格可另存到 `config/local/`。日常启动不读取这些参考文件。

## 桌面双臂 FX001 从臂

采用 X Square Robot 的 [从臂装配 URDF](https://github.com/X-Square-Robot/sdk_robot/blob/fb48e143f78251ffc7fff12bd727f7e31b21ef38/urdf/desktop/slave/urdf/01_fx001_slave_a_asm.SLDASM.urdf)，版本为 `sdk_robot` 提交 `fb48e143f78251ffc7fff12bd727f7e31b21ef38`。原文件 6,683 字节，SHA-256 为 `c08510082f7e4fc4def0e0791134fa2454dffd063c559514dc6db696f9ca49ef`。

此文件包含四个固定关节。仓库保留两个臂安装座、相机支架和相机外壳的全部四组变换。文件未定义各臂内部关节、指尖、腕相机或光学外参。离线示例将从臂安装座与共用六轴模型的安装坐标系对齐，采用与轮式称量相同的 G1 工具。目标设备内链和工具尚未独立核实。

## 轮式 Quanta X1 Pro

称量基准来自原机 EX001 运行时展开文件 `quanta_full.urdf`，SHA-256 为 `03f25d2f8eaab776045b8c0aa7e81ba58148206f0fe6b7e084d3545829a3ca46`。留档未标明对应的原厂发行版本。`arm6.json`、G1 夹指和相机采用这份记录。轮式装配将重合的固定坐标系合并，省去底盘外形、动力学与网格。

同一 SDK 提交的[公开 EX001 文件](https://github.com/X-Square-Robot/sdk_robot/blob/fb48e143f78251ffc7fff12bd727f7e31b21ef38/urdf/quanta_x1/ex001_robot.urdf) SHA-256 为 `fbb450ae64447793d4f18cfb7f1f9655c09e1d0c1327d797fc6656d2727b2aa0`。该版本 J5 的 Y 偏移多 2.5 mm，夹指使用直线运动，头部和腕相机安装也有差异。不能将它的夹爪或相机参数混入原机参考链。

## G1 开度的含义

| 项目 | 量值 | 依据 |
|---|---|---|
| 电机关节模型范围 | 0 至 1.526 rad | 原机 URDF 的关节 limit。实体硬挡位置未实测 |
| 控制器配置参考 | 0 至 1.53 rad | 2026-11-13 留存的 G1 两侧控制器核对记录，不能外推到所有工具 |
| 当前任务指令范围 | 0 至 0.31 rad | 两份机型配置的 `motion.grip_max` 和 [planning.py](../planning.py) 的目标校验 |
| 单机实际开度与 TCP | 按设备记录 | ROS 反馈和现场标定，另存于本机 |

控制器配置、URDF 关节限位、任务指令和传感器反馈分别记录。修改离线参考 JSON 不会放宽控制端范围。

## 复核原始文件

在仓库根可选运行。第一条只下载固定版本的桌面装配文件。

```bash
mkdir -p config/local
curl -fL 'https://raw.githubusercontent.com/X-Square-Robot/sdk_robot/fb48e143f78251ffc7fff12bd727f7e31b21ef38/urdf/desktop/slave/urdf/01_fx001_slave_a_asm.SLDASM.urdf' -o config/local/fx001-slave.urdf
.venv/bin/python arm_model.py --profile desktop --urdf config/local/fx001-slave.urdf
```

程序显示文件摘要和结构差异。换行符变化也会改变摘要。桌面装配文件对照四个固定变换，完整机械臂模型按机型关节名对照六轴运动链及角度限位。结构比对不验证现场标定、实际夹持结果或碰撞净空。
