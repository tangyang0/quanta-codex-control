# 复用定位、抓取和倾倒

这些函数接受观测和标定，输出坐标、姿态或关节路点，不会连接设备。单位为米、弧度和像素。角度名带 `_deg` 的参数用度。所有参与计算的物体、相机和 TCP 使用同一基准坐标系。

## 选合适的定位方式

| 现场已知内容 | 调用方式 | 结果 |
|---|---|---|
| 盒沿像素与盒沿平面高度 | `on_plane(camera, uv, z_m)` | 对应的三维位置 |
| 至少两个不同视点的同一物理点 | `triangulate([(cam1, uv1), (cam2, uv2)])` | 三维点及每个视角的重投影误差，单位像素 |
| 深度图、彩色图、各自的标定与彩色图区域 | `depth_points(depth_m, depth_cam, color_cam, roi)` | 投影到该矩形内的三维点，空区域返回空数组 |

图中目标像素由观察者或检测程序提供。只有一幅 RGB 图且深度未知时，像素对应空间中的一条射线。用有基线的不同视点或一个已知平面补足深度。同一帧的腕部相机需要对应时刻的 TF。若盒子移动，先重新对应角点。不同分辨率的图像不能直接共用像素下标。

```python
from vision.calibration import Camera, fit_extrinsics
from vision.localization import on_plane, triangulate, ros_depth, depth_points

# info 包含 k、d、tf，tf 为光学坐标系相对于基座的 [x,y,z,qx,qy,qz,qw]。
camera = Camera.from_ros(info)
edge_xyz = on_plane(camera, edge_uv, rim_height_m)
xyz, errors_px = triangulate([(camera, corner_uv), (wrist_camera, wrist_uv)])

# 若有至少三对不共线的相机三维点与基座三维点，可拟合刚体外参。
T, rms_m = fit_extrinsics(camera_xyz, base_xyz)
camera = Camera.from_ros(info, T)
points = depth_points(ros_depth(image), depth_camera, camera, color_roi)
```

`ros_depth` 接受保存在字典里的 ROS Image，支持 16UC1 毫米和 32FC1 米。ROI 顺序是左、上、右、下。先看有效点和分布，再选物料表面或盒沿。靠近边缘时区域可能同时包含盒壁和背景。重投影误差小仍可能有深度偏差，尤其是两视线近平行时。

## 取放、试提和倾倒

- `Pose(xyz, rotation)` 的旋转矩阵将工具方向变到基座。用 `Pose.from_joints(q, arm)` 计算当前 TCP，`arm` 来自[当前设备](../config/README.md)。左右两臂的安装变换不同。
- `pick_sites(center, axis, offsets_m)` 沿观察到的料面生成取料候选。相邻抓点的具体间隔由物料和可用区域决定。
- `rim_grasp(a, b, rotation, fraction=0.5, contact_in_tool=offset)` 把指尖接触点放到实测盒沿的指定位置。姿态由现场盒沿方向和夹具决定。假如实际接触点偏离 TCP，用工具系中的 offset 补偿。
- `assess_gap(closed, lifted, empty=..., noise=..., max_drift=...)` 以相同目标开度下的空夹实测为基准，返回 `unknown`、`empty`、`contact`、`shifted`、`lost_contact` 或 `retained`。开度只能提示接触和变化。看试提后盒沿是否跟随、秤读数是否变化，单次夹爪读数无法推算颗粒重量。
- `carry` 先提起再平移和下降。参数 `clearance_z` 是 TCP 跨越高度。根据盒底、手指、障碍高度和负载实际尺寸选取。原厂碰撞场景可能缺少所持物体。

下面的输入均为当前工位测量值。[离线示例](weigh/preview.py)提供一组可运行的数值。

```python
from manipulation.grasp import rim_grasp
from manipulation.pour import pivot_path, edge_trace
from manipulation.transport import joint_steps
from planning import path

grasp = rim_grasp(a, b, rotation, contact_in_tool=offset)
arc = pivot_path(grasp, free_edge, receiver_center,
                 held_edge=held_edge, clearance_m=clearance,
                 angle_deg=angle, samples=steps)
# arc[0] 是出料边对齐后、盒子仍水平的姿态。q0 是到位时该侧实测的六个关节角。
turn = joint_steps(q0, arm, arc[1:], turn_speed)
samples = path(q0, turn, arm, config["motion"])
predicted_lip = edge_trace(samples, arm, grasp.to_tool(free_edge))
```

`held_edge` 和 `free_edge` 取自夹住时水平盒子的两条对边中心。`receiver_center` 位于目标盒上沿平面。规划绕出料边中心旋转，使夹持侧上升。倾倒后按相反顺序扶正。实际载荷可能滑动，出料有宽度且颗粒有惯性。检查两角的预测位置、落点余量和实际画面，不能只看中心点。遇到不可达姿态应调整对齐位置、握法或姿态再求解。

[Segment](../manipulation/plan.py) 把最新 `ready` 和新路点组装成 `client.py` 可读的计划。移动的速度可给单个值，也可每个路点一个值。同一动作中改变速度无需拆成多个停顿。只有执行端收到已授权计划后才做在线 MoveIt 检查和指令下发。
