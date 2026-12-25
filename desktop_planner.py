"""Planning only. Runs inside the manufacturer's desktop ROS container."""
import json
import math
import sys
import time


def request_plan(node, client, state, goal, group):
    import rclpy
    from x2robot_msgs.srv import TrajectoryPlanRequest
    req = TrajectoryPlanRequest.Request()
    req.group_name = group
    req.start_state_joint_names = list(state)
    req.start_states = list(state.values())
    req.goal_state_joint_names = list(goal)
    req.goal_states = list(goal.values())
    req.tolerance_above = [0.0] * len(goal)
    req.tolerance_below = [0.0] * len(goal)
    future = client.call_async(req)
    rclpy.spin_until_future_complete(node, future, timeout_sec=5)
    if not future.done():
        raise TimeoutError("No planning response")
    result = future.result()
    trajectory = result.trajectory
    return dict(code=result.error_code, names=list(trajectory.joint_names),
                points=[[p.time_from_start.sec + p.time_from_start.nanosec / 1e9,
                         *p.positions] for p in trajectory.points])


def connect():
    import rclpy
    from x2robot_msgs.srv import TrajectoryPlanRequest
    node = rclpy.create_node("quanta_plan_only")
    client = node.create_client(TrajectoryPlanRequest, "/quanta580/trajectory_planning")
    if not client.wait_for_service(timeout_sec=4):
        raise RuntimeError("No /quanta580/trajectory_planning")
    return node, client


def run(data, node, client):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import JointState
    samples = []
    sub = node.create_subscription(JointState, "/joint_states", samples.append, qos_profile_sensor_data)
    deadline = time.monotonic() + 3
    while not samples and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_subscription(sub)
    if not samples:
        raise RuntimeError("No /joint_states")
    msg = samples[-1]
    state = dict(zip(msg.name, msg.position, strict=True))
    if not all(map(math.isfinite, state.values())):
        raise ValueError("Bad feedback")
    names = data["names"]
    if len(names) != 12 or len(set(names)) != 12:
        raise ValueError("Expected twelve slave joints")
    if len(msg.name) != len(state) or any(abs(state[k]-v) > .008 for k,v in
                                         zip(names, data["start"], strict=True)):
        raise RuntimeError("Start changed")
    # Use the measured, complete state, including master joints and grippers.
    plans = []
    for target in data["targets"]:
        goal = {k:v for k,v in state.items() if "_joint" in k}
        goal.update(zip(names, target, strict=True))
        result = request_plan(node, client, state, goal, "four_arm")
        verify(result, state, goal)
        plans.append(result)
        state.update(goal)
    return plans


def verify(result, state, goal):
    """Accept only a monotone straight line, so retiming preserves geometry."""
    names = result["names"]
    points = result["points"]
    if (result["code"] != 1 or len(points) < 2 or len(names) != len(goal)
            or set(names) != set(goal)):
        raise ValueError(f"Invalid planning response, code {result['code']}")
    delta = [goal[k] - state[k] for k in names]
    axis = max(range(len(delta)), key=lambda i: abs(delta[i]))
    if abs(delta[axis]) < 1e-8:
        raise ValueError("Empty movement")
    previous, last = -1.0, 0.0
    for index, (t, *q) in enumerate(points):
        if (len(q) != len(names) or not all(map(math.isfinite, [t, *q]))
                or t <= previous or (index == 0 and t != 0)):
            raise ValueError("Malformed trajectory")
        u = (q[axis] - state[names[axis]]) / delta[axis]
        if u < last-1e-8 or u > 1+1e-8 or (not index and abs(u) > 1e-8):
            raise ValueError("Trajectory timing or direction")
        for k, value, d in zip(names, q, delta, strict=True):
            if abs(value - state[k] - u*d) > 1e-7:
                raise ValueError(f"Detour or inactive joint movement: {k}")
        previous, last = t, u
    if abs(last-1) > 1e-8:
        raise ValueError("Goal not reached")


if __name__ == "__main__":
    import rclpy
    rclpy.init(args=[])
    try:
        node, client = connect()
        requests = map(json.loads, sys.stdin) if "--stream" in sys.argv else [json.load(sys.stdin)]
        for data in requests:
            print(json.dumps(run(data, node, client), allow_nan=False), flush=True)
    finally:
        rclpy.shutdown()
