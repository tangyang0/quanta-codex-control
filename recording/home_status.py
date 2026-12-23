"""Query the desktop home sensor and controller mode without changing mode."""

import time

import rclpy
from protocol.msg import EnumControllerMode, ModeControllerEnabledStatus
from protocol.srv import RequestIsAtHome
from rclpy.qos import qos_profile_sensor_data

rclpy.init()
n = rclpy.create_node("desktop_home_observer")
key = "/realtime_controller_manager/"
data = []
n.create_subscription(
    ModeControllerEnabledStatus,
    key + "mode_controller_enabled_status",
    data.append,
    qos_profile_sensor_data,
)
c = n.create_client(RequestIsAtHome, key + "is_robot_at_home")
if not c.wait_for_service(timeout_sec=4):
    raise RuntimeError("No status service")
f = c.call_async(RequestIsAtHome.Request())
rclpy.spin_until_future_complete(n, f, timeout_sec=3)
t = time.monotonic()
while not data and time.monotonic() - t < 3:
    rclpy.spin_once(n, timeout_sec=0.1)
print(
    "Homing enum",
    EnumControllerMode.CONTROLLER_MODE_ROBOT_HOMING,
    "idle enum",
    EnumControllerMode.CONTROLLER_MODE_IDLE,
)
print(
    "Home check", f.result(), "current mode", data[-1].mode if data else "unavailable"
)
n.destroy_node()
rclpy.shutdown()
