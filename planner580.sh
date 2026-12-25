#!/bin/bash
# Restore the planning-only process after the container has been recreated.
set -e
docker exec -i desktop-moveit_servo-1 bash -s <<'END'
set -e
source /opt/xr/bot/setup.bash
d=$(mktemp -d /tmp/quanta580.XXXXXX)
cp -aL /opt/xr/resources/desktop_robot_description/. "$d/"
cd "$d"
f=share/desktop_robot_description/urdf/desktop.xacro
sed -i '120s/base_width/0.580/;128s/base_width/0.580/' "$f"
export AMENT_PREFIX_PATH="$PWD:$AMENT_PREFIX_PATH"
xacro "$(ros2 pkg prefix --share desktop_moveit_config)/config/desktop_robot.urdf.xacro" > expanded.xml
python3 - <<'PY'
import xml.etree.ElementTree as ET
root=ET.parse('expanded.xml')
for side,y in [('left',.29),('right',-.29)]:
    xyz=root.find(f"joint[@name='{side}_arm_connector']/origin").get("xyz")
    if list(map(float,xyz.split())) != [.5,y,0.]:
        raise RuntimeError("Unexpected vendor installation")
PY
ln -sT "$PWD" /tmp/quanta580-active
exec /opt/xr/bot/x2robot_moveit/lib/x2robot_moveit/xr_moveit_server_node --ros-args -r __node:=quanta580 -r __ns:=/quanta580 -p moveit_config_package:=desktop_moveit_config -p planning_group:=four_arm -p joint_states_topic:=/joint_states -p execution_controller:=quanta580/no_controller -r /trajectory_planning:=/quanta580/trajectory_planning -r /moveit_homing_request:=/quanta580/disabled_home -r /moveit_joint_position_request:=/quanta580/disabled_joint -r /moveit_group_state_request:=/quanta580/disabled_group >planner.log 2>&1
END
