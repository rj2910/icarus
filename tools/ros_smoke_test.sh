#!/usr/bin/env bash
# ROS 2 smoke test for icarus, run inside a ros:jazzy image (CI and tools/ros_docker_test.sh).
# Builds the workspace, expands the xacro for every hardware mode, then brings the robot up on mock
# hardware and checks the controllers and a motor-space move. If kokalos is in the workspace
# (src/kokalos), it does the same with hardware:=real kokalos_mock:=true: the real plugin on
# kokalos's simulated buses, through the same launch file and controllers.
set -eo pipefail
source /opt/ros/jazzy/setup.bash
WS=${WS:-/ws}
cd "$WS"
colcon build --symlink-install --event-handlers console_direct- 2>&1 | tail -5
source install/setup.bash

SHARE=$(ros2 pkg prefix icarus_description)/share/icarus_description
for hw in mock mujoco real; do
  xacro "$SHARE/urdf/humanoid_streamlined.urdf.xacro" hardware:=$hw with_hands:=true > /tmp/$hw.urdf
  check_urdf /tmp/$hw.urdf > /tmp/$hw.check
  grep -q "Successfully Parsed XML" /tmp/$hw.check
  echo "xacro + check_urdf ok: $hw ($(grep -c '<joint name' /tmp/$hw.urdf) joint tags)"
done

manager_gone() {  # wait until no controller_manager is on the graph (a previous launch has exited)
  for i in $(seq 1 30); do
    # --no-daemon: the ros2 daemon's graph cache can list a node for a while after it exits
    ros2 node list --no-daemon 2>/dev/null | grep -q '^/controller_manager$' || return 0
    sleep 1
  done
  echo "a controller_manager from an earlier launch is still running"; return 1
}

bringup() {  # bringup <label> <launch args...>
  local label=$1; shift
  local log=/tmp/launch_$label.log
  manager_gone
  echo "== $label: ros2 launch icarus_bringup bringup.launch.py $*"
  # own process group, so stopping it stops every node it started
  setsid ros2 launch icarus_bringup bringup.launch.py "$@" > "$log" 2>&1 &
  local pid=$!
  stop() { kill -INT -- -$pid 2>/dev/null; for i in $(seq 1 15); do kill -0 $pid 2>/dev/null || break; sleep 1; done
           kill -KILL -- -$pid 2>/dev/null || true; wait $pid 2>/dev/null || true; }
  fail() { echo "$1"; echo "--- launch log ($log), last 60 lines:"; grep -v '#[0-9]* *Object' "$log" | tail -60; stop; return 1; }
  local up=0
  for i in $(seq 1 60); do
    if ! kill -0 $pid 2>/dev/null || grep -q "process has died" "$log"; then
      echo "launch failed:"; grep -v "#[0-9]* *Object" "$log" | tail -40; stop; return 1
    fi
    if ros2 control list_controllers 2>/dev/null | grep -E "^motor_position_controller .* inactive" >/dev/null; then
      up=1; break
    fi
    sleep 1
  done
  [ $up = 1 ] || { fail "controllers did not come up"; return 1; }
  ros2 control list_controllers | tee /tmp/controllers_$label.txt
  for c in joint_state_broadcaster motor_trajectory_controller hand_position_controller; do
    grep -E "^$c .* active" /tmp/controllers_$label.txt > /dev/null || { fail "$c is not active"; return 1; }
  done
  python3 - "$SHARE" <<'PY' || { fail "motion check failed"; return 1; }
import sys, time, yaml, rclpy
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration
share = sys.argv[1]
table = yaml.safe_load(open(f"{share}/config/joints.yaml"))
motors, hands = table["motor_order"], table["hand_joints"]
rclpy.init()
node = rclpy.create_node("icarus_smoke")
latest = {}
node.create_subscription(JointState, "/joint_states", lambda m: latest.update(msg=m), 10)
pub = node.create_publisher(JointTrajectory, "/motor_trajectory_controller/joint_trajectory", 10)
end = time.time() + 10
while "msg" not in latest and time.time() < end:
    rclpy.spin_once(node, timeout_sec=0.1)
names = list(latest["msg"].name)
missing = [n for n in motors + hands if n not in names]
assert not missing, f"joint_states lacks {missing}"
print(f"joint_states: {len(names)} joints; all 31 motors (motor space) + 12 fingers present")
start = dict(zip(names, latest["msg"].position))
target = [start[n] for n in motors]
goal = {"ankle_a_left": start["ankle_a_left"] + 0.2, "knee_left": 0.5}
for n, v in goal.items():
    target[motors.index(n)] = v
while pub.get_subscription_count() == 0 and time.time() < end + 10:
    rclpy.spin_once(node, timeout_sec=0.1)
pub.publish(JointTrajectory(joint_names=motors, points=[
    JointTrajectoryPoint(positions=target, time_from_start=Duration(sec=1))]))
end = time.time() + 8
err = {}
while time.time() < end:
    rclpy.spin_once(node, timeout_sec=0.1)
    m = latest["msg"]
    pos = dict(zip(m.name, m.position))
    err = {n: abs(pos[n] - v) for n, v in goal.items()}
    if max(err.values()) < 2e-3:
        break
assert max(err.values()) < 2e-3, f"did not reach the goal: errors {err}"
print("motor_trajectory_controller moved ankle_a_left by 0.2 rad and knee_left to 0.5 rad")
PY
  [ $? = 0 ] || { fail "motion check failed"; return 1; }
  stop
  manager_gone
  echo "== $label passed"
}

bringup mock hardware:=mock with_hands:=true
if ros2 pkg prefix kokalos >/dev/null 2>&1; then
  bringup kokalos_mock hardware:=real kokalos_mock:=true
else
  echo "(kokalos not in the workspace: skipping hardware:=real kokalos_mock:=true)"
fi
echo "ROS smoke test passed"
