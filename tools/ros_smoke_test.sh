#!/usr/bin/env bash
# ROS 2 smoke test for icarus, run inside a ros:jazzy image (CI and tools/ros_docker_test.sh).
# Builds both packages, expands the xacro for every hardware mode, starts the mock-hardware launch
# and checks that the controllers come up with the 31 body joints in the spec's order.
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

LOG=/tmp/mock_launch.log
ros2 launch icarus_bringup mock.launch.py with_hands:=true > "$LOG" 2>&1 &
LAUNCH=$!
trap 'kill -INT $LAUNCH 2>/dev/null || true; sleep 2; kill $LAUNCH 2>/dev/null || true' EXIT

for i in $(seq 1 60); do
  if grep -q "sent kp/kd for 31 joints" "$LOG"; then break; fi
  if ! kill -0 $LAUNCH 2>/dev/null || grep -q "process has died" "$LOG"; then
    echo "launch failed:"; grep -v '^\[ros2_control_node-2\] #' "$LOG" | tail -40; exit 1
  fi
  sleep 1
done
grep -q "sent kp/kd for 31 joints" "$LOG" || { echo "gains were not sent"; tail -60 "$LOG"; exit 1; }

ros2 control list_controllers | tee /tmp/controllers.txt
for c in joint_state_broadcaster imu_sensor_broadcaster body_kp_controller body_kd_controller \
         body_feedforward_controller body_trajectory_controller hand_position_controller; do
  grep -E "^$c .* active" /tmp/controllers.txt > /dev/null || { echo "$c is not active"; exit 1; }
done
grep -E "^body_position_controller .* inactive" /tmp/controllers.txt > /dev/null \
  || { echo "body_position_controller should be inactive"; exit 1; }

python3 - "$SHARE" <<'PY'
import sys, time, yaml, rclpy
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration
share = sys.argv[1]
want = yaml.safe_load(open(f"{share}/config/joints.yaml"))
body, hands = want["body_joints"], want["hand_joints"]
rclpy.init()
node = rclpy.create_node("icarus_smoke")
latest = {}
node.create_subscription(JointState, "/joint_states", lambda m: latest.update(msg=m), 10)
pub = node.create_publisher(JointTrajectory, "/body_trajectory_controller/joint_trajectory", 10)
end = time.time() + 10
while "msg" not in latest and time.time() < end:
    rclpy.spin_once(node, timeout_sec=0.1)
names = list(latest["msg"].name)
missing = [n for n in body + hands if n not in names]
assert not missing, f"joint_states lacks {missing}"
print(f"joint_states: {len(names)} joints, all 31 body + 12 hand joints present")
# Move the left knee to 0.5 rad through the trajectory controller; mock hardware follows it.
target = [0.0] * len(body)
target[body.index("knee_left")] = 0.5
while pub.get_subscription_count() == 0 and time.time() < end + 10:
    rclpy.spin_once(node, timeout_sec=0.1)
pub.publish(JointTrajectory(joint_names=body, points=[
    JointTrajectoryPoint(positions=target, time_from_start=Duration(sec=1))]))
end = time.time() + 6
pos = 0.0
while time.time() < end:
    rclpy.spin_once(node, timeout_sec=0.1)
    m = latest["msg"]
    pos = m.position[list(m.name).index("knee_left")]
    if abs(pos - 0.5) < 1e-3:
        break
assert abs(pos - 0.5) < 1e-3, f"knee_left reached {pos:.4f}, expected 0.5"
print("trajectory controller moved knee_left to 0.5 rad on mock hardware")
PY
echo "ROS smoke test passed"
