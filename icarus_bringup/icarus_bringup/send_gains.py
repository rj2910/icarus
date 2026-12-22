"""Send kp, kd and zero feedforward torque to the body joints once, then exit.

The MIT-mode interfaces start at zero, so the robot is limp until this runs. gain_scale (default
0.3 for first power-on; use 1.0 in simulation) multiplies the sim gains from
config/humanoid_streamlined_gains.yaml. iapyx will own the real gains; these are not tuned on
hardware.
"""
import sys

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray


class SendGains(Node):

    def __init__(self):
        super().__init__('send_gains')
        default = get_package_share_directory('icarus_bringup') + \
            '/config/humanoid_streamlined_gains.yaml'
        self.declare_parameter('gains_file', default)
        self.declare_parameter('gain_scale', 0.3)
        self.declare_parameter('timeout_s', 30.0)

    def run(self) -> bool:
        path = self.get_parameter('gains_file').value
        scale = float(self.get_parameter('gain_scale').value)
        if not 0.0 <= scale <= 1.0:
            self.get_logger().error(f'gain_scale must be between 0 and 1, got {scale}')
            return False
        with open(path) as f:
            gains = yaml.safe_load(f)
        n = len(gains['joints'])
        out = {
            'body_kp_controller': [k * scale for k in gains['kp']],
            'body_kd_controller': [k * scale for k in gains['kd']],
            'body_feedforward_controller': [0.0] * n,
        }
        pubs = {c: self.create_publisher(Float64MultiArray, f'/{c}/commands', 10) for c in out}
        deadline = self.get_clock().now().nanoseconds + self.get_parameter('timeout_s').value * 1e9
        while rclpy.ok() and any(p.get_subscription_count() == 0 for p in pubs.values()):
            if self.get_clock().now().nanoseconds > deadline:
                self.get_logger().error('timed out waiting for the kp/kd/feedforward controllers')
                return False
            rclpy.spin_once(self, timeout_sec=0.1)
        for _ in range(3):  # a few times, in case a subscriber is still connecting
            for c, values in out.items():
                pubs[c].publish(Float64MultiArray(data=values))
            rclpy.spin_once(self, timeout_sec=0.2)
        self.get_logger().info(f'sent kp/kd for {n} joints at {scale:.2f} x the sim gains')
        return True


def main():
    rclpy.init()
    node = SendGains()
    ok = node.run()
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if ok else 1)
