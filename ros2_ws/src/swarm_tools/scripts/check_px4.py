#!/usr/bin/env python3
"""Read one PX4 vehicle_status message without commanding the aircraft."""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from px4_msgs.msg import VehicleStatus


class PX4Status(Node):
    def __init__(self):
        super().__init__('swarm_status_check')
        self.received = False
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(VehicleStatus, '/fmu/out/vehicle_status', self.on_status, qos)

    def on_status(self, msg):
        print(f'PX4 connected: system_id={msg.system_id}, arming_state={msg.arming_state}, '
              f'nav_state={msg.nav_state}, failsafe={msg.failsafe}', flush=True)
        self.received = True


def main():
    rclpy.init()
    node = PX4Status()
    start = node.get_clock().now()
    try:
        while rclpy.ok() and not node.received:
            rclpy.spin_once(node, timeout_sec=1.0)
            if (node.get_clock().now() - start).nanoseconds > 12_000_000_000:
                print('No /fmu/out/vehicle_status received. Check MicroXRCEAgent logs and '
                      'PX4 uxrce_dds_client status.', flush=True)
                break
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
