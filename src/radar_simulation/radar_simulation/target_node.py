#!/usr/bin/env python3
"""Target node: scanner robot + ground radars + aerial drones."""

import math

import rclpy
from rclpy.node import Node
from radar_simulation_msgs.msg import Target, TargetList


class TargetNode(Node):
    """Publishes scanner, 3 ground radars and 2 aerial drones."""

    def __init__(self):
        super().__init__('target_node')
        self.declare_parameter('publish_rate', 30.0)
        rate = self.get_parameter('publish_rate').value

        self.entities = [
            {
                'id': 0, 'name': 'scanner_robot', 'is_scanner': True,
                'is_aerial': False, 'z': 0.0, 'z_amp': 0.0,
                'cx': 0.0, 'cy': 0.0, 'rx': 25.0, 'ry': 18.0,
                'omega': 0.40, 'phase': 0.0,
            },
            {
                'id': 1, 'name': 'mobile_radar_1', 'is_scanner': False,
                'is_aerial': False, 'z': 0.0, 'z_amp': 0.0,
                'cx': -5.0, 'cy': 8.0, 'rx': 28.0, 'ry': 18.0,
                'omega': 0.32, 'phase': 0.0,
            },
            {
                'id': 2, 'name': 'mobile_radar_2', 'is_scanner': False,
                'is_aerial': False, 'z': 0.0, 'z_amp': 0.0,
                'cx': 5.0, 'cy': -6.0, 'rx': 22.0, 'ry': 30.0,
                'omega': 0.28, 'phase': 2.1,
            },
            {
                'id': 3, 'name': 'mobile_radar_3', 'is_scanner': False,
                'is_aerial': False, 'z': 0.0, 'z_amp': 0.0,
                'cx': 8.0, 'cy': 10.0, 'rx': 35.0, 'ry': 15.0,
                'omega': 0.38, 'phase': 4.0,
            },
            {
                'id': 4, 'name': 'aerial_drone_1', 'is_scanner': False,
                'is_aerial': True, 'z': 12.0, 'z_amp': 3.0,
                'cx': -10.0, 'cy': -5.0, 'rx': 25.0, 'ry': 20.0,
                'omega': 0.22, 'phase': 1.0,
            },
            {
                'id': 5, 'name': 'aerial_drone_2', 'is_scanner': False,
                'is_aerial': True, 'z': 18.0, 'z_amp': 4.0,
                'cx': 12.0, 'cy': 5.0, 'rx': 30.0, 'ry': 12.0,
                'omega': 0.30, 'phase': 3.5,
            },
            {
                'id': 6, 'name': 'aerial_drone_3', 'is_scanner': False,
                'is_aerial': True, 'z': 10.0, 'z_amp': 5.0,
                'cx': 0.0, 'cy': 15.0, 'rx': 20.0, 'ry': 25.0,
                'omega': 0.26, 'phase': 5.0,
            },
        ]

        self.start_time = self.get_clock().now()
        self.publisher_ = self.create_publisher(TargetList, '/truth', 10)
        self.timer = self.create_timer(1.0 / rate, self.publish_targets)
        self.get_logger().info(
            'Target node: scanner + 3 yer radar + 3 hava drone.'
        )

    def _entity_state(self, ent, t):
        theta = ent['omega'] * t + ent['phase']
        x = ent['cx'] + ent['rx'] * math.cos(theta)
        y = ent['cy'] + ent['ry'] * math.sin(theta)
        z = ent['z'] + ent['z_amp'] * math.sin(ent['omega'] * t * 0.7)
        vx = -ent['rx'] * ent['omega'] * math.sin(theta)
        vy = ent['ry'] * ent['omega'] * math.cos(theta)
        speed = math.hypot(vx, vy)
        heading = math.atan2(vy, vx)
        return x, y, z, vx, vy, speed, heading

    def publish_targets(self):
        t = (self.get_clock().now() - self.start_time).nanoseconds * 1e-9
        msg = TargetList()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'world'

        for ent in self.entities:
            x, y, z, vx, vy, speed, heading = self._entity_state(ent, t)
            target = Target()
            target.id = ent['id']
            target.name = ent['name']
            target.is_scanner = ent['is_scanner']
            target.is_aerial = ent['is_aerial']
            target.x = x
            target.y = y
            target.z = z
            target.vx = vx
            target.vy = vy
            target.speed = speed
            target.heading = heading
            msg.targets.append(target)

        self.publisher_.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = TargetNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
