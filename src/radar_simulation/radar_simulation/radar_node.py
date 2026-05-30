#!/usr/bin/env python3
"""Radar node: mobile scanner robot detects other moving radars."""

import math
import random

import rclpy
from rclpy.node import Node
from radar_simulation_msgs.msg import TargetList, Detection
from radar_simulation.alpha_beta_filter import normalize_angle, angle_difference, polar_to_cartesian


class RadarNode(Node):
    """Radar mounted on moving scanner robot, detects mobile radar targets."""

    def __init__(self):
        super().__init__('radar_node')

        self.declare_parameter('max_range', 80.0)
        self.declare_parameter('beam_width_deg', 8.0)
        self.declare_parameter('rotation_speed_deg', 90.0)
        self.declare_parameter('range_noise_std', 0.8)
        self.declare_parameter('bearing_noise_std_deg', 1.5)
        self.declare_parameter('publish_rate', 30.0)

        self.max_range = self.get_parameter('max_range').value
        self.beam_width = math.radians(self.get_parameter('beam_width_deg').value)
        self.rotation_speed = math.radians(
            self.get_parameter('rotation_speed_deg').value
        )
        self.range_noise = self.get_parameter('range_noise_std').value
        self.bearing_noise = math.radians(
            self.get_parameter('bearing_noise_std_deg').value
        )
        rate = self.get_parameter('publish_rate').value

        self.azimuth = 0.0
        self.targets = None
        self.start_time = self.get_clock().now()

        self.sub = self.create_subscription(
            TargetList, '/truth', self.truth_callback, 10
        )
        self.det_pub = self.create_publisher(Detection, '/detections', 10)
        self.timer = self.create_timer(1.0 / rate, self.publish_detection)

        self.get_logger().info(
            'Radar node: hareketli scanner robot, 3 hedef tespiti.'
        )

    def truth_callback(self, msg: TargetList):
        self.targets = msg

    def _scanner(self):
        if not self.targets:
            return None
        for t in self.targets.targets:
            if t.is_scanner:
                return t
        return self.targets.targets[0] if self.targets.targets else None

    def publish_detection(self):
        dt = (self.get_clock().now() - self.start_time).nanoseconds * 1e-9
        self.azimuth = normalize_angle(self.rotation_speed * dt)

        msg = Detection()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'scanner_radar'
        msg.radar_azimuth = self.azimuth
        msg.detected = False
        msg.target_id = -1
        msg.target_name = ''
        msg.target_is_aerial = False
        msg.range = 0.0
        msg.bearing = 0.0
        msg.altitude = 0.0
        msg.scanner_x = 0.0
        msg.scanner_y = 0.0
        msg.measured_x = 0.0
        msg.measured_y = 0.0
        msg.measured_z = 0.0

        scanner = self._scanner()
        if scanner is None or self.targets is None:
            self.det_pub.publish(msg)
            return

        msg.scanner_x = scanner.x
        msg.scanner_y = scanner.y
        rx, ry = scanner.x, scanner.y

        best = None
        best_error = float('inf')

        for target in self.targets.targets:
            if target.is_scanner:
                continue
            dx = target.x - rx
            dy = target.y - ry
            dz = target.z
            rng = math.sqrt(dx * dx + dy * dy + dz * dz)
            ground_range = math.hypot(dx, dy)
            if rng > self.max_range:
                continue
            bearing = math.atan2(dx, dy)
            err = abs(angle_difference(bearing, self.azimuth))
            if err <= self.beam_width / 2.0 and err < best_error:
                best_error = err
                best = (target, rng, bearing, ground_range)

        if best is not None:
            target, true_range, true_bearing, ground_range = best
            noisy_range = max(0.5, true_range + random.gauss(0.0, self.range_noise))
            noisy_bearing = true_bearing + random.gauss(0.0, self.bearing_noise)
            noisy_z = max(0.0, target.z + random.gauss(0.0, 0.5))
            mx = rx + ground_range * math.sin(noisy_bearing) + random.gauss(0, 0.3)
            my = ry + ground_range * math.cos(noisy_bearing) + random.gauss(0, 0.3)

            msg.detected = True
            msg.target_id = target.id
            msg.target_name = target.name
            msg.target_is_aerial = target.is_aerial
            msg.range = noisy_range
            msg.bearing = noisy_bearing
            msg.altitude = noisy_z
            msg.measured_x = mx
            msg.measured_y = my
            msg.measured_z = noisy_z

        self.det_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = RadarNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
