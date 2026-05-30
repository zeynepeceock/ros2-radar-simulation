#!/usr/bin/env python3
"""Tracking node: Alpha-Beta filter on detected mobile radar."""

import rclpy
from rclpy.node import Node
from radar_simulation_msgs.msg import Detection, Track
from radar_simulation.alpha_beta_filter import AlphaBetaFilter


class TrackingNode(Node):
    """Tracks the currently detected mobile radar target."""

    def __init__(self):
        super().__init__('tracking_node')

        self.declare_parameter('alpha', 0.55)
        self.declare_parameter('beta', 0.25)
        self.declare_parameter('coast_timeout_sec', 2.0)
        self.declare_parameter('publish_rate', 30.0)

        alpha = self.get_parameter('alpha').value
        beta = self.get_parameter('beta').value
        self.coast_timeout = self.get_parameter('coast_timeout_sec').value
        rate = self.get_parameter('publish_rate').value

        self.filter = AlphaBetaFilter(alpha=alpha, beta=beta)
        self.last_detection_time = None
        self.tracked_id = -1
        self.tracked_name = ''

        self.det_sub = self.create_subscription(
            Detection, '/detections', self.detection_callback, 10
        )
        self.track_pub = self.create_publisher(Track, '/track', 10)
        self.timer = self.create_timer(1.0 / rate, self.publish_track)

        self.get_logger().info('Tracking node — Alpha-Beta filter active.')

    def detection_callback(self, msg: Detection):
        if not msg.detected:
            return
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.filter.update(msg.measured_x, msg.measured_y, t)
        self.last_detection_time = self.get_clock().now()
        self.tracked_id = msg.target_id
        self.tracked_name = msg.target_name

    def publish_track(self):
        now = self.get_clock().now()
        t = now.nanoseconds * 1e-9

        msg = Track()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = 'world'
        msg.target_id = self.tracked_id
        msg.target_name = self.tracked_name
        msg.initialized = self.filter.initialized

        if not self.filter.initialized:
            self.track_pub.publish(msg)
            return

        if self.last_detection_time is not None:
            elapsed = (now - self.last_detection_time).nanoseconds * 1e-9
            if elapsed > self.coast_timeout:
                self.filter.reset()
                self.tracked_id = -1
                self.tracked_name = ''
                msg.initialized = False
                self.track_pub.publish(msg)
                return

        x, y, vx, vy = self.filter.predict(t)
        msg.x = x
        msg.y = y
        msg.vx = vx
        msg.vy = vy
        self.track_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = TrackingNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
