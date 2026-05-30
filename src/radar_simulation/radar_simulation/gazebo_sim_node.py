#!/usr/bin/env python3
"""Sync Gazebo models with /truth via set_entity_state / set_link_state."""

import math

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from gazebo_msgs.msg import LinkState, EntityState
from gazebo_msgs.srv import SetLinkState, SetEntityState
from radar_simulation_msgs.msg import TargetList, Detection


def yaw_to_quaternion(yaw: float):
    half = yaw * 0.5
    return 0.0, 0.0, math.sin(half), math.cos(half)


LINK_NAMES = {
    'scanner_robot': 'scanner_robot::base_link',
    'scanner_beam': 'scanner_beam::link',
    'mobile_radar_1': 'mobile_radar_1::base_link',
    'mobile_radar_2': 'mobile_radar_2::base_link',
    'mobile_radar_3': 'mobile_radar_3::base_link',
    'aerial_drone_1': 'aerial_drone_1::base_link',
    'aerial_drone_2': 'aerial_drone_2::base_link',
    'aerial_drone_3': 'aerial_drone_3::base_link',
}


class GazeboSimNode(Node):
    """Moves all models in Gazebo."""

    def __init__(self):
        super().__init__('gazebo_sim_node')
        self.declare_parameter('publish_rate', 30.0)
        rate = self.get_parameter('publish_rate').value

        self.cb_group = ReentrantCallbackGroup()
        self.targets = None
        self.detection = None
        self.gazebo_ready = False
        self.use_link_state = False
        self.wait_count = 0

        self.set_entity_client = self.create_client(
            SetEntityState, '/set_entity_state', callback_group=self.cb_group
        )
        self.set_link_client = self.create_client(
            SetLinkState, '/set_link_state', callback_group=self.cb_group
        )
        self.create_subscription(
            TargetList, '/truth', self.targets_cb, 10, callback_group=self.cb_group
        )
        self.create_subscription(
            Detection, '/detections', self.det_cb, 10, callback_group=self.cb_group
        )
        self.wait_timer = self.create_timer(1.0, self.wait_for_gazebo)
        self.sync_timer = self.create_timer(
            1.0 / rate, self.sync_models, callback_group=self.cb_group
        )

        self.get_logger().info(
            'Gazebo sim: /set_entity_state servisi bekleniyor (Gazebo acik olmali)...'
        )

    def targets_cb(self, msg: TargetList):
        self.targets = msg

    def det_cb(self, msg: Detection):
        self.detection = msg

    def wait_for_gazebo(self):
        if self.gazebo_ready:
            return
        self.wait_count += 1

        if self.set_entity_client.wait_for_service(timeout_sec=0.2):
            self.gazebo_ready = True
            self.use_link_state = False
            self.destroy_timer(self.wait_timer)
            self.get_logger().info('Gazebo hazir (/set_entity_state) — robotlar hareket edecek.')
            return

        if self.set_link_client.wait_for_service(timeout_sec=0.2):
            self.gazebo_ready = True
            self.use_link_state = True
            self.destroy_timer(self.wait_timer)
            self.get_logger().info('Gazebo hazir (/set_link_state) — robotlar hareket edecek.')
            return

        if self.wait_count % 10 == 0:
            self.get_logger().warn(
                'Gazebo servisi henuz yok. Simulasyon acik mi? '
                'ros2 service list | grep set_'
            )

    def sync_models(self):
        if not self.gazebo_ready or self.targets is None:
            return

        scanner = None
        for target in self.targets.targets:
            if target.is_scanner:
                scanner = target
            z = max(0.05, target.z) if not target.is_aerial else max(2.0, target.z)
            self._move(target.name, target.x, target.y, z, target.heading)

        if scanner and self.detection is not None:
            self._move(
                'scanner_beam',
                scanner.x, scanner.y,
                max(0.5, scanner.z + 0.6),
                self.detection.radar_azimuth,
            )

    def _move(self, model_name, x, y, z, yaw):
        qx, qy, qz, qw = yaw_to_quaternion(float(yaw))

        if self.use_link_state:
            link_name = LINK_NAMES.get(model_name)
            if link_name is None:
                return
            req = SetLinkState.Request()
            req.link_state = LinkState()
            req.link_state.link_name = link_name
            req.link_state.reference_frame = 'world'
            req.link_state.pose.position.x = float(x)
            req.link_state.pose.position.y = float(y)
            req.link_state.pose.position.z = float(z)
            req.link_state.pose.orientation.x = qx
            req.link_state.pose.orientation.y = qy
            req.link_state.pose.orientation.z = qz
            req.link_state.pose.orientation.w = qw
            self.set_link_client.call_async(req)
        else:
            req = SetEntityState.Request()
            req.state = EntityState()
            req.state.name = model_name
            req.state.reference_frame = 'world'
            req.state.pose.position.x = float(x)
            req.state.pose.position.y = float(y)
            req.state.pose.position.z = float(z)
            req.state.pose.orientation.x = qx
            req.state.pose.orientation.y = qy
            req.state.pose.orientation.z = qz
            req.state.pose.orientation.w = qw
            self.set_entity_client.call_async(req)


def main(args=None):
    rclpy.init(args=args)
    node = GazeboSimNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
