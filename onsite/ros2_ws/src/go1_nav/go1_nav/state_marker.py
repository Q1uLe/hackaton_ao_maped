"""/mission/state (std_msgs/String, JSON) -> text Marker above the robot for RViz2.

RViz2 has no display for plain strings, so the operator laptop runs this tiny node
(rviz.launch.py starts it). It also works with non-JSON strings.
"""

import json

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from visualization_msgs.msg import Marker


class StateMarker(Node):

    def __init__(self):
        super().__init__('mission_state_marker')
        self.frame = self.declare_parameter('frame', 'base_link').value
        self.keys = list(self.declare_parameter(
            'keys', ['state', 'item', 'elapsed_s', 'final_reached', 'skipped', 'unique_ids', 'ids',
                     'message']).value)
        self.pub = self.create_publisher(Marker, 'mission/state_marker', 10)
        self.create_subscription(String, 'mission/state', self.on_state, 10)

    def on_state(self, msg):
        text = msg.data
        try:
            data = json.loads(msg.data)
            if isinstance(data, dict):
                parts = [f'{k}: {data[k]}' for k in self.keys if k in data]
                text = '\n'.join(parts) if parts else msg.data
        except ValueError:
            pass
        m = Marker()
        m.header.frame_id = self.frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = 'mission_state'
        m.type = Marker.TEXT_VIEW_FACING
        m.action = Marker.ADD
        m.pose.position.z = 0.9
        m.pose.orientation.w = 1.0
        m.scale.z = 0.18
        m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.9, 0.2, 1.0
        m.text = text[:300]
        self.pub.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = StateMarker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
