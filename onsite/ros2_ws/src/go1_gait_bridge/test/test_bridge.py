"""Bridge against a fake runtime socket: /cmd_vel forwarding, telemetry -> /joint_states, services."""

import json
import socket
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import Imu, JointState
from std_srvs.srv import Trigger

from go1_gait_bridge.bridge_node import GaitBridge


def test_bridge_roundtrip():
    runtime = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    runtime.bind(("127.0.0.1", 0))
    runtime.settimeout(0.05)
    port = runtime.getsockname()[1]
    rclpy.init(args=["--ros-args", "-p", f"runtime_port:={port}"])
    try:
        bridge = GaitBridge()
        helper = rclpy.create_node("bridge_test_helper")
        ex = SingleThreadedExecutor()
        ex.add_node(bridge)
        ex.add_node(helper)
        got = {"joints": None, "imu": None}
        helper.create_subscription(JointState, "/joint_states", lambda m: got.__setitem__("joints", m), 10)
        helper.create_subscription(Imu, "/imu/data", lambda m: got.__setitem__("imu", m), 10)
        pub = helper.create_publisher(Twist, "/cmd_vel", 10)
        client = helper.create_client(Trigger, "/gait_bridge/stand_up")
        received = []
        bridge_addr = None
        end = time.monotonic() + 5
        sent_cmd = sent_srv = False
        while time.monotonic() < end and not (got["joints"] and got["imu"]
                                              and any(m.get("mode") == "stand_up" for m in received)
                                              and any(m.get("vx") == 0.3 for m in received)):
            ex.spin_once(timeout_sec=0.01)
            if not sent_cmd:
                msg = Twist()
                msg.linear.x, msg.angular.z = 0.3, 0.1
                pub.publish(msg)
            if not sent_srv and client.service_is_ready():
                client.call_async(Trigger.Request())
                sent_srv = True
            try:
                data, bridge_addr = runtime.recvfrom(4096)
                received.append(json.loads(data))
                sent_cmd = sent_cmd or any(m.get("vx") == 0.3 for m in received)
            except socket.timeout:
                pass
            if bridge_addr is not None:
                runtime.sendto(json.dumps({"state": "STAND", "q": [0.1] * 12, "dq": [0.0] * 12,
                                           "tau": [1.0] * 12, "quat": [1, 0, 0, 0], "gyro": [0, 0, 0.2],
                                           "acc": [0, 0, 9.8]}).encode(), bridge_addr)
        assert any(m.get("vx") == 0.3 and m.get("wz") == 0.1 for m in received)
        assert any(m.get("mode") == "stand_up" for m in received)
        assert got["joints"] is not None and list(got["joints"].position) == [0.1] * 12
        assert got["joints"].name[0] == "FR_hip_joint"
        assert got["imu"] is not None and abs(got["imu"].angular_velocity.z - 0.2) < 1e-9
        assert got["imu"].orientation.w == 1.0
    finally:
        rclpy.shutdown()
        runtime.close()
