"""ROS 2 bridge for go1_gait.run: /cmd_vel -> UDP JSON command port; UDP telemetry ->
/joint_states, /imu/data, ~/state. Services ~/stand_up, ~/sit_down, ~/estop, ~/reset.

The bridge never talks to the robot itself; all safety lives in the runtime. If /cmd_vel
goes stale the bridge stops forwarding and the runtime's own timeout stops the robot.
"""

import json
import socket

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger

JOINT_NAMES = [f"{leg}_{joint}_joint" for leg in ("FR", "FL", "RR", "RL")
               for joint in ("hip", "thigh", "calf")]


def twist_to_command(msg):
    """Twist -> runtime JSON command (clamping happens in the runtime)."""
    return {"vx": float(msg.linear.x), "vy": float(msg.linear.y), "wz": float(msg.angular.z)}


def fill_imu(imu, t, frame_id):
    imu.header.frame_id = frame_id
    w, x, y, z = t.get("quat", [1.0, 0.0, 0.0, 0.0])
    imu.orientation.w, imu.orientation.x, imu.orientation.y, imu.orientation.z = (
        float(w), float(x), float(y), float(z))
    gx, gy, gz = t.get("gyro", [0.0, 0.0, 0.0])
    imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z = float(gx), float(gy), float(gz)
    ax, ay, az = t.get("acc", [0.0, 0.0, 0.0])
    imu.linear_acceleration.x, imu.linear_acceleration.y, imu.linear_acceleration.z = (
        float(ax), float(ay), float(az))
    # Unknown on the real IMU: rough diagonal values, yaw is gyro-integrated and drifts.
    imu.orientation_covariance = [1e-3, 0.0, 0.0, 0.0, 1e-3, 0.0, 0.0, 0.0, 1e-2]
    imu.angular_velocity_covariance = [1e-4, 0.0, 0.0, 0.0, 1e-4, 0.0, 0.0, 0.0, 1e-4]
    imu.linear_acceleration_covariance = [1e-2, 0.0, 0.0, 0.0, 1e-2, 0.0, 0.0, 0.0, 1e-2]
    return imu


class GaitBridge(Node):
    def __init__(self):
        super().__init__("gait_bridge")
        p = self.declare_parameter
        self.runtime = (p("runtime_host", "127.0.0.1").value, int(p("runtime_port", 9870).value))
        bind_port = int(p("bind_port", 0).value)
        cmd_topic = p("cmd_vel_topic", "/cmd_vel").value
        self.cmd_timeout = float(p("cmd_vel_timeout", 0.5).value)
        rate = float(p("cmd_rate_hz", 20.0).value)
        self.imu_frame = p("imu_frame_id", "base_link").value
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1" if self.runtime[0] in ("127.0.0.1", "localhost") else "0.0.0.0",
                        bind_port))
        self.sock.setblocking(False)
        self.last_cmd = None
        self.last_cmd_time = None
        self.latest = {}
        self.joint_pub = self.create_publisher(JointState, p("joint_states_topic", "/joint_states").value, 10)
        self.imu_pub = self.create_publisher(Imu, p("imu_topic", "/imu/data").value, 10)
        self.state_pub = self.create_publisher(String, "~/state", 10)
        self.create_subscription(Twist, cmd_topic, self.on_cmd_vel, 10)
        for name, mode in (("stand_up", "stand_up"), ("sit_down", "sit"), ("estop", "estop"),
                           ("reset", "reset")):
            self.create_service(Trigger, f"~/{name}", self.make_service(mode))
        self.create_timer(1.0 / rate, self.forward)
        self.create_timer(0.01, self.poll)
        self.create_timer(1.0, self.keepalive)
        self.keepalive()
        self.get_logger().info(f"bridging {cmd_topic} -> udp://{self.runtime[0]}:{self.runtime[1]}")

    def send(self, payload):
        try:
            self.sock.sendto(json.dumps(payload).encode(), self.runtime)
        except OSError as error:
            self.get_logger().warn(f"send failed: {error}", throttle_duration_sec=5.0)

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_cmd_vel(self, msg):
        self.last_cmd = twist_to_command(msg)
        self.last_cmd_time = self.now_s()
        self.send(self.last_cmd)

    def forward(self):
        if self.last_cmd is not None and self.now_s() - self.last_cmd_time <= self.cmd_timeout:
            self.send(self.last_cmd)

    def keepalive(self):
        # Keeps us registered for telemetry without commanding anything.
        self.send({"subscribe": True})

    def make_service(self, mode):
        def handler(_request, response):
            self.send({"mode": mode})
            response.success = True
            response.message = f"sent mode={mode}; runtime state was {self.latest.get('state', 'unknown')}"
            return response
        return handler

    def poll(self):
        latest = None
        while True:
            try:
                data, _ = self.sock.recvfrom(65536)
            except BlockingIOError:
                break
            except OSError:
                continue
            try:
                latest = json.loads(data)
            except ValueError:
                continue
        if latest is None or "q" not in latest:
            if latest is not None:
                self.latest = latest
            return
        self.latest = latest
        stamp = self.get_clock().now().to_msg()
        joints = JointState()
        joints.header.stamp = stamp
        joints.name = JOINT_NAMES
        joints.position = [float(x) for x in latest["q"]]
        joints.velocity = [float(x) for x in latest["dq"]]
        joints.effort = [float(x) for x in latest["tau"]]
        self.joint_pub.publish(joints)
        imu = fill_imu(Imu(), latest, self.imu_frame)
        imu.header.stamp = stamp
        self.imu_pub.publish(imu)
        state = String()
        state.data = json.dumps({k: latest.get(k) for k in (
            "state", "faults", "fault_detail", "power_tripped", "cmd_target", "cmd_shaped", "R", "rpy",
            "kp", "kd", "residual", "last_error", "telemetry_ok")})
        self.state_pub.publish(state)


def main():
    rclpy.init()
    node = GaitBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
