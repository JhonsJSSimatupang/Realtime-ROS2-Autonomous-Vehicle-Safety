"""
ROS 2 <-> Unreal Engine 5.8 UDP Bridge Node.

Subscribes:
  /vehicle/cmd (std_msgs/String JSON) -> forwarded to UE 5.8 UDP :9002

Publishes:
  /ego/state (std_msgs/String JSON)
  /perception/obstacles (std_msgs/String JSON)
  /metrics/latency_ms (std_msgs/Float32)

Supports live disturbance injection via ROS 2 parameters (for MathWorks Challenge):
  - noise_std_m: Gaussian sensor noise added to obstacle rel_x / rel_y
  - latency_ms:  artificial communication delay on outbound control commands
  - drop_prob:   probability [0..1] of dropping an obstacle packet
"""
import json
import random
import socket
import time
from collections import deque

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, String


class UEBridgeNode(Node):
    def __init__(self):
        super().__init__("ue_bridge_node")
        self.declare_parameter("rx_ip", "0.0.0.0")
        self.declare_parameter("rx_port", 9001)
        self.declare_parameter("ue_ip", "127.0.0.1")
        self.declare_parameter("ue_port", 9002)
        self.declare_parameter("noise_std_m", 0.0)
        self.declare_parameter("latency_ms", 0.0)
        self.declare_parameter("drop_prob", 0.0)

        rx_ip = self.get_parameter("rx_ip").value
        rx_port = int(self.get_parameter("rx_port").value)
        self.ue_addr = (self.get_parameter("ue_ip").value, int(self.get_parameter("ue_port").value))

        self.rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.rx.bind((rx_ip, rx_port))
        self.rx.setblocking(False)
        self.tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

        self.pub_ego = self.create_publisher(String, "/ego/state", 10)
        self.pub_obs = self.create_publisher(String, "/perception/obstacles", 10)
        self.pub_lat = self.create_publisher(Float32, "/metrics/latency_ms", 10)
        self.sub_cmd = self.create_subscription(String, "/vehicle/cmd", self._on_cmd, 10)

        self.cmd_queue = deque()
        self.timer = self.create_timer(0.01, self._tick)  # 100 Hz polling
        self.get_logger().info(f"UEBridgeNode listening on {rx_ip}:{rx_port}, sending to {self.ue_addr}")

    def _on_cmd(self, msg: String):
        delay_s = max(0.0, float(self.get_parameter("latency_ms").value) / 1000.0)
        self.cmd_queue.append((time.time() + delay_s, msg.data))

    def _flush_cmds(self, now: float):
        while self.cmd_queue and self.cmd_queue[0][0] <= now:
            _, payload = self.cmd_queue.popleft()
            try:
                self.tx.sendto(payload.encode("utf-8"), self.ue_addr)
            except Exception as exc:
                self.get_logger().warn(f"UDP send error: {exc}")

    def _tick(self):
        now = time.time()
        self._flush_cmds(now)

        latest = None
        while True:
            try:
                data, _ = self.rx.recvfrom(65535)
                latest = json.loads(data.decode("utf-8"))
            except BlockingIOError:
                break
            except Exception:
                break
        if latest is None:
            return

        # Measure end-to-end packet latency
        t_ue = float(latest.get("t_ue", now))
        lat_ms = max(0.0, (now - t_ue) * 1000.0)
        self.pub_lat.publish(Float32(data=float(lat_ms)))

        # Publish ego state
        ego = latest.get("ego", {})
        ego["seq"] = latest.get("seq", 0)
        ego["t_rx"] = round(now, 4)
        self.pub_ego.publish(String(data=json.dumps(ego)))

        # Optional packet drop & Gaussian noise injection on perception obstacles
        drop_prob = float(self.get_parameter("drop_prob").value)
        if drop_prob > 0.0 and random.random() < drop_prob:
            return
        noise_std = float(self.get_parameter("noise_std_m").value)
        obstacles = latest.get("obstacles", [])
        if noise_std > 0.0:
            for obs in obstacles:
                obs["rel_x"] = round(float(obs["rel_x"]) + random.gauss(0.0, noise_std), 3)
                obs["rel_y"] = round(float(obs["rel_y"]) + random.gauss(0.0, noise_std), 3)
                obs["dist"] = round((obs["rel_x"] ** 2 + obs["rel_y"] ** 2) ** 0.5, 3)
        self.pub_obs.publish(String(data=json.dumps(obstacles)))

    def destroy_node(self):
        self.rx.close()
        self.tx.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = UEBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
