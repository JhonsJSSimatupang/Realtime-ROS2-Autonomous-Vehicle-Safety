"""
ROS 2 Autonomous Collision Avoidance Node (Winning MGSC 2026 Architecture):
  - State Machine: CRUISE -> OVERTAKE_LEFT / OVERTAKE_RIGHT -> RETURN_LANE -> AEB_STOP
  - Checks if adjacent lane is clear before executing a smooth Stanley lane-change
  - Safely passes road obstacles (cones, barricade, stalled car) and merges back
  - Falls back to emergency AEB braking only when both lanes are blocked or TTC < ttc_aeb
"""
import json
import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32, String


class CollisionAvoidanceNode(Node):
    def __init__(self):
        super().__init__("collision_avoidance_node")
        self.declare_parameter("target_speed_mps", 9.0)
        self.declare_parameter("home_lane_y", -1.75)
        self.declare_parameter("overtake_right_y", -5.25)
        self.declare_parameter("overtake_left_y", 1.75)
        self.declare_parameter("lookahead_obs_m", 32.0)
        self.declare_parameter("ttc_warn_s", 3.5)
        self.declare_parameter("ttc_aeb_s", 1.4)
        self.declare_parameter("stanley_k", 0.85)
        self.declare_parameter("safe_dist_m", 8.0)

        self.ego = None
        self.obstacles = []
        self.state = "CRUISE"
        self.active_lane_y = -1.75

        self.sub_ego = self.create_subscription(String, "/ego/state", self._on_ego, 10)
        self.sub_obs = self.create_subscription(String, "/perception/obstacles", self._on_obs, 10)
        self.pub_cmd = self.create_publisher(String, "/vehicle/cmd", 10)
        self.pub_ttc = self.create_publisher(Float32, "/metrics/min_ttc_s", 10)
        self.pub_state = self.create_publisher(String, "/metrics/behavior_state", 10)

        self.timer = self.create_timer(0.05, self._control_loop)  # 20 Hz
        self.get_logger().info("CollisionAvoidanceNode started (Overtake + TTC/AEB + Stanley @ 20 Hz)")

    def _on_ego(self, msg: String):
        try:
            self.ego = json.loads(msg.data)
        except Exception:
            pass

    def _on_obs(self, msg: String):
        try:
            self.obstacles = json.loads(msg.data)
        except Exception:
            pass

    def _lane_blocked(self, ego_y: float, target_y: float, min_x: float = -4.0, max_x: float = 32.0) -> bool:
        for obs in self.obstacles:
            # Convert relative coordinates to approximate world Y for lane occupancy check
            rx = float(obs.get("rel_x", 999.0))
            ry = float(obs.get("rel_y", 999.0))
            ox_y = float(obs.get("y", ego_y + ry))
            if min_x <= rx <= max_x and abs(ox_y - target_y) < 1.9:
                return True
        return False

    def _control_loop(self):
        if self.ego is None:
            return
        v_ego = float(self.ego.get("speed", 0.0))
        y_ego = float(self.ego.get("y", -1.75))
        yaw_rad = math.radians(float(self.ego.get("yaw", 0.0)))

        v_ref = float(self.get_parameter("target_speed_mps").value)
        home_y = float(self.get_parameter("home_lane_y").value)
        right_y = float(self.get_parameter("overtake_right_y").value)
        left_y = float(self.get_parameter("overtake_left_y").value)
        lookahead = float(self.get_parameter("lookahead_obs_m").value)
        ttc_warn = float(self.get_parameter("ttc_warn_s").value)
        ttc_aeb = float(self.get_parameter("ttc_aeb_s").value)
        k_stanley = float(self.get_parameter("stanley_k").value)
        safe_dist = float(self.get_parameter("safe_dist_m").value)

        # 1. Compute TTC & gap for obstacles inside ego's CURRENT target lane
        min_ttc = 99.0
        min_gap = 999.0
        for obs in self.obstacles:
            rx = float(obs.get("rel_x", 999.0))
            ry = float(obs.get("rel_y", 999.0))
            ox_y = float(obs.get("y", y_ego + ry))
            if rx > 0.0 and abs(ox_y - y_ego) < 1.85:
                gap = max(0.1, rx - 3.8)
                min_gap = min(min_gap, gap)
                if v_ego > 0.2:
                    min_ttc = min(min_ttc, gap / v_ego)

        # 2. Decision State Machine: Prefer safe lane-change overtake over stopping dead!
        home_blocked = self._lane_blocked(y_ego, home_y, min_x=-5.0, max_x=lookahead)
        right_blocked = self._lane_blocked(y_ego, right_y, min_x=-6.0, max_x=lookahead)
        left_blocked = self._lane_blocked(y_ego, left_y, min_x=-6.0, max_x=lookahead)

        if home_blocked:
            if not right_blocked:
                self.state = "OVERTAKE_RIGHT"
                self.active_lane_y = right_y
            elif not left_blocked:
                self.state = "OVERTAKE_LEFT"
                self.active_lane_y = left_y
            elif min_ttc < ttc_aeb or min_gap < safe_dist * 0.6:
                self.state = "AEB_STOP"
        else:
            if abs(y_ego - home_y) > 0.35:
                self.state = "RETURN_LANE"
                self.active_lane_y = home_y
            else:
                self.state = "CRUISE"
                self.active_lane_y = home_y

        # 3. Longitudinal speed / brake control
        aeb_active = False
        brake_cmd = 0.0
        accel_cmd = 0.0
        if self.state == "AEB_STOP":
            aeb_active = True
            brake_cmd = 1.0
            target_speed = 0.0
        elif self.state in ("OVERTAKE_RIGHT", "OVERTAKE_LEFT"):
            # Smoothly slow slightly during lane-change maneuver for stability
            target_speed = v_ref * 0.78
            accel_cmd = max(-2.0, min(1.5, (target_speed - v_ego) * 1.1))
        elif min_ttc < ttc_warn:
            brake_cmd = max(0.0, min(0.55, (ttc_warn - min_ttc) / max(0.5, ttc_warn - ttc_aeb)))
            target_speed = max(2.0, v_ref * (1.0 - brake_cmd))
        else:
            target_speed = v_ref
            accel_cmd = max(-2.5, min(2.0, (target_speed - v_ego) * 1.1))

        # 4. Lateral Stanley lane-keeping controller tracking active_lane_y
        cte = self.active_lane_y - y_ego
        steer_cmd = -yaw_rad + math.atan2(k_stanley * cte, max(2.0, v_ego))
        steer_cmd = max(-0.42, min(0.42, steer_cmd))

        self.pub_ttc.publish(Float32(data=float(min_ttc)))
        self.pub_state.publish(String(data=self.state))

        cmd = {
            "state": self.state,
            "target_lane_y": round(self.active_lane_y, 2),
            "target_speed": round(target_speed, 3),
            "accel_cmd": round(accel_cmd, 3),
            "brake_cmd": round(brake_cmd, 3),
            "steer_cmd": round(steer_cmd, 4),
            "aeb_active": aeb_active,
            "min_ttc_s": round(min_ttc, 3),
            "min_gap_m": round(min_gap, 3),
        }
        self.pub_cmd.publish(String(data=json.dumps(cmd)))


def main(args=None):
    rclpy.init(args=args)
    node = CollisionAvoidanceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
