"""
ROS 2 Safe Reinforcement Learning (Q-Learning) + CBF/TTC Safety Shield Node.

Architecture grounded in:
  - Safe RL + Control Barrier Function / Safety Shield paradigm
  - Hoffmann et al. (IEEE ACC 2007): Stanley lateral lane-keeping control
  - Vogel (2003): Time-to-Collision (TTC) critical risk metric
  - Casini et al. (ECRTS 2019): Real-time ROS 2 executor timing awareness

Reads the Q-table exported by MATLAB (`train_rl_safety_shield.m`) from q_table.json,
proposes an optimal lane-change/braking action, filters unsafe actions through a
hard TTC/Occupancy Safety Shield, and publishes /vehicle/cmd to Unreal Engine 5.8.
"""
import json
import math
import os

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float32, String

ACTIONS = ("CRUISE_HOME", "OVERTAKE_RIGHT", "OVERTAKE_LEFT", "BRAKE")


class RLSafetyShieldNode(Node):
    def __init__(self):
        super().__init__("rl_safety_node")
        self.declare_parameter("target_speed_mps", 9.0)
        self.declare_parameter("home_lane_y", -1.75)
        self.declare_parameter("overtake_right_y", -5.25)
        self.declare_parameter("overtake_left_y", 1.75)
        self.declare_parameter("lookahead_obs_m", 32.0)
        self.declare_parameter("ttc_aeb_s", 1.4)
        self.declare_parameter("stanley_k", 0.85)
        self.declare_parameter("q_table_path", os.path.join(os.path.dirname(__file__), "q_table.json"))

        self.q_table = self._load_q_table(self.get_parameter("q_table_path").value)
        self.ego = None
        self.obstacles = []
        self.shield_count = 0

        self.sub_ego = self.create_subscription(String, "/ego/state", self._on_ego, 10)
        self.sub_obs = self.create_subscription(String, "/perception/obstacles", self._on_obs, 10)
        self.pub_cmd = self.create_publisher(String, "/vehicle/cmd", 10)
        self.pub_action = self.create_publisher(String, "/metrics/rl_action", 10)
        self.pub_shield = self.create_publisher(Bool, "/metrics/shield_active", 10)
        self.pub_ttc = self.create_publisher(Float32, "/metrics/min_ttc_s", 10)

        self.timer = self.create_timer(0.05, self._loop)  # 20 Hz
        self.get_logger().info(f"RLSafetyShieldNode ready! Loaded Q-table rows={len(self.q_table)}")

    def _load_q_table(self, path):
        if os.path.exists(path):
            try:
                with open(path, "r", encoding="utf-8") as fh:
                    data = json.load(fh)
                return data.get("q_table", [])
            except Exception as exc:
                self.get_logger().warn(f"Failed to read Q-table ({exc}); using safe default policy")
        # Fallback 16x4 Q-table (state = home_blk*8 + right_blk*4 + left_blk*2 + in_home)
        q = [[0.0, 0.0, 0.0, 0.0] for _ in range(16)]
        for s in range(16):
            hb = (s >> 3) & 1
            rb = (s >> 2) & 1
            lb = (s >> 1) & 1
            if hb and not rb:
                q[s][1] = 10.0  # OVERTAKE_RIGHT
            elif hb and not lb:
                q[s][2] = 9.0   # OVERTAKE_LEFT
            elif hb:
                q[s][3] = 10.0  # BRAKE
            else:
                q[s][0] = 10.0  # CRUISE_HOME
        return q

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

    def _lane_blocked(self, ego_y: float, target_y: float, min_x: float = -5.0, max_x: float = 32.0) -> int:
        for obs in self.obstacles:
            rx = float(obs.get("rel_x", 999.0))
            ry = float(obs.get("rel_y", 999.0))
            oy = float(obs.get("y", ego_y + ry))
            if min_x <= rx <= max_x and abs(oy - target_y) < 1.9:
                return 1
        return 0

    def _loop(self):
        if self.ego is None:
            return
        v_ego = float(self.ego.get("speed", 0.0))
        y_ego = float(self.ego.get("y", -1.75))
        yaw_rad = math.radians(float(self.ego.get("yaw", 0.0)))

        v_ref = float(self.get_parameter("target_speed_mps").value)
        home_y = float(self.get_parameter("home_lane_y").value)
        right_y = float(self.get_parameter("overtake_right_y").value)
        left_y = float(self.get_parameter("overtake_left_y").value)
        la = float(self.get_parameter("lookahead_obs_m").value)
        ttc_aeb = float(self.get_parameter("ttc_aeb_s").value)
        k_st = float(self.get_parameter("stanley_k").value)

        hb = self._lane_blocked(y_ego, home_y, -5.0, la)
        rb = self._lane_blocked(y_ego, right_y, -6.0, la)
        lb = self._lane_blocked(y_ego, left_y, -6.0, la)
        in_home = 1 if abs(y_ego - home_y) < 1.2 else 0
        state_idx = (hb << 3) | (rb << 2) | (lb << 1) | in_home

        # Compute TTC in current lane
        min_ttc = 99.0
        for obs in self.obstacles:
            rx = float(obs.get("rel_x", 999.0))
            oy = float(obs.get("y", y_ego + float(obs.get("rel_y", 999.0))))
            if rx > 0.0 and abs(oy - y_ego) < 1.85 and v_ego > 0.2:
                min_ttc = min(min_ttc, max(0.1, rx - 3.8) / v_ego)

        # 1. RL Agent proposes action (argmax Q(s, a))
        q_row = self.q_table[state_idx] if state_idx < len(self.q_table) else [1.0, 0.0, 0.0, 0.0]
        act_idx = max(range(4), key=lambda i: q_row[i])
        rl_action = ACTIONS[act_idx]

        # 2. Hard CBF/TTC Safety Shield overrides ANY unsafe RL decision!
        shield_active = False
        safe_action = rl_action
        if (rl_action == "CRUISE_HOME" and hb) or (rl_action == "OVERTAKE_RIGHT" and rb) or (rl_action == "OVERTAKE_LEFT" and lb):
            shield_active = True
            self.shield_count += 1
            if not hb:
                safe_action = "CRUISE_HOME"
            elif not rb:
                safe_action = "OVERTAKE_RIGHT"
            elif not lb:
                safe_action = "OVERTAKE_LEFT"
            else:
                safe_action = "BRAKE"
        if min_ttc < ttc_aeb and safe_action != "OVERTAKE_RIGHT" and safe_action != "OVERTAKE_LEFT":
            shield_active = True
            safe_action = "BRAKE"

        # 3. Map safe action -> target lane & speed
        if safe_action == "OVERTAKE_RIGHT":
            target_y, target_v, brake_cmd, aeb = right_y, v_ref * 0.78, 0.0, False
        elif safe_action == "OVERTAKE_LEFT":
            target_y, target_v, brake_cmd, aeb = left_y, v_ref * 0.78, 0.0, False
        elif safe_action == "BRAKE":
            target_y, target_v, brake_cmd, aeb = y_ego, 0.0, 1.0, True
        else:
            target_y, target_v, brake_cmd, aeb = home_y, v_ref, 0.0, False

        accel_cmd = max(-2.5, min(2.0, (target_v - v_ego) * 1.1)) if not aeb else 0.0
        steer_cmd = max(-0.42, min(0.42, -yaw_rad + math.atan2(k_st * (target_y - y_ego), max(2.0, v_ego))))

        self.pub_action.publish(String(data=f"{rl_action}->{safe_action}"))
        self.pub_shield.publish(Bool(data=shield_active))
        self.pub_ttc.publish(Float32(data=float(min_ttc)))
        self.pub_cmd.publish(String(data=json.dumps({
            "rl_action": rl_action,
            "safe_action": safe_action,
            "shield_active": shield_active,
            "target_lane_y": round(target_y, 2),
            "target_speed": round(target_v, 3),
            "accel_cmd": round(accel_cmd, 3),
            "brake_cmd": round(brake_cmd, 3),
            "steer_cmd": round(steer_cmd, 4),
            "aeb_active": aeb,
            "min_ttc_s": round(min_ttc, 3),
        })))


def main(args=None):
    rclpy.init(args=args)
    node = RLSafetyShieldNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
