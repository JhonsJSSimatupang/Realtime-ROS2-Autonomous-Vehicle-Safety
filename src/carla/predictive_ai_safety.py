"""
MGSC 2026 — Predictive Causal AI Safety Shield (PC-Shield)
A multi-layer real-time safety supervisor that goes beyond standard AEB/ACC/LKA:
  1. Uncertainty-Aware Multi-Horizon Trajectory Rollout (0.5s, 1.2s, 2.0s)
     across 5 candidate maneuvers (CRUISE, GENTLE_SLOW, FOLLOW_ACC, EVADE_RIGHT, HARD_BRAKE).
  2. Pedestrian Behavioral Uncertainty Cones (wider lateral spread than vehicles).
  3. ROS 2 Latency-Aware Stopping Envelope:
       d_safe = max(5.5, 2.5 + v * (0.8 + latency_s) + v^2 / 13.0)
  4. Causal Risk Index R in [0, 100] with human-explainable attribution string
     displayed live on the vehicle's Cockpit LCD & published to ROS 2 / MATLAB.
  5. Double-Yellow / Wrong-Way Legal Boundary Enforcement (never evades across SolidSolid).
"""
import math


class PredictiveAISafetyShield:
    HORIZONS = (0.5, 1.2, 2.0)
    WHEELBASE = 2.85

    def __init__(self, latency_ms=50.0, ttc_crit=1.8, ttc_warn=3.4):
        self.latency_s = max(0.0, float(latency_ms) / 1000.0)
        self.ttc_crit = float(ttc_crit)
        self.ttc_warn = float(ttc_warn)
        self.interventions = 0

    def _rollout_risk(self, ego_speed, steer, decel, obstacles, can_left, can_right,
                      left_solid, right_solid, wrong_way, red_light, lidar_front_block):
        """Evaluate worst-case collision risk in [0, 100] over HORIZONS."""
        curv = math.tan(max(-0.45, min(0.45, steer))) / self.WHEELBASE
        risk = 0.0
        primary_cause = "CLEAR"

        if wrong_way:
            return 99.0, "WRONG_WAY_GUARD"
        if red_light:
            return 92.0, "RED_LIGHT_STOP"
        if lidar_front_block:
            return 90.0, "LIDAR_CORRIDOR_BLK"

        # Legal boundary caution if maneuver leans toward double-yellow or curb (PRE_SLOW, not dead-stop freeze!)
        if left_solid and steer < -0.18:
            risk = max(risk, 62.0)
            primary_cause = "HOLD_DOUBLE_YELLOW"
        if right_solid and steer > 0.22 and not can_right:
            risk = max(risk, 56.0)
            primary_cause = "HOLD_CURB_EDGE"

        for t in self.HORIZONS:
            v_eff = max(0.0, ego_speed - decel * t)
            # Distance traveled during horizon (including ROS 2 actuation delay)
            t_move = t + self.latency_s
            x_ego = max(0.0, ego_speed * t_move - 0.5 * decel * t * t)
            y_ego = 0.5 * curv * x_ego * x_ego

            for o in obstacles:
                ox = float(o.get("rel_x", 99.0))
                oy = float(o.get("rel_y", 99.0))
                if ox < -1.0 or ox > 40.0:
                    continue
                kind = o.get("kind", "CAR")
                # Pedestrian darts have much wider behavioral uncertainty cone!
                unc_lat = (0.45 * t + 0.85) if kind == "PERSON" else (0.14 * t + 1.15)
                unc_lon = (0.35 * t + 2.2) if kind == "PERSON" else (0.20 * t + 3.2)

                dx = abs(ox - x_ego)
                dy = abs(oy - y_ego)
                if dx < unc_lon and dy < unc_lat:
                    # Normalized severity (closer in time & space = higher risk)
                    time_w = 1.0 - 0.12 * (t / self.HORIZONS[-1])
                    dist_w = max(0.30, 1.0 - (ox / 55.0))
                    kind_w = 1.18 if kind == "PERSON" else 1.05
                    local_risk = min(98.0, 99.0 * time_w * dist_w * kind_w)
                    if local_risk > risk:
                        risk = local_risk
                        if kind == "PERSON":
                            primary_cause = f"PED_CONE_{max(1, int(ox))}M"
                        else:
                            primary_cause = f"CAR_PATH_{max(1, int(ox))}M"

                # Subtle caution for nearby fast-approaching objects even before overlap
                elif ox > 0.8 and dy < (unc_lat + 0.9) and ox < (ego_speed * 2.2 + 6.0):
                    caution = 38.0 * max(0.2, 1.0 - ox / 32.0) * (1.2 if kind == "PERSON" else 0.9)
                    if caution > risk:
                        risk = caution
                        primary_cause = f"PROX_{kind}_{max(1, int(ox))}M"

            # Mild penalty for unnecessary hard braking on open road
            if v_eff == 0.0 and risk < 5.0 and decel > 3.0:
                risk = 12.0

        return round(min(100.0, risk), 1), primary_cause

    def evaluate(self, ego_speed, base_cmd, obstacles, red_light=False,
                 can_left=False, can_right=False, left_solid=False, right_solid=False,
                 lidar_front_block=False, wrong_way=False, latency_ms=None):
        """
        Supervise base controller command using 5 counterfactual maneuver rollouts.
        Returns enriched telemetry dict with risk_score [0-100], cause, best_maneuver,
        and smooth adaptive brake/throttle/steer overrides when risk exceeds threshold.
        """
        if latency_ms is not None:
            self.latency_s = max(0.0, float(latency_ms) / 1000.0)

        d_safe_env = max(5.5, 2.5 + ego_speed * (0.8 + self.latency_s) + (ego_speed ** 2) / 13.0)
        b_steer = float(base_cmd.get("steer", 0.0))
        b_thr = float(base_cmd.get("throttle", 0.0))
        b_brk = float(base_cmd.get("brake", 0.0))
        b_state = str(base_cmd.get("state", "CRUISE_HOME"))

        # Evaluate 5 candidate maneuvers counterfactually
        candidates = {
            "CRUISE": (b_steer, 0.0),
            "GENTLE_SLOW": (b_steer, 2.2),
            "FOLLOW_ACC": (b_steer, 3.8),
            "HARD_BRAKE": (0.0, 7.5),
        }
        if can_right and not right_solid:
            candidates["EVADE_RIGHT"] = (min(0.34, b_steer + 0.16), 1.5)

        scores = {}
        causes = {}
        for name, (st_c, dec_c) in candidates.items():
            r_c, c_c = self._rollout_risk(
                ego_speed, st_c, dec_c, obstacles,
                can_left, can_right, left_solid, right_solid,
                wrong_way, red_light, lidar_front_block,
            )
            scores[name] = r_c
            causes[name] = c_c

        base_risk = scores["CRUISE"]
        cause = causes["CRUISE"]
        best_maneuver = min(scores, key=lambda k: (scores[k], 0 if k == "CRUISE" else (1 if k == "GENTLE_SLOW" else 2)))

        out = dict(base_cmd)
        ai_override = False
        if wrong_way or red_light or lidar_front_block:
            out["state"] = "BRAKE"
            out["throttle"] = 0.0
            out["brake"] = max(b_brk, 0.85)
            out["shield"] = True
            ai_override = True
            self.interventions += 1
        elif base_risk >= 72.0:
            # High causal collision risk: choose safest legal maneuver (smooth EVADE_RIGHT or proportional HARD_BRAKE)
            ai_override = True
            self.interventions += 1
            out["shield"] = True
            if best_maneuver == "EVADE_RIGHT" and scores["EVADE_RIGHT"] < base_risk - 20.0:
                out["state"] = "AI_EVADE_R"
                out["steer"] = round(min(0.36, b_steer + 0.15), 4)
                out["throttle"] = round(min(b_thr, 0.25), 3)
                out["brake"] = 0.15
            else:
                out["state"] = "AI_BRAKE"
                out["throttle"] = 0.0
                out["brake"] = round(min(1.0, max(0.45, base_risk / 100.0)), 3)
        elif base_risk >= 42.0:
            # Medium predictive risk: preemptive gentle slowdown WITHOUT stalling car to 0 m/s!
            ai_override = True
            out["shield"] = True
            out["state"] = "AI_PRE_SLOW"
            if ego_speed > 3.5:
                out["throttle"] = 0.0
                out["brake"] = round(max(b_brk, min(0.32, (base_risk - 30.0) / 100.0)), 3)
            else:
                out["throttle"] = round(max(0.28, min(b_thr, 0.34)), 3)
                out["brake"] = 0.0

        # Strict legal guard: never pull left across Solid / SolidSolid double-yellow line
        if left_solid and out["steer"] < -0.18 and not wrong_way:
            out["steer"] = -0.18
            cause = "CLAMP_DBL_YELLOW"

        out["ai_risk"] = base_risk
        out["ai_cause"] = cause
        out["ai_maneuver"] = best_maneuver
        out["ai_override"] = ai_override
        out["ai_d_safe"] = round(d_safe_env, 2)
        out["ai_scores"] = scores
        return out
