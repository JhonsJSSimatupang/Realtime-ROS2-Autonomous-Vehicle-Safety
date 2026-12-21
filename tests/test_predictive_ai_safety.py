"""
Unit tests for MGSC 2026 Predictive Causal AI Safety Shield (PC-Shield).
"""
import os
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(ROOT, "src", "carla"))

from predictive_ai_safety import PredictiveAISafetyShield


def test_clear_road_no_override():
    ai = PredictiveAISafetyShield(latency_ms=50.0)
    base = {"state": "CRUISE_HOME", "throttle": 0.45, "brake": 0.0, "steer": 0.0, "shield": False}
    res = ai.evaluate(8.0, base, [], can_left=False, can_right=True, left_solid=True)
    assert res["ai_risk"] < 20.0 and not res["ai_override"], f"Unexpected override on clear road: {res}"
    print(f"[PASS] Clear road -> risk={res['ai_risk']} cause={res['ai_cause']}")


def test_pedestrian_uncertainty_cone_pre_slow():
    ai = PredictiveAISafetyShield(latency_ms=80.0)
    base = {"state": "CRUISE_HOME", "throttle": 0.5, "brake": 0.0, "steer": 0.0, "shield": False}
    # Pedestrian slightly off-center (rel_y=1.1m) who could dart into path
    ped = [{"rel_x": 11.0, "rel_y": 1.1, "kind": "PERSON"}]
    res = ai.evaluate(7.5, base, ped, can_left=False, can_right=False, left_solid=True)
    assert res["ai_risk"] >= 42.0 and res["ai_override"] is True, f"Expected pedestrian cone intervention: {res}"
    assert "PED" in res["ai_cause"] or "PERSON" in res["ai_cause"]
    print(f"[PASS] Pedestrian uncertainty cone -> state={res['state']} risk={res['ai_risk']} cause={res['ai_cause']}")


def test_evade_right_when_lane_open_and_hazard_ahead():
    ai = PredictiveAISafetyShield(latency_ms=50.0)
    base = {"state": "CRUISE_HOME", "throttle": 0.45, "brake": 0.0, "steer": 0.0, "shield": False}
    car = [{"rel_x": 9.0, "rel_y": 0.0, "kind": "CAR"}]
    res = ai.evaluate(8.5, base, car, can_left=False, can_right=True, left_solid=True, right_solid=False)
    assert res["ai_risk"] >= 72.0 and res["ai_override"] is True, f"Expected AI override: {res}"
    assert res["ai_maneuver"] in ("EVADE_RIGHT", "HARD_BRAKE")
    print(f"[PASS] Obstacle ahead -> state={res['state']} best={res['ai_maneuver']} risk={res['ai_risk']} cause={res['ai_cause']}")


def test_double_yellow_clamp():
    ai = PredictiveAISafetyShield(latency_ms=50.0)
    base = {"state": "CRUISE_HOME", "throttle": 0.4, "brake": 0.0, "steer": -0.35, "shield": False}
    res = ai.evaluate(6.0, base, [], can_left=False, can_right=True, left_solid=True, right_solid=False)
    assert res["steer"] >= -0.18, f"Double-yellow clamp failed: {res}"
    print(f"[PASS] Double-yellow left steer clamped -> steer={res['steer']} cause={res['ai_cause']}")


def test_latency_inflates_stopping_envelope():
    low = PredictiveAISafetyShield(latency_ms=20.0).evaluate(
        10.0, {"state": "CRUISE_HOME", "throttle": 0.4, "brake": 0.0, "steer": 0.0, "shield": False}, []
    )
    high = PredictiveAISafetyShield(latency_ms=250.0).evaluate(
        10.0, {"state": "CRUISE_HOME", "throttle": 0.4, "brake": 0.0, "steer": 0.0, "shield": False}, []
    )
    assert high["ai_d_safe"] > low["ai_d_safe"] + 1.5, f"Latency envelope check failed: low={low['ai_d_safe']} high={high['ai_d_safe']}"
    print(f"[PASS] Latency-aware envelope -> 20ms:{low['ai_d_safe']}m vs 250ms:{high['ai_d_safe']}m")


if __name__ == "__main__":
    test_clear_road_no_override()
    test_pedestrian_uncertainty_cone_pre_slow()
    test_evade_right_when_lane_open_and_hazard_ahead()
    test_double_yellow_clamp()
    test_latency_inflates_stopping_envelope()
    print("\nALL 5 PREDICTIVE CAUSAL AI SAFETY TESTS PASSED!")
