"""
Automated verification tests for MGSC 2026:
  1. Direction-of-Travel curved safety corridor (PaperController)
  2. Speed-dependent stopping envelope & FOLLOW_ACC
  3. Wrong-way heading brake override
  4. Adjacent-lane legality (no curb/sidewalk overtake)
  5. A* Road Route Planner on a mock branching junction graph
"""
import math
import os
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(ROOT, "src", "carla"))

import carla_mgsc_app as app


def test_direction_of_travel_curved_corridor():
    ctrl = app.PaperController(mode="rl_shield", v_ref=9.0, ttc_aeb=1.8)
    # Turning right (+0.25 rad) -> at x=10m, curved centerline shifts RIGHT by ~+4.5m!
    steer = 0.25
    curv = math.tan(steer) / 2.85
    y_arc = 0.5 * curv * (10.0 ** 2)
    obs_on_turn = [{"id": "1", "rel_x": 10.0, "rel_y": y_arc, "kind": "CAR"}]
    d_safe = max(5.5, 2.5 + 8.0 * 0.8 + (8.0 ** 2) / 13.0)
    res = ctrl.compute(8.0, 0.0, 0.0, obs_on_turn, can_overtake_left=False, can_overtake_right=False,
                       last_steer=steer, d_safe_m=d_safe, wrong_way=False)
    assert res["state"] == "BRAKE" and res["shield"] is True, f"Expected BRAKE on curved turn hazard, got {res}"
    print("[PASS] Curved direction-of-travel hazard triggers mandatory BRAKE")


def test_follow_acc_when_both_lanes_blocked_but_safe_gap():
    ctrl = app.PaperController(mode="rl_shield", v_ref=9.0, ttc_aeb=1.8)
    obs = [{"id": "1", "rel_x": 14.0, "rel_y": 0.0, "kind": "CAR"}]
    res = ctrl.compute(5.0, 0.0, 0.0, obs, can_overtake_left=False, can_overtake_right=False,
                       last_steer=0.0, d_safe_m=8.0, wrong_way=False)
    assert res["state"] == "FOLLOW_ACC" and res["brake"] == 0.0, f"Expected FOLLOW_ACC, got {res}"
    print("[PASS] Both lanes blocked with safe gap triggers FOLLOW_ACC (no freeze)")


def test_wrong_way_mandatory_brake():
    ctrl = app.PaperController(mode="rl_shield", v_ref=9.0, ttc_aeb=1.8)
    res = ctrl.compute(7.0, 1.6, 0.0, [], can_overtake_left=True, can_overtake_right=True,
                       last_steer=0.0, d_safe_m=10.0, wrong_way=True)
    assert res["state"] == "BRAKE" and res["brake"] > 0.5, f"Expected BRAKE on wrong_way, got {res}"
    print("[PASS] Wrong-way heading triggers mandatory BRAKE")


def test_no_sidewalk_overtake():
    ctrl = app.PaperController(mode="rl_shield", v_ref=9.0, ttc_aeb=1.8)
    obs = [{"id": "1", "rel_x": 6.0, "rel_y": 0.0, "kind": "PERSON"}]
    res = ctrl.compute(6.0, 0.0, 0.0, obs, can_overtake_left=False, can_overtake_right=False,
                       last_steer=0.0, d_safe_m=9.0, wrong_way=False)
    assert res["state"] not in ("OVERTAKE_LEFT", "OVERTAKE_RIGHT"), f"Illegal curb overtake: {res}"
    assert res["state"] == "BRAKE", f"Expected BRAKE for close pedestrian, got {res}"
    print("[PASS] No curb/sidewalk overtake when adjacent lanes unavailable")


def test_astar_route_planner():
    class _Loc:
        def __init__(self, x, y):
            self.x, self.y = x, y

    class _TF:
        def __init__(self, x, y):
            self.location = _Loc(x, y)

    class _LT:
        Driving = 1

    class _CarlaMock:
        LaneType = _LT

    class _WP:
        def __init__(self, rid, lid, s, x, y):
            self.road_id, self.lane_id, self.s = rid, lid, s
            self.transform = _TF(x, y)
            self._next = []

        def next(self, _step):
            return self._next

        def get_left_lane(self):
            return None

        def get_right_lane(self):
            return None

    # Create branching T-junction: straight goes to (20, 0), right branch goes to (10, 20)
    a = _WP(1, -1, 0, 0, 0)
    j = _WP(1, -1, 5, 10, 0)
    straight = _WP(2, -1, 0, 20, 0)
    right = _WP(3, -1, 0, 10, 10)
    goal = _WP(3, -1, 5, 10, 20)
    a._next = [j]
    j._next = [straight, right]
    right._next = [goal]

    class _Map:
        def get_waypoint(self, loc, project_to_road=True, lane_type=None):
            return goal if math.hypot(loc.x - 10, loc.y - 20) < 5 else a

    path = app.plan_route_waypoints(_Map(), _CarlaMock, _Loc(0, 0), _Loc(10, 20), step=5.0)
    assert len(path) >= 3 and math.hypot(path[-1][0] - 10, path[-1][1] - 20) < 1.0, f"Bad A* path: {path}"
    print(f"[PASS] A* route planner chose right branch to goal: {path}")


if __name__ == "__main__":
    test_direction_of_travel_curved_corridor()
    test_follow_acc_when_both_lanes_blocked_but_safe_gap()
    test_wrong_way_mandatory_brake()
    test_no_sidewalk_overtake()
    test_astar_route_planner()
    print("\nALL 5 SAFETY & NAVIGATION TESTS PASSED!")
