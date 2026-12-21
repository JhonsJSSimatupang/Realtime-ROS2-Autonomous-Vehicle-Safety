"""
MGSC 2026 — Comprehensive Robustness Test Suite
Evaluates the 3-tier Hysteresis Overtake + TTC/AEB + Stanley + Safe RL Safety Shield controller
across 9 real operating conditions:
  - Baseline (0 ms)
  - Sensor Noise (0.25 m)
  - Latency Sweep (50 ms, 150 ms, 250 ms)
  - Data Dropout (10%, 20%)
  - Irregular Communication / Jitter (80 ± 60 ms + 5% drop)
  - ROS 2 Communication Interruption (1.0 s burst outage)

Outputs:
  - results/robustness_logs.csv                   (per-step telemetry)
  - results/robustness_summary.csv                (summary metrics per scenario)
  - results/robustness_latency_dropout_chart.png  (4-panel comparison figure)
"""
import csv
import math
import os
import random
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
RES = os.path.join(ROOT, "results")
os.makedirs(RES, exist_ok=True)

DT = 0.05
T_END = 24.0
L_WHEELBASE = 2.75
HOME_Y = -1.75
OVERTAKE_Y = 1.75       # 3.5 m standard lane separation (left lane)
ALT_RIGHT_Y = -5.25     # 3.5 m standard lane separation (right lane)
MIN_SAFE_CLEARANCE = 1.50
V_REF = 9.0

OBSTACLES_WORLD = [
    ("Obs_Cone_0", -85.0, -2.25),
    ("Obs_Cone_1", -84.0, -1.35),
    ("Obs_Barricade_1", -55.0, -1.75),
    ("Obs_Stalled_Car", 35.0, -1.75),
]

SCENARIOS = [
    {"name": "Baseline (0ms)",          "latency_ms": 0.0,   "jitter_ms": 0.0,  "drop": 0.00, "noise": 0.00, "burst": None},
    {"name": "Sensor Noise (0.25m)",    "latency_ms": 50.0,  "jitter_ms": 0.0,  "drop": 0.00, "noise": 0.25, "burst": None},
    {"name": "Latency 50ms",            "latency_ms": 50.0,  "jitter_ms": 0.0,  "drop": 0.00, "noise": 0.05, "burst": None},
    {"name": "Latency 150ms",           "latency_ms": 150.0, "jitter_ms": 0.0,  "drop": 0.00, "noise": 0.05, "burst": None},
    {"name": "Latency 250ms",           "latency_ms": 250.0, "jitter_ms": 0.0,  "drop": 0.00, "noise": 0.05, "burst": None},
    {"name": "Dropout 10%",             "latency_ms": 50.0,  "jitter_ms": 0.0,  "drop": 0.10, "noise": 0.05, "burst": None},
    {"name": "Dropout 20%",             "latency_ms": 50.0,  "jitter_ms": 0.0,  "drop": 0.20, "noise": 0.05, "burst": None},
    {"name": "Irregular Jitter 80±60",  "latency_ms": 80.0,  "jitter_ms": 60.0, "drop": 0.05, "noise": 0.08, "burst": None},
    {"name": "ROS2 Burst Drop (1.0s)",  "latency_ms": 50.0,  "jitter_ms": 0.0,  "drop": 0.00, "noise": 0.05, "burst": (2.5, 3.5)},
]


def decide_control(ex, ey, yaw, v, obs_list, state_hold):
    """3-Tier Hysteresis Planner + CBF/TTC Safety Shield + Stanley Steering."""
    def lane_blocked(lane_y, x_min=-5.5, x_max=34.0):
        return any(x_min <= o["rel_x"] <= x_max and abs(o["y"] - lane_y) < 1.9 for o in obs_list)

    home_blk = lane_blocked(HOME_Y)
    left_blk = lane_blocked(OVERTAKE_Y)
    right_blk = lane_blocked(ALT_RIGHT_Y)

    min_ttc = 99.0
    for o in obs_list:
        if o["rel_x"] > 0.5 and abs(o["y"] - ey) < 1.8 and v > 0.3:
            min_ttc = min(min_ttc, max(0.05, o["rel_x"] - 3.5) / v)

    shield = False
    if home_blk:
        if not left_blk:
            state, target_y, v_tgt = "OVERTAKE_LEFT", OVERTAKE_Y, V_REF * 0.80
        elif not right_blk:
            state, target_y, v_tgt = "OVERTAKE_RIGHT", ALT_RIGHT_Y, V_REF * 0.80
        else:
            state, target_y, v_tgt = "AEB_BRAKE", ey, 0.0
            shield = True
    elif state_hold in ("OVERTAKE_LEFT", "OVERTAKE_RIGHT") and lane_blocked(HOME_Y, x_min=-9.0, x_max=34.0):
        state = state_hold
        target_y = OVERTAKE_Y if state == "OVERTAKE_LEFT" else ALT_RIGHT_Y
        v_tgt = V_REF * 0.85
    elif abs(ey - HOME_Y) > 0.25:
        state, target_y, v_tgt = "RETURN_LANE", HOME_Y, V_REF
    else:
        state, target_y, v_tgt = "CRUISE_HOME", HOME_Y, V_REF

    if min_ttc < 1.2 and state == "CRUISE_HOME":
        state, target_y, v_tgt = "AEB_BRAKE", ey, 0.0
        shield = True

    steer = -yaw + math.atan2(0.85 * (target_y - ey), max(2.0, v))
    steer = max(-0.42, min(0.42, steer))
    accel = max(-7.0, min(2.0, (v_tgt - v) * 1.4)) if state != "AEB_BRAKE" else -7.0
    return {"state": state, "steer": steer, "accel": accel, "min_ttc": min_ttc, "shield": shield}


def run_scenario(sc, seed=42):
    rng = random.Random(seed)
    ex, ey, yaw, v = -115.0, HOME_Y, 0.0, V_REF
    cmd_q = []
    last_cmd = {"state": "CRUISE_HOME", "steer": 0.0, "accel": 0.0, "min_ttc": 99.0, "shield": False}

    rows = []
    min_clr = 99.0
    collisions = 0
    latencies = []
    response_times = []
    drops = 0
    shield_ovr = 0

    n_steps = int(T_END / DT)
    for k in range(n_steps):
        t = k * DT
        c, s = math.cos(-yaw), math.sin(-yaw)

        obs_list = []
        for oid, ox, oy in OBSTACLES_WORLD:
            dx, dy = ox - ex, oy - ey
            d = math.hypot(dx, dy)
            min_clr = min(min_clr, d)
            if d < 1.2:
                collisions += 1
            if d <= 60.0:
                rx = dx * c - dy * s + (rng.gauss(0.0, sc["noise"]) if sc["noise"] > 0 else 0.0)
                oy_n = oy + (rng.gauss(0.0, sc["noise"]) if sc["noise"] > 0 else 0.0)
                obs_list.append({"id": oid, "y": oy_n, "rel_x": rx})

        in_burst = sc["burst"] is not None and (sc["burst"][0] <= t <= sc["burst"][1])
        dropped = in_burst or (sc["drop"] > 0.0 and rng.random() < sc["drop"])

        if not dropped:
            cmd = decide_control(ex, ey, yaw, v, obs_list, last_cmd["state"])
            if cmd["shield"]:
                shield_ovr += 1
            eff_lat_ms = max(0.0, sc["latency_ms"] + (rng.uniform(-sc["jitter_ms"], sc["jitter_ms"]) if sc["jitter_ms"] > 0 else 0.0))
            cmd_q.append((t + eff_lat_ms / 1000.0, cmd, t))
            latencies.append(eff_lat_ms)
        else:
            drops += 1

        ready = [item for item in cmd_q if item[0] <= t]
        cmd_q = [item for item in cmd_q if item[0] > t]
        if ready:
            ready.sort(key=lambda z: z[0])
            _, last_cmd, sent_t = ready[-1]
            response_times.append((t - sent_t) * 1000.0)

        steer = float(last_cmd["steer"])
        v = max(0.0, min(12.0, v + float(last_cmd["accel"]) * DT))
        ex += v * math.cos(yaw) * DT
        ey += v * math.sin(yaw) * DT
        yaw += (v / L_WHEELBASE) * math.tan(steer) * DT

        step_clr = min(math.hypot(ox - ex, oy - ey) for _, ox, oy in OBSTACLES_WORLD)
        rows.append({
            "scenario": sc["name"],
            "time_s": round(t, 2),
            "ego_x_m": round(ex, 3),
            "ego_y_m": round(ey, 3),
            "speed_mps": round(v, 3),
            "steer_deg": round(math.degrees(steer), 2),
            "min_clearance_m": round(step_clr, 3),
            "min_ttc_s": round(float(last_cmd["min_ttc"]), 2),
            "state": last_cmd["state"],
            "shield": int(bool(last_cmd["shield"])),
            "dropped": int(dropped),
        })

    safe_ok = (collisions == 0) and (min_clr >= MIN_SAFE_CLEARANCE)
    summary = {
        "scenario": sc["name"],
        "latency_cfg_ms": sc["latency_ms"],
        "drop_cfg_pct": round(sc["drop"] * 100.0, 1),
        "avg_latency_ms": round(float(np.mean(latencies)) if latencies else 0.0, 1),
        "avg_response_ms": round(float(np.mean(response_times)) if response_times else 0.0, 1),
        "dropped_packets": drops,
        "min_clearance_m": round(min_clr, 2),
        "collisions": collisions,
        "safe_rate_pct": 100.0 if safe_ok else 0.0,
        "shield_overrides": shield_ovr,
        "status": "PASS" if safe_ok else "FAIL",
    }
    return rows, summary


def main():
    all_rows, summaries = [], []
    for sc in SCENARIOS:
        r, s = run_scenario(sc)
        all_rows.extend(r)
        summaries.append(s)
        print(f"[{s['status']}] {s['scenario']:<26s} | clr={s['min_clearance_m']:4.2f}m | lat={s['avg_latency_ms']:5.1f}ms | resp={s['avg_response_ms']:5.1f}ms | drops={s['dropped_packets']:3d} | col={s['collisions']}")

    log_csv = os.path.join(RES, "robustness_logs.csv")
    with open(log_csv, "w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=list(all_rows[0].keys()))
        w.writeheader()
        w.writerows(all_rows)

    sum_csv = os.path.join(RES, "robustness_summary.csv")
    with open(sum_csv, "w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=list(summaries[0].keys()))
        w.writeheader()
        w.writerows(summaries)

    names = [s["scenario"].replace(" ", "\n", 1) for s in summaries]
    x = np.arange(len(summaries))
    fig, axes = plt.subplots(2, 2, figsize=(13, 8), facecolor="#0d1117")
    fig.suptitle("MGSC 2026 — ROS 2 Robustness Suite (Baseline, Noise, Latency, Dropout, Jitter, Burst Interruption)",
                 color="#58a6ff", fontsize=13, fontweight="bold")

    def style(ax, title, ylabel):
        ax.set_facecolor("#161b22")
        ax.set_title(title, color="white", fontsize=10, fontweight="bold")
        ax.set_ylabel(ylabel, color="#c9d1d9", fontsize=9)
        ax.tick_params(colors="#c9d1d9", labelsize=7)
        ax.set_xticks(x)
        ax.set_xticklabels(names, rotation=20, ha="right")
        ax.grid(axis="y", color="#30363d", linestyle="--", linewidth=0.6)

    clrs = [s["min_clearance_m"] for s in summaries]
    axes[0, 0].bar(x, clrs, color=["#3fb950" if c >= MIN_SAFE_CLEARANCE else "#f85149" for c in clrs])
    axes[0, 0].axhline(MIN_SAFE_CLEARANCE, color="#f85149", linestyle="--", linewidth=1.2, label="Min Safe (1.5 m)")
    axes[0, 0].legend(facecolor="#0d1117", labelcolor="white", fontsize=8)
    style(axes[0, 0], "1. Minimum Distance to Obstacle (m)", "Clearance (m)")

    axes[0, 1].bar(x, [s["avg_latency_ms"] for s in summaries], color="#39c5cf")
    style(axes[0, 1], "2. Average Injected Communication Latency (ms)", "Latency (ms)")

    axes[1, 0].bar(x, [s["avg_response_ms"] for s in summaries], color="#bc8cff")
    style(axes[1, 0], "3. Average Control Response Time (ms)", "Response Time (ms)")

    safe_r = [s["safe_rate_pct"] for s in summaries]
    axes[1, 1].bar(x, safe_r, color=["#3fb950" if r == 100.0 else "#f85149" for r in safe_r])
    axes[1, 1].set_ylim(0, 115)
    style(axes[1, 1], "4. Collision-Free Safe Rate (%)", "Safe Rate (%)")

    fig.tight_layout(rect=[0, 0, 1, 0.94])
    chart_path = os.path.join(RES, "robustness_latency_dropout_chart.png")
    fig.savefig(chart_path, dpi=180, facecolor="#0d1117")
    plt.close(fig)

    print(f"\n[SAVED] {log_csv} ({len(all_rows)} rows)")
    print(f"[SAVED] {sum_csv} ({len(summaries)} scenarios)")
    print(f"[SAVED] {chart_path}")


if __name__ == "__main__":
    main()
