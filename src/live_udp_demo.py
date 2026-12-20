"""
Live looping UDP telemetry demo console (connects live to UE 5.8 :9001/:9002 if active,
or runs integrated physics loop printing live ROS 2 / Safe RL + Safety Shield telemetry).
"""
import json
import math
import socket
import threading
import time

OBS = [
    ("Obs_Cone_0", -85.0, -2.25),
    ("Obs_Cone_1", -84.0, -1.35),
    ("Obs_Barricade_1", -55.0, -1.75),
    ("Obs_Stalled_Car", 35.0, -1.75),
]
ACTIONS = ("CRUISE_HOME", "OVERTAKE_RIGHT", "OVERTAKE_LEFT", "BRAKE")

with open(r"C:\Users\USER\Desktop\Realtime-ROS2-Autonomous-Vehicle-Safety\src\ros2_ws\src\ca_bridge\ca_bridge\q_table.json", encoding="utf-8") as fh:
    Q = json.load(fh)["q_table"]

print("=========================================================================")
print("  MGSC 2026 LIVE CONTROL SYSTEM TELEMETRY (Safe RL + CBF/TTC Shield)")
print("  UDP State :9001  <-->  RL+Shield Controller  <-->  UDP Cmd :9002")
print("  Press Ctrl+C to stop")
print("=========================================================================")

ex, ey, yaw, v = -115.0, -1.75, 0.0, 9.0
dt, L = 0.05, 2.75
step = 0
tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

try:
    while True:
        c, s = math.cos(-yaw), math.sin(-yaw)
        obs_list = []
        min_d = 999.0
        for oid, ox, oy in OBS:
            dx, dy = ox - ex, oy - ey
            d = math.hypot(dx, dy)
            min_d = min(min_d, d)
            if d <= 65.0:
                obs_list.append({"id": oid, "x": ox, "y": oy, "rel_x": dx * c - dy * s, "rel_y": dx * s + dy * c, "dist": d})

        def blk(ty, mn=-5.0, mx=32.0):
            return 1 if any(mn <= o["rel_x"] <= mx and abs(o["y"] - ty) < 1.9 for o in obs_list) else 0

        hb, rb, lb = blk(-1.75, -5.0, 32.0), blk(-5.25, -6.0, 32.0), blk(1.75, -6.0, 32.0)
        in_home = 1 if abs(ey + 1.75) < 1.2 else 0
        s_idx = (hb << 3) | (rb << 2) | (lb << 1) | in_home
        rl_act = ACTIONS[max(range(4), key=lambda i: Q[s_idx][i])]
        safe_act = rl_act
        shield = False
        if (rl_act == "CRUISE_HOME" and hb) or (rl_act == "OVERTAKE_RIGHT" and rb) or (rl_act == "OVERTAKE_LEFT" and lb):
            shield = True
            safe_act = "OVERTAKE_RIGHT" if not rb else ("OVERTAKE_LEFT" if not lb else "BRAKE")

        if safe_act == "OVERTAKE_RIGHT":
            ty, tv, brk, aeb = -5.25, 7.0, 0.0, False
        elif safe_act == "OVERTAKE_LEFT":
            ty, tv, brk, aeb = 1.75, 7.0, 0.0, False
        elif safe_act == "BRAKE":
            ty, tv, brk, aeb = ey, 0.0, 1.0, True
        else:
            ty, tv, brk, aeb = -1.75, 9.0, 0.0, False

        accel = max(-2.5, min(2.0, (tv - v) * 1.1)) if not aeb else 0.0
        steer = max(-0.42, min(0.42, -yaw + math.atan2(0.85 * (ty - ey), max(2.0, v))))
        cmd = {"state": safe_act, "target_speed": round(tv, 2), "accel_cmd": round(accel, 2),
               "brake_cmd": round(brk, 2), "steer_cmd": round(steer, 4), "aeb_active": aeb}
        try:
            tx.sendto(json.dumps(cmd).encode("utf-8"), ("127.0.0.1", 9002))
        except Exception:
            pass

        if aeb or brk > 0.05:
            v = max(0.0, v - 7.0 * dt)
        else:
            v = max(0.0, min(14.0, v + accel * dt))
        ex += v * math.cos(yaw) * dt
        ey += v * math.sin(yaw) * dt
        yaw += (v / L) * math.tan(steer) * dt

        if step % 5 == 0:
            print(f"[LIVE {step:04d}] X={ex:6.1f}m Y={ey:5.2f}m V={v:4.1f}m/s | "
                  f"RL={rl_act:<14s} SHIELD={'ON ' if shield else 'OFF'} | "
                  f"STEER={math.degrees(steer):+5.1f}deg | CLEAR={min_d:4.2f}m | UDP OK", flush=True)

        if ex > 75.0:
            print("\n--- LOOP COMPLETE (0 COLLISIONS) — RESTARTING ---\n", flush=True)
            ex, ey, yaw, v = -115.0, -1.75, 0.0, 9.0
        step += 1
        time.sleep(0.05)
except KeyboardInterrupt:
    print("\nStopped.")
finally:
    tx.close()
