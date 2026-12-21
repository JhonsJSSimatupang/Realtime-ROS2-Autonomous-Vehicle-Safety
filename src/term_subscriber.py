"""
TERMINAL 3 — ROS 2 Subscriber & Controller Node
Accepts --mode (rl_shield | fsm_stanley) and --speed from simulator_launcher.py.
"""
import argparse
import json
import math
import os
import socket

parser = argparse.ArgumentParser()
parser.add_argument("--mode", choices=("rl_shield", "fsm_stanley"), default="rl_shield")
parser.add_argument("--speed", type=float, default=9.0)
args, _ = parser.parse_known_args()

BROKER_ADDR = ("127.0.0.1", 9100)
SUB_ADDR = ("127.0.0.1", 9102)
ACTIONS = ("CRUISE_HOME", "OVERTAKE_RIGHT", "OVERTAKE_LEFT", "BRAKE")

q_path = os.path.join(os.path.dirname(__file__), "ros2_ws", "src", "ca_bridge", "ca_bridge", "q_table.json")
with open(q_path, "r", encoding="utf-8") as fh:
    Q = json.load(fh)["q_table"]

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
sock.bind(SUB_ADDR)

seq = 0
print("================================================================")
print(f"  [TERMINAL 3] ROS 2 SUBSCRIBER  (MODE={args.mode}, V_REF={args.speed:.1f} m/s)")
print("  Listening on :9102 -> Publishing /vehicle/cmd -> Broker :9100")
print("================================================================", flush=True)

try:
    while True:
        raw, _ = sock.recvfrom(65535)
        msg = json.loads(raw.decode("utf-8"))
        if msg.get("topic") == "/matlab/hello":
            print("\n[SUB NOTIFIKASI] TERHUBUNG DENGAN SIMULINK RUN!\n", flush=True)
            continue
        if msg.get("topic") != "/ego/state":
            continue
        ego = msg["payload"]["ego"]
        obs_list = msg["payload"]["obstacles"]
        ey, v = float(ego["y"]), float(ego["speed"])
        yaw = math.radians(float(ego["yaw"]))

        def blk(ty, mn=-5.0, mx=32.0):
            return 1 if any(mn <= o.get("rel_x", 0.0) <= mx and abs(o.get("y", o.get("rel_y", 99.0)) - ty) < 1.9 for o in obs_list) else 0

        hb, rb, lb = blk(-1.75, -5.0, 32.0), blk(-5.25, -6.0, 32.0), blk(1.75, -6.0, 32.0)
        shield = False
        if args.mode == "rl_shield":
            in_home = 1 if abs(ey + 1.75) < 1.2 else 0
            s_idx = (hb << 3) | (rb << 2) | (lb << 1) | in_home
            rl_act = ACTIONS[max(range(4), key=lambda i: Q[s_idx][i])]
            safe_act = rl_act
            if (rl_act == "CRUISE_HOME" and hb) or (rl_act == "OVERTAKE_RIGHT" and rb) or (rl_act == "OVERTAKE_LEFT" and lb):
                shield = True
                safe_act = "OVERTAKE_RIGHT" if not rb else ("OVERTAKE_LEFT" if not lb else "BRAKE")
        else:
            rl_act = "FSM_RULE"
            safe_act = ("OVERTAKE_RIGHT" if not rb else ("OVERTAKE_LEFT" if not lb else "BRAKE")) if hb else "CRUISE_HOME"

        if safe_act == "OVERTAKE_RIGHT":
            ty, tv, brk, aeb = -5.25, args.speed * 0.78, 0.0, False
        elif safe_act == "OVERTAKE_LEFT":
            ty, tv, brk, aeb = 1.75, args.speed * 0.78, 0.0, False
        elif safe_act == "BRAKE":
            ty, tv, brk, aeb = ey, 0.0, 1.0, True
        else:
            ty, tv, brk, aeb = -1.75, args.speed, 0.0, False

        accel = max(-2.5, min(2.0, (tv - v) * 1.1)) if not aeb else 0.0
        steer = max(-0.42, min(0.42, -yaw + math.atan2(0.85 * (ty - ey), max(2.0, v))))
        steer_deg = round(math.degrees(steer), 2)

        cmd = {
            "topic": "/vehicle/cmd",
            "payload": {
                "state": safe_act, "rl_action": rl_act, "shield": shield,
                "target_speed": round(tv, 2), "accel_cmd": round(accel, 3),
                "brake_cmd": brk, "steer_cmd": round(steer, 4),
                "steer_deg": steer_deg, "aeb_active": aeb,
            },
        }
        sock.sendto(json.dumps(cmd).encode("utf-8"), BROKER_ADDR)
        seq += 1
        if seq % 10 == 0:
            print(f"[SUB #{seq:04d}] {rl_act:<14s} SH={'ON ' if shield else 'OFF'} -> "
                  f"CMD={safe_act:<14s} STEER={steer_deg:+5.1f}deg V_ref={tv:.1f}", flush=True)
except KeyboardInterrupt:
    print("\n[SUBSCRIBER] Stopped.")
finally:
    sock.close()
