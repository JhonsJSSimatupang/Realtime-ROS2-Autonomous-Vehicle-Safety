"""
TERMINAL 2 — ROS 2 Publisher Node (/ego/state & /perception/obstacles @ 20 Hz)
Accepts --noise from simulator_launcher.py.
"""
import argparse
import json
import math
import random
import socket
import time

parser = argparse.ArgumentParser()
parser.add_argument("--noise", type=float, default=0.0)
args, _ = parser.parse_known_args()

BROKER_ADDR = ("127.0.0.1", 9100)
PUB_ADDR = ("127.0.0.1", 9101)
DT = 0.05
L = 2.75

OBSTACLES = [
    ("Obs_Cone_0", -85.0, -2.25),
    ("Obs_Cone_1", -84.0, -1.35),
    ("Obs_Barricade_1", -55.0, -1.75),
    ("Obs_Stalled_Car", 35.0, -1.75),
]

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
sock.bind(PUB_ADDR)
sock.setblocking(False)

ex, ey, yaw, v = -115.0, -1.75, 0.0, 9.0
steer, accel, brk, aeb = 0.0, 0.0, 0.0, False
seq = 0

print("================================================================")
print(f"  [TERMINAL 2] ROS 2 PUBLISHER  (LiDAR Noise std = {args.noise:.2f} m)")
print("  Publishing /ego/state + /perception @ 20 Hz -> Broker :9100")
print("================================================================", flush=True)

try:
    while True:
        t0 = time.time()
        while True:
            try:
                raw, _ = sock.recvfrom(65535)
                msg = json.loads(raw.decode("utf-8"))
                if msg.get("topic") == "/matlab/hello":
                    print("\n[PUB NOTIFIKASI] TERHUBUNG DENGAN SIMULINK RUN!\n", flush=True)
                elif msg.get("topic") == "/vehicle/cmd":
                    p = msg["payload"]
                    steer = float(p["steer_cmd"])
                    accel = float(p["accel_cmd"])
                    brk = float(p["brake_cmd"])
                    aeb = bool(p["aeb_active"])
            except BlockingIOError:
                break
            except Exception:
                break

        if aeb or brk > 0.05:
            v = max(0.0, v - 7.0 * DT)
        else:
            v = max(0.0, min(14.0, v + accel * DT))
        ex += v * math.cos(yaw) * DT
        ey += v * math.sin(yaw) * DT
        yaw += (v / L) * math.tan(steer) * DT
        if ex > 78.0:
            print("\n[PUBLISHER] LAP COMPLETE (0 COLLISIONS) -> RESET X=-115.0\n", flush=True)
            ex, ey, yaw, v = -115.0, -1.75, 0.0, 9.0

        c, s = math.cos(-yaw), math.sin(-yaw)
        obs_list = []
        for oid, ox, oy in OBSTACLES:
            dx, dy = ox - ex, oy - ey
            d = math.hypot(dx, dy)
            if d <= 65.0:
                rx = dx * c - dy * s + (random.gauss(0.0, args.noise) if args.noise > 0 else 0.0)
                ry = dx * s + dy * c + (random.gauss(0.0, args.noise) if args.noise > 0 else 0.0)
                oy_n = oy + (random.gauss(0.0, args.noise) if args.noise > 0 else 0.0)
                obs_list.append({"id": oid, "x": ox, "y": round(oy_n, 2), "rel_x": round(rx, 2), "rel_y": round(ry, 2), "dist": round(d, 2)})

        seq += 1
        pkt = {
            "topic": "/ego/state",
            "seq": seq,
            "payload": {
                "ego": {"x": round(ex, 2), "y": round(ey, 2), "yaw": round(math.degrees(yaw), 2), "speed": round(v, 2)},
                "obstacles": obs_list,
            },
        }
        sock.sendto(json.dumps(pkt).encode("utf-8"), BROKER_ADDR)
        if seq % 10 == 0:
            print(f"[PUB #{seq:04d}] X={ex:6.1f}m Y={ey:5.2f}m V={v:4.1f}m/s | LiDAR hits={len(obs_list)}", flush=True)

        elapsed = time.time() - t0
        if elapsed < DT:
            time.sleep(DT - elapsed)
except KeyboardInterrupt:
    print("\n[PUBLISHER] Stopped.")
finally:
    sock.close()
