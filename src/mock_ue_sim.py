"""
Standalone Mock Unreal Engine UDP Simulator with 3 road obstacles (cones, barricade, stalled car)
matching build_city.py so you can test the ROS 2 Overtake + AEB + Stanley loop anytime.

Usage:
  python src/mock_ue_sim.py
"""
import json
import math
import socket
import time

TX_ADDR = ("127.0.0.1", 9001)
RX_ADDR = ("127.0.0.1", 9002)
DT = 0.05  # 20 Hz
WHEELBASE = 2.75

OBSTACLES = [
    ("Obs_Cone_0", -85.0, -2.25),
    ("Obs_Cone_1", -84.0, -1.35),
    ("Obs_Barricade_1", -55.0, -1.75),
    ("Obs_Stalled_Car", 35.0, -1.75),
]


def main():
    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    rx.bind(RX_ADDR)
    rx.setblocking(False)

    ex, ey, yaw, speed = -115.0, -1.75, 0.0, 9.0
    steer, brake, aeb = 0.0, 0.0, False
    seq = 0
    print(f"[MOCK_UE] 3-Obstacle Overtake Simulator -> TX={TX_ADDR} RX={RX_ADDR}")

    try:
        while True:
            t0 = time.time()
            latest = None
            while True:
                try:
                    data, _ = rx.recvfrom(4096)
                    latest = json.loads(data.decode("utf-8"))
                except BlockingIOError:
                    break
                except Exception:
                    break
            if latest:
                brake = float(latest.get("brake_cmd", 0.0))
                aeb = bool(latest.get("aeb_active", False))
                steer = float(latest.get("steer_cmd", 0.0))
                if aeb or brake > 0.05:
                    speed = max(0.0, speed - (2.0 + 7.0 * max(brake, 1.0 if aeb else 0.0)) * DT)
                else:
                    target_v = float(latest.get("target_speed", 9.0))
                    accel = float(latest.get("accel_cmd", max(-3.0, min(2.5, (target_v - speed) * 1.2))))
                    speed = max(0.0, min(14.0, speed + accel * DT))

            ex += speed * math.cos(yaw) * DT
            ey += speed * math.sin(yaw) * DT
            yaw += (speed / WHEELBASE) * math.tan(steer) * DT
            if ex > 80.0:
                ex, ey, yaw, speed = -115.0, -1.75, 0.0, 9.0

            c, s = math.cos(-yaw), math.sin(-yaw)
            obs_list = []
            for oid, ox, oy in OBSTACLES:
                dx, dy = ox - ex, oy - ey
                dist = math.hypot(dx, dy)
                if dist <= 65.0:
                    obs_list.append({
                        "id": oid,
                        "x": round(ox, 3),
                        "y": round(oy, 3),
                        "rel_x": round(dx * c - dy * s, 3),
                        "rel_y": round(dx * s + dy * c, 3),
                        "dist": round(dist, 3),
                    })

            seq += 1
            pkt = {
                "seq": seq,
                "t_ue": round(time.time(), 4),
                "ego": {
                    "x": round(ex, 3),
                    "y": round(ey, 3),
                    "z": 0.0,
                    "yaw": round(math.degrees(yaw), 2),
                    "speed": round(speed, 3),
                    "steer_rad": round(steer, 4),
                    "aeb_active": aeb,
                },
                "obstacles": obs_list,
            }
            tx.sendto(json.dumps(pkt).encode("utf-8"), TX_ADDR)

            elapsed = time.time() - t0
            if elapsed < DT:
                time.sleep(DT - elapsed)
    except KeyboardInterrupt:
        print("\n[MOCK_UE] Stopped.")
    finally:
        tx.close()
        rx.close()


if __name__ == "__main__":
    main()
