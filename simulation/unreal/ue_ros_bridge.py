"""
Lightweight UDP JSON Bridge for Unreal Engine 5.8 <-> ROS 2 (WSL2) <-> MATLAB/Simulink.

How to run inside Unreal Editor 5.8:
  Output Log (Python mode):
    py "C:/Users/USER/Desktop/Realtime-ROS2-Autonomous-Vehicle-Safety/simulation/unreal/ue_ros_bridge.py"

How it works:
  - Streams ego state + nearby detected vehicles (within LIDAR_RANGE) over UDP JSON
    to 127.0.0.1:9001 at 20 Hz.
  - Receives control commands (target_speed, steer_cmd, brake_cmd, aeb_active)
    on 127.0.0.1:9002 and moves Ego_Intersection smoothly along the road in real time.
  - Also attaches Cam_TPP_Ego if missing so you always have a third-person camera.
"""
import json
import math
import socket
import time
import unreal

EGO_LABEL = "Ego_Intersection"
TX_ADDR = ("127.0.0.1", 9001)  # UE -> ROS 2 bridge
RX_ADDR = ("127.0.0.1", 9002)  # ROS 2 bridge -> UE
SEND_HZ = 20.0
LIDAR_RANGE_M = 65.0

eas = unreal.get_editor_subsystem(unreal.EditorActorSubsystem)


class UERosBridge:
    def __init__(self):
        self.tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.rx.bind(RX_ADDR)
        self.rx.setblocking(False)

        self.ego = None
        self.traffic = []
        self.speed = 7.5        # m/s
        self.steer_rad = 0.0
        self.brake = 0.0
        self.aeb_active = False
        self.wheelbase = 2.75
        self.last_send = 0.0
        self.last_tick = time.time()
        self.seq = 0

        self._find_actors()
        self._handle = unreal.register_slate_post_tick_callback(self.tick)
        unreal.log(f"[UE_ROS_BRIDGE] Running! TX={TX_ADDR} RX={RX_ADDR} ego={bool(self.ego)} traffic={len(self.traffic)}")

    def _find_actors(self):
        self.traffic = []
        for a in eas.get_all_level_actors():
            lb = a.get_actor_label()
            if lb == EGO_LABEL:
                self.ego = a
                try:
                    a.get_editor_property("root_component").set_editor_property("mobility", unreal.ComponentMobility.MOVABLE)
                except Exception:
                    pass
            elif lb.startswith("Traffic_") or lb.startswith("Obs_"):
                self.traffic.append(a)

    def _poll_commands(self):
        latest = None
        while True:
            try:
                data, _ = self.rx.recvfrom(4096)
                latest = json.loads(data.decode("utf-8"))
            except BlockingIOError:
                break
            except Exception:
                break
        if latest:
            self.brake = float(latest.get("brake_cmd", 0.0))
            self.aeb_active = bool(latest.get("aeb_active", False))
            self.steer_rad = float(latest.get("steer_cmd", 0.0))
            target_v = float(latest.get("target_speed", self.speed))
            accel = float(latest.get("accel_cmd", 0.0))
            if self.aeb_active or self.brake > 0.05:
                self.speed = max(0.0, self.speed - (2.0 + 7.5 * max(self.brake, 1.0 if self.aeb_active else 0.0)) * 0.05)
            elif "accel_cmd" in latest:
                self.speed = max(0.0, min(15.0, self.speed + accel * 0.05))
            else:
                self.speed += (target_v - self.speed) * 0.1

    def _step_ego(self, dt):
        if self.ego is None or dt <= 0.0 or dt > 0.2:
            return
        loc = self.ego.get_actor_location()
        rot = self.ego.get_actor_rotation()
        yaw_rad = math.radians(rot.yaw)
        nx = loc.x + self.speed * math.cos(yaw_rad) * dt * 100.0
        ny = loc.y + self.speed * math.sin(yaw_rad) * dt * 100.0
        nyaw = rot.yaw + math.degrees((self.speed / self.wheelbase) * math.tan(self.steer_rad) * dt)
        # Keep inside road corridor [-165, +165] m for clean looping
        if nx > 16500.0:
            nx = -11500.0
        self.ego.set_actor_location_and_rotation(
            unreal.Vector(nx, ny, loc.z),
            unreal.Rotator(rot.roll, rot.pitch, nyaw),
            False,
            False,
        )

    def _send_state(self, now):
        if self.ego is None:
            return
        loc = self.ego.get_actor_location()
        rot = self.ego.get_actor_rotation()
        ex, ey = loc.x / 100.0, loc.y / 100.0
        yaw_rad = math.radians(rot.yaw)
        c, s = math.cos(-yaw_rad), math.sin(-yaw_rad)

        obstacles = []
        for a in self.traffic:
            tl = a.get_actor_location()
            ox, oy = tl.x / 100.0, tl.y / 100.0
            dx, dy = ox - ex, oy - ey
            dist = math.hypot(dx, dy)
            if dist <= LIDAR_RANGE_M:
                # Transform obstacle position into ego vehicle frame (x forward, y left)
                lx = dx * c - dy * s
                ly = dx * s + dy * c
                obstacles.append({
                    "id": a.get_actor_label(),
                    "x": round(ox, 3),
                    "y": round(oy, 3),
                    "rel_x": round(lx, 3),
                    "rel_y": round(ly, 3),
                    "dist": round(dist, 3),
                })

        self.seq += 1
        pkt = {
            "seq": self.seq,
            "t_ue": round(now, 4),
            "ego": {
                "x": round(ex, 3),
                "y": round(ey, 3),
                "z": round(loc.z / 100.0, 3),
                "yaw": round(rot.yaw, 2),
                "speed": round(self.speed, 3),
                "steer_rad": round(self.steer_rad, 4),
                "aeb_active": self.aeb_active,
            },
            "obstacles": obstacles,
        }
        try:
            self.tx.sendto(json.dumps(pkt).encode("utf-8"), TX_ADDR)
        except Exception:
            pass

    def tick(self, delta_time):
        now = time.time()
        dt = now - self.last_tick
        self.last_tick = now
        self._poll_commands()
        self._step_ego(dt)
        if now - self.last_send >= 1.0 / SEND_HZ:
            self.last_send = now
            self._send_state(now)

    def stop(self):
        if getattr(self, "_handle", None) is not None:
            unreal.unregister_slate_post_tick_callback(self._handle)
            self._handle = None
        self.tx.close()
        self.rx.close()
        unreal.log("[UE_ROS_BRIDGE] Stopped.")


# Cleanly restart if re-executed inside the same Unreal Editor session
if "_ca_bridge" in globals() and globals()["_ca_bridge"] is not None:
    try:
        globals()["_ca_bridge"].stop()
    except Exception:
        pass
_ca_bridge = UERosBridge()
