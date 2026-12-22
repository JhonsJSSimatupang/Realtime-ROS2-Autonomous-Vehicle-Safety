"""
MGSC 2026 — CARLA 0.9.15 + ROS 2 + MATLAB Paper-Grounded Autonomous Simulator
Matches the exact HUD sketch:
  - Starting Menu: "Sambung ROS 2 untuk MATLAB" (IP/Port, Stage/Weather, Latency/Noise, Mode)
  - Main View: CARLA 3D Camera (Switch FPP / TPP with [V] key)
  - Top-Left PiP:   [LiDAR]  Real-time 3D Rainbow Point Cloud (Velodyne/Ouster style, 3D tilt + range rings)
  - Top-Right In:   [Map]    Live A -> B Minimap with route, ego arrow, cars, & pedestrians
  - Top-Right Out:  [ComVis] Front Camera + 3D-projected 2D Bounding Boxes (CAR / PERSON / RED LIGHT)

Control algorithms grounded in verified papers:
  - Stanley Lateral Controller (Hoffmann et al., IEEE ACC 2007)
  - Time-to-Collision (TTC) Risk Metric (Vogel, 2003; DTTCNet IEEE 2024)
  - Safe RL (Q-Learning) + CBF/TTC Safety Shield (q_table.json)
  - ROS 2 DDS Timing & Latency Injection (Macenski et al., Science Robotics 2022; Casini et al., ECRTS 2019)
"""
import argparse
import collections
import heapq
import json
import math
import os
import random
import socket
import time
import tkinter as tk
from tkinter import ttk

from predictive_ai_safety import PredictiveAISafetyShield

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
Q_TABLE_PATH = os.path.join(ROOT, "src", "ros2_ws", "src", "ca_bridge", "ca_bridge", "q_table.json")
ACTIONS = ("CRUISE_HOME", "OVERTAKE_RIGHT", "OVERTAKE_LEFT", "BRAKE")

WEATHERS = ("ClearNoon", "ClearSunset", "HardRainNoon", "WetCloudySunset", "SoftRainSunset", "HardRainNight")
TOWNS = ("Town10HD_Opt", "Town03", "Town01", "Town02", "Town04", "Town05")


def load_q_table():
    if os.path.exists(Q_TABLE_PATH):
        try:
            with open(Q_TABLE_PATH, "r", encoding="utf-8") as fh:
                return json.load(fh)["q_table"]
        except Exception:
            pass
    q = [[0.0, 0.0, 0.0, 0.0] for _ in range(16)]
    for s in range(16):
        hb, rb, lb = (s >> 3) & 1, (s >> 2) & 1, (s >> 1) & 1
        q[s][1 if (hb and not rb) else (2 if (hb and not lb) else (3 if hb else 0))] = 10.0
    return q


def wrap_angle(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def build_rainbow_lut(n=256):
    lut = []
    for i in range(n):
        t = i / float(n - 1)
        r = int(255 * max(0.0, min(1.0, 1.5 - abs(4.0 * t - 3.0))))
        g = int(255 * max(0.0, min(1.0, 1.5 - abs(4.0 * t - 2.0))))
        b = int(255 * max(0.0, min(1.0, 1.5 - abs(4.0 * t - 1.0))))
        lut.append((r, g, b))
    return lut


RAINBOW_LUT = build_rainbow_lut(256)


# ----------------------------------------------------------------------
# 1. Paper-Grounded Safe RL + CBF/TTC Shield + Waypoint Stanley Controller
# ----------------------------------------------------------------------
class PaperController:
    def __init__(self, mode="rl_shield", v_ref=9.0, k_stanley=0.95, ttc_aeb=1.8):
        self.mode = mode
        self.v_ref = v_ref
        self.k_stanley = k_stanley
        self.ttc_aeb = ttc_aeb
        self.Q = load_q_table()
        self.shield_overrides = 0

    def compute(self, ego_speed, heading_err, cross_track_err, obstacles, red_light=False,
                can_overtake_left=False, can_overtake_right=False, lidar_front_block=False,
                last_steer=0.0, d_safe_m=7.5, wrong_way=False):
        # obstacles: list of {"rel_x", "rel_y", "kind"} in ego frame (x forward, y right)
        # Curvature of predicted direction-of-travel arc (kinematic bicycle, L = 2.85 m)
        curvature = math.tan(max(-0.45, min(0.45, last_steer))) / 2.85

        def arc_offset(rx):
            return 0.5 * curvature * rx * rx

        look_front = max(14.0, min(28.0, d_safe_m + 8.0))
        front_dists = [
            o["rel_x"] for o in obstacles
            if 0.8 <= o["rel_x"] <= look_front and abs(o["rel_y"] - arc_offset(o["rel_x"])) < 1.65
        ]
        min_front = min(front_dists) if front_dists else 99.0
        hb = lidar_front_block or wrong_way or bool(front_dists)
        rb = (not can_overtake_right) or any(
            -4.0 <= o["rel_x"] <= look_front and 1.65 <= (o["rel_y"] - arc_offset(o["rel_x"])) <= 5.1
            for o in obstacles
        )
        lb = (not can_overtake_left) or any(
            -4.0 <= o["rel_x"] <= look_front and -5.1 <= (o["rel_y"] - arc_offset(o["rel_x"])) <= -1.65
            for o in obstacles
        )

        # Time-to-Collision strictly along the predicted direction-of-travel corridor
        min_ttc = 99.0
        for o in obstacles:
            if o["rel_x"] > 0.8 and abs(o["rel_y"] - arc_offset(o["rel_x"])) < 1.7 and ego_speed > 0.3:
                min_ttc = min(min_ttc, max(0.05, o["rel_x"] - 3.2) / ego_speed)

        if self.mode == "rl_shield":
            s_idx = (int(hb) << 3) | (int(rb) << 2) | (int(lb) << 1) | 1
            rl_act = ACTIONS[max(range(4), key=lambda i: self.Q[s_idx][i])]
            safe_act = rl_act
            shield = False
            if (rl_act == "CRUISE_HOME" and hb) or (rl_act == "OVERTAKE_RIGHT" and rb) or (rl_act == "OVERTAKE_LEFT" and lb):
                shield = True
                self.shield_overrides += 1
                if not rb:
                    safe_act = "OVERTAKE_RIGHT"
                elif not lb:
                    safe_act = "OVERTAKE_LEFT"
                elif min_front > d_safe_m and not lidar_front_block and not red_light and not wrong_way:
                    safe_act = "FOLLOW_ACC"
                else:
                    safe_act = "BRAKE"
        else:
            rl_act, shield = "FSM_RULE", False
            safe_act = ("OVERTAKE_RIGHT" if not rb else ("OVERTAKE_LEFT" if not lb else ("FOLLOW_ACC" if (min_front > d_safe_m and not wrong_way) else "BRAKE"))) if hb else "CRUISE_HOME"

        # MANDATORY direction-of-travel safety override
        if red_light or lidar_front_block or wrong_way or (min_ttc < self.ttc_aeb and safe_act not in ("OVERTAKE_RIGHT", "OVERTAKE_LEFT")):
            if safe_act != "BRAKE":
                shield = True
                self.shield_overrides += 1
            safe_act = "BRAKE"

        # Gentle lateral offset ONLY when a real drivable adjacent lane exists!
        if safe_act == "OVERTAKE_RIGHT" and can_overtake_right:
            lat_offset, v_target, brake = 2.8, self.v_ref * 0.72, 0.0
        elif safe_act == "OVERTAKE_LEFT" and can_overtake_left:
            lat_offset, v_target, brake = -2.8, self.v_ref * 0.72, 0.0
        elif safe_act == "FOLLOW_ACC":
            lat_offset, v_target, brake = 0.0, self.v_ref * 0.55, 0.0
        elif safe_act == "BRAKE":
            lat_offset, v_target, brake = 0.0, 0.0, 0.85
        else:
            safe_act = "CRUISE_HOME"
            lat_offset, v_target, brake = 0.0, self.v_ref, 0.0

        # Stanley Steering Law (Hoffmann et al., IEEE ACC 2007)
        cte = cross_track_err + lat_offset
        steer = heading_err + math.atan2(self.k_stanley * cte, max(3.5, ego_speed))
        steer = max(-0.38, min(0.38, steer))
        throttle = max(0.0, min(0.68, (v_target - ego_speed) * 0.25)) if brake == 0.0 else 0.0

        return {
            "state": safe_act, "rl_action": rl_act, "shield": shield,
            "throttle": round(throttle, 3), "brake": round(brake, 3),
            "steer": round(steer, 4), "min_ttc": round(min_ttc, 2),
        }


# ----------------------------------------------------------------------
# 2. 3D -> 2D Pinhole Projection for ComVis Bounding Boxes
# ----------------------------------------------------------------------
def project_point_to_cam(wx, wy, wz, cam_tf, img_w, img_h, fov_deg):
    loc = cam_tf.location
    dx, dy, dz = wx - loc.x, wy - loc.y, wz - loc.z
    yaw = math.radians(cam_tf.rotation.yaw)
    pitch = math.radians(cam_tf.rotation.pitch)

    cy, sy = math.cos(-yaw), math.sin(-yaw)
    cp, sp = math.cos(-pitch), math.sin(-pitch)

    # Rotate world delta into camera local frame (x forward, y right, z up)
    x1 = dx * cy - dy * sy
    y1 = dx * sy + dy * cy
    z1 = dz

    x_cam = x1 * cp - z1 * sp
    z_cam = x1 * sp + z1 * cp
    y_cam = y1

    if x_cam <= 1.2:
        return None
    f = (img_w / 2.0) / math.tan(math.radians(fov_deg / 2.0))
    u = (img_w / 2.0) + (y_cam / x_cam) * f
    v = (img_h / 2.0) - (z_cam / x_cam) * f
    return u, v, x_cam


# ----------------------------------------------------------------------
# 2.5 Lightweight A* Road Route Planner (A -> B on CARLA Waypoints)
# ----------------------------------------------------------------------
def build_waypoint_key(wp):
    return (wp.road_id, wp.lane_id, int(round(wp.s / 5.0)))


def plan_route_waypoints(cmap, carla_mod, start_loc, dest_loc, step=5.0, max_iters=600):
    """Compute a drivable road-following route [(x, y), ...] from A to B using A*."""
    start_wp = cmap.get_waypoint(start_loc, project_to_road=True, lane_type=carla_mod.LaneType.Driving)
    goal_wp = cmap.get_waypoint(dest_loc, project_to_road=True, lane_type=carla_mod.LaneType.Driving)
    if start_wp is None or goal_wp is None:
        return []
    gx, gy = goal_wp.transform.location.x, goal_wp.transform.location.y

    def heur(loc):
        return math.hypot(loc.x - gx, loc.y - gy)

    start_k = build_waypoint_key(start_wp)
    pq = [(heur(start_wp.transform.location), 0.0, 0, start_wp, start_k)]
    came_from = {}
    g_score = {start_k: 0.0}
    wp_by_k = {start_k: start_wp}
    best_k = start_k
    best_h = heur(start_wp.transform.location)
    uid = 0

    for _ in range(max_iters):
        if not pq:
            break
        _f, g, _u, cur_wp, cur_k = heapq.heappop(pq)
        h_cur = heur(cur_wp.transform.location)
        if h_cur < best_h:
            best_h = h_cur
            best_k = cur_k
        if h_cur <= 9.0:
            best_k = cur_k
            break

        neighbors = []
        for nwp in cur_wp.next(step):
            # Mildly prefer right/outer lanes away from double-yellow centerline
            lmk = getattr(nwp, "left_lane_marking", None)
            mk_pen = 1.5 if (lmk is not None and str(lmk.type) in ("SolidSolid", "Solid")) else 0.0
            neighbors.append((nwp, step + mk_pen))
        lw = cur_wp.get_left_lane()
        if lw is not None and lw.lane_type == carla_mod.LaneType.Driving and lw.lane_id * cur_wp.lane_id > 0:
            neighbors.append((lw, step * 3.5))
        rw = cur_wp.get_right_lane()
        if rw is not None and rw.lane_type == carla_mod.LaneType.Driving and rw.lane_id * cur_wp.lane_id > 0:
            neighbors.append((rw, step * 2.5))

        for nwp, cost in neighbors:
            nk = build_waypoint_key(nwp)
            ng = g + cost
            if ng < g_score.get(nk, 1e18):
                g_score[nk] = ng
                came_from[nk] = cur_k
                wp_by_k[nk] = nwp
                uid += 1
                heapq.heappush(pq, (ng + heur(nwp.transform.location), ng, uid, nwp, nk))

    path = []
    k = best_k
    while k in came_from:
        loc = wp_by_k[k].transform.location
        path.append((loc.x, loc.y))
        k = came_from[k]
    sloc = wp_by_k[start_k].transform.location
    path.append((sloc.x, sloc.y))
    path.reverse()
    return path


# ----------------------------------------------------------------------
# 3. CARLA Live Runner with Exact Sketch HUD (LiDAR | Map | ComVis)
# ----------------------------------------------------------------------
def run_carla_session(cfg):
    import numpy as np
    import pygame
    import carla

    pygame.init()
    W, H = 1280, 720
    screen = pygame.display.set_mode((W, H))
    pygame.display.set_caption("MGSC 2026 — CARLA + ROS 2 + MATLAB Autonomous Simulator")
    font = pygame.font.SysFont("Consolas", 14, bold=True)
    font_sm = pygame.font.SysFont("Consolas", 11, bold=True)
    font_lg = pygame.font.SysFont("Consolas", 34, bold=True)
    clock = pygame.time.Clock()

    # Synthesized zero-dependency automotive ADAS chimes ([S] mute/unmute toggle)
    sound_enabled = [True]
    snd = {"brake": None, "caution": None, "arrive": None, "fuel": None, "refuel": None, "engine": None, "pedal_brk": None, "park": None}
    last_snd_t = {"brake": 0.0, "caution": 0.0, "fuel": 0.0, "pedal_brk": 0.0, "park": 0.0}
    arrived_played = [False]
    eng_chan = [None]
    try:
        pygame.mixer.init(frequency=22050, size=-16, channels=2, buffer=512)
        pygame.mixer.set_num_channels(8)

        def make_tone(freqs, dur_s=0.14, vol=0.22):
            sr = 22050
            parts = []
            for fr in freqs:
                t = np.linspace(0.0, dur_s, int(sr * dur_s), endpoint=False)
                env = np.minimum(1.0, t / 0.012) * np.minimum(1.0, (dur_s - t) / 0.025)
                wave = (np.sin(2.0 * np.pi * fr * t) * env * vol * 32767.0).astype(np.int16)
                parts.append(wave)
            mono = np.concatenate(parts)
            return pygame.sndarray.make_sound(np.column_stack((mono, mono)))

        sr = 22050
        # Natural muted cabin road-roll + gentle filtered 4-cyl pulse (no weird sci-fi sine drone!)
        t_eng = np.linspace(0.0, 1.0, sr, endpoint=False)
        rng_a = np.random.default_rng(7)
        noise_raw = rng_a.standard_normal(sr)
        # Moving-average low-pass filter for warm asphalt/tire roll
        kernel = np.ones(48) / 48.0
        road_roll = np.convolve(noise_raw, kernel, mode="same")
        road_roll = road_roll / max(1e-6, np.max(np.abs(road_roll)))
        pulse = np.tanh(1.8 * np.sin(2.0 * np.pi * 42.0 * t_eng)) * 0.18
        w_eng = road_roll * 0.55 + pulse
        # Crossfade loop edges so playback is completely seamless
        fade = 1000
        ramp = np.linspace(0.0, 1.0, fade)
        w_eng[:fade] = w_eng[:fade] * ramp + w_eng[-fade:] * (1.0 - ramp)
        mono_eng = (w_eng * 0.085 * 32767.0).astype(np.int16)
        snd["engine"] = pygame.sndarray.make_sound(np.column_stack((mono_eng, mono_eng)))

        # Subtle filtered brake-pad friction hiss
        t_bp = np.linspace(0.0, 0.22, int(sr * 0.22), endpoint=False)
        n_bp = rng_a.standard_normal(len(t_bp))
        n_bp = np.convolve(n_bp, np.ones(18) / 18.0, mode="same")
        n_bp = n_bp / max(1e-6, np.max(np.abs(n_bp)))
        env_bp = np.sin(np.pi * t_bp / 0.22) ** 1.5
        mono_bp = (n_bp * env_bp * 0.10 * 32767.0).astype(np.int16)
        snd["pedal_brk"] = pygame.sndarray.make_sound(np.column_stack((mono_bp, mono_bp)))

        snd["brake"] = make_tone((1080, 880), dur_s=0.11, vol=0.28)
        snd["caution"] = make_tone((660,), dur_s=0.13, vol=0.16)
        snd["arrive"] = make_tone((523, 659, 784), dur_s=0.16, vol=0.24)
        snd["fuel"] = make_tone((440, 392), dur_s=0.14, vol=0.18)
        snd["refuel"] = make_tone((587, 880), dur_s=0.09, vol=0.20)
        snd["park"] = make_tone((940,), dur_s=0.06, vol=0.16)
        eng_chan[0] = pygame.mixer.Channel(0)
        eng_chan[0].set_volume(0.0)
        eng_chan[0].play(snd["engine"], loops=-1)
    except Exception:
        sound_enabled[0] = False

    # UDP Telemetry Sender to ROS 2 Broker (:9100) + RX from MATLAB Closed-Loop (:9002)
    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    rx.bind(("0.0.0.0", int(cfg["rx_port"])))
    rx.setblocking(False)
    ros_addr = (cfg["ros_host"], int(cfg["tx_port"]))
    cmd_buf = collections.deque()
    last_matlab_rx = 0.0

    # Send initial handshake ping to ROS 2 Broker so MATLAB CONNECTED banner prints!
    try:
        tx.sendto(json.dumps({
            "topic": "/ros2/ping", "ping": True,
            "source": "CARLA 0.9.15 Live HUD (Town10HD_Opt)"
        }).encode("utf-8"), ros_addr)
    except Exception:
        pass

    # Connect to CARLA Server
    client = carla.Client("127.0.0.1", 2000)
    client.set_timeout(30.0)
    cur_world = client.get_world()
    cur_name = cur_world.get_map().name.split("/")[-1]
    world = client.load_world(cfg["town"]) if (cfg["town"] and cfg["town"] != cur_name) else cur_world
    world.set_weather(getattr(carla.WeatherParameters, cfg["weather"], carla.WeatherParameters.ClearNoon))
    cmap = world.get_map()
    bp_lib = world.get_blueprint_library()

    # Clean up any leftover vehicles/walkers/sensors from previous runs (NO ghost pileups!)
    for old_a in list(world.get_actors().filter("controller.ai.walker")) + \
                 list(world.get_actors().filter("sensor.*")) + \
                 list(world.get_actors().filter("walker.pedestrian.*")) + \
                 list(world.get_actors().filter("vehicle.*")):
        try:
            old_a.destroy()
        except Exception:
            pass
    world.wait_for_tick()

    # Speed up Town10HD_Opt traffic light cycles so cars NEVER deadlock on a stuck red light!
    for tl in world.get_actors().filter("traffic.traffic_light"):
        try:
            tl.set_red_time(4.0)
            tl.set_yellow_time(1.5)
            tl.set_green_time(12.0)
            tl.set_state(carla.TrafficLightState.Green)
        except Exception:
            pass

    # Spawn Custom-Configured Ego Vehicle (selectable blueprint & RGB livery color!)
    veh_bp_name = cfg.get("vehicle") or "vehicle.tesla.model3"
    matches = bp_lib.filter(veh_bp_name)
    ego_bp = matches[0] if matches else bp_lib.filter("vehicle.tesla.model3")[0]
    if ego_bp.has_attribute("color") and cfg.get("color"):
        ego_bp.set_attribute("color", cfg["color"])
    if ego_bp.has_attribute("role_name"):
        ego_bp.set_attribute("role_name", "hero")
    spawn_points = cmap.get_spawn_points()
    ego = None
    # Prefer outer right-hand lane spawn points (e.g. spawn_points[1], lane=-2) away from double-yellow line!
    for sp in list(spawn_points[1:25]) + list(spawn_points[:1]):
        ego = world.try_spawn_actor(ego_bp, sp)
        if ego is not None:
            break
    if ego is None:
        raise RuntimeError("Tidak ada spawn point kosong untuk Ego Vehicle")

    # Preset A -> B Destinations: dynamically picked FAR (>= 110 m) from Ego spawn for real long cross-city drives!
    ego_loc0 = ego.get_location()
    far_sps = sorted(
        spawn_points,
        key=lambda sp: math.hypot(sp.location.x - ego_loc0.x, sp.location.y - ego_loc0.y),
        reverse=True,
    )
    far_picked = []
    for sp_f in far_sps:
        if all(math.hypot(sp_f.location.x - q.x, sp_f.location.y - q.y) > 45.0 for q in far_picked):
            far_picked.append(sp_f.location)
        if len(far_picked) >= 4:
            break
    while len(far_picked) < 4:
        far_picked.append(far_sps[min(len(far_picked) * 10, len(far_sps) - 1)].location)
    dest_presets = [
        ("Downtown Plaza", far_picked[0]),
        ("Harbor Boulevard", far_picked[1]),
        ("City Intersection", far_picked[2]),
        ("Museum Loop", far_picked[3]),
    ]
    dest_idx = [0]

    # Let CARLA Traffic Manager handle smooth, spaced-out road traffic (no gridlock!)
    tm = client.get_trafficmanager(8000)
    tm.set_global_distance_to_leading_vehicle(2.5)
    tm.global_percentage_speed_difference(-15.0)
    actors = [ego]
    for sp in spawn_points[5::8][:12]:
        vbp = random.choice(bp_lib.filter("vehicle.*"))
        if vbp.has_attribute("number_of_wheels") and int(vbp.get_attribute("number_of_wheels")) < 4:
            continue
        npc = world.try_spawn_actor(vbp, sp)
        if npc:
            npc.set_autopilot(True, 8000)
            tm.vehicle_percentage_speed_difference(npc, random.uniform(-25.0, -5.0))
            tm.auto_lane_change(npc, True)
            actors.append(npc)

    # Spawn 45 AI Pedestrians ("orang-orang") along sidewalks & crosswalks!
    walker_bps = bp_lib.filter("walker.pedestrian.*")
    walker_ctrl_bp = bp_lib.find("controller.ai.walker")
    walker_actors = []
    walker_ctrls = []
    for _ in range(45):
        loc = world.get_random_location_from_navigation()
        if loc is None:
            continue
        wbp = random.choice(walker_bps)
        if wbp.has_attribute("is_invincible"):
            wbp.set_attribute("is_invincible", "false")
        w = world.try_spawn_actor(wbp, carla.Transform(loc))
        if w is None:
            continue
        wc = world.try_spawn_actor(walker_ctrl_bp, carla.Transform(), w)
        if wc is None:
            w.destroy()
            continue
        walker_actors.append(w)
        walker_ctrls.append(wc)
        actors.extend([w, wc])
    world.wait_for_tick()
    for wc in walker_ctrls:
        try:
            wc.start()
            dst = world.get_random_location_from_navigation()
            if dst:
                wc.go_to_location(dst)
            wc.set_max_speed(1.2 + random.random() * 0.8)
        except Exception:
            pass

    # Shared sensor buffers
    latest_main = [None]
    latest_comvis = [None]
    latest_rear = [None]
    latest_lidar = [None]
    lidar_ring = collections.deque(maxlen=8)  # Stack 8 sweeps = FULL 360° dense rainbow LiDAR!

    def make_cam(w, h, fov, tf):
        cbp = bp_lib.find("sensor.camera.rgb")
        cbp.set_attribute("image_size_x", str(w))
        cbp.set_attribute("image_size_y", str(h))
        cbp.set_attribute("fov", str(fov))
        cbp.set_attribute("enable_postprocess_effects", "true")
        cbp.set_attribute("gamma", "2.2")
        if cbp.has_attribute("bloom_intensity"):
            cbp.set_attribute("bloom_intensity", "0.0")
        if cbp.has_attribute("lens_flare_intensity"):
            cbp.set_attribute("lens_flare_intensity", "0.0")
        if cbp.has_attribute("fstop"):
            cbp.set_attribute("fstop", "2.8")
        if cbp.has_attribute("exposure_compensation"):
            cbp.set_attribute("exposure_compensation", "0.0")
        return world.spawn_actor(cbp, tf, attach_to=ego)

    # Pre-sample Town10HD_Opt road network using every waypoint step so Google-Maps roads have zero gaps!
    road_wps = cmap.generate_waypoints(2.5)
    road_pts_world = [(w.transform.location.x, w.transform.location.y) for w in road_wps]
    road_segs_world = []
    for w in road_wps:
        nx = w.next(3.0)
        if nx:
            l0, l1 = w.transform.location, nx[0].transform.location
            road_segs_world.append(((l0.x, l0.y), (l1.x, l1.y)))
    if road_pts_world:
        xs_r = [p[0] for p in road_pts_world]
        ys_r = [p[1] for p in road_pts_world]
        r_min_x, r_max_x = min(xs_r) - 18.0, max(xs_r) + 18.0
        r_min_y, r_max_y = min(ys_r) - 18.0, max(ys_r) + 18.0
    else:
        r_min_x, r_max_x, r_min_y, r_max_y = -120.0, 120.0, -120.0, 120.0
    full_map_open = [False]
    custom_dest = [None]  # ("Pin Map", carla.Location) when user clicks inside [M] Full Map

    # Switchable FPP (clean windshield driver view!) / TPP main camera
    start_fpp = bool(cfg.get("tour"))
    cam_mode = ["FPP" if start_fpp else "TPP"]
    tf_tpp = carla.Transform(carla.Location(x=-7.0, z=2.9), carla.Rotation(pitch=-12))
    tf_fpp = carla.Transform(carla.Location(x=0.06, y=-0.36, z=1.22), carla.Rotation(pitch=-6))
    CV_W, CV_H, CV_FOV = 320, 180, 75
    RW, RH, R_FOV = 220, 124, 95
    cam_main = make_cam(W, H, 96, tf_fpp if start_fpp else tf_tpp)
    cam_comvis = make_cam(CV_W, CV_H, CV_FOV, carla.Transform(carla.Location(x=1.6, z=1.45), carla.Rotation(pitch=-2)))
    cam_rear = make_cam(RW, RH, R_FOV, carla.Transform(carla.Location(x=-2.1, z=1.35), carla.Rotation(pitch=-10, yaw=180)))

    # High-Density 3D Multi-Channel LiDAR (Vivid Rainbow Point Cloud)
    lbp = bp_lib.find("sensor.lidar.ray_cast")
    lbp.set_attribute("channels", "32")
    lbp.set_attribute("range", "60")
    lbp.set_attribute("points_per_second", "140000")
    lbp.set_attribute("rotation_frequency", "20")
    lbp.set_attribute("upper_fov", "10.0")
    lbp.set_attribute("lower_fov", "-28.0")
    lidar = world.spawn_actor(lbp, carla.Transform(carla.Location(x=0.0, z=2.15)), attach_to=ego)
    actors.extend([cam_main, cam_comvis, cam_rear, lidar])

    def to_surface(image):
        arr = np.frombuffer(image.raw_data, dtype=np.uint8).reshape((image.height, image.width, 4))[:, :, :3][:, :, ::-1]
        return pygame.surfarray.make_surface(arr.swapaxes(0, 1))

    cam_main.listen(lambda img: latest_main.__setitem__(0, to_surface(img)))
    cam_comvis.listen(lambda img: latest_comvis.__setitem__(0, to_surface(img)))
    cam_rear.listen(lambda img: latest_rear.__setitem__(0, to_surface(img)))

    def on_lidar(pc):
        pts = np.frombuffer(pc.raw_data, dtype=np.float32).reshape((-1, 4)).copy()
        lidar_ring.append(pts)
        latest_lidar[0] = np.concatenate(list(lidar_ring), axis=0) if lidar_ring else pts

    lidar.listen(on_lidar)

    ctrl = PaperController(mode=cfg["mode"], v_ref=cfg["speed"], k_stanley=1.65)
    ai_shield = PredictiveAISafetyShield(latency_ms=cfg["latency_ms"])
    lat_s = cfg["latency_ms"] / 1000.0
    noise_std = cfg["noise_m"]
    running = True
    seq = 0
    trail = collections.deque(maxlen=250)

    # Pre-build crisp LiDAR background with range rings
    lidar_rect = pygame.Rect(14, 14, 300, 220)
    lidar_bg = pygame.Surface((lidar_rect.w, lidar_rect.h))
    lidar_bg.fill((6, 9, 14))
    lcx, lcy = lidar_rect.w // 2, lidar_rect.h // 2 + 26
    for rr in (10, 20, 30, 40):
        pygame.draw.circle(lidar_bg, (28, 38, 52), (lcx, lcy), int(rr * 3.1), 1)
    pygame.draw.line(lidar_bg, (28, 38, 52), (0, lcy), (lidar_rect.w, lcy), 1)
    pygame.draw.line(lidar_bg, (28, 38, 52), (lcx, 0), (lcx, lidar_rect.h), 1)

    # Clickable destination menu pills (top-center, right beside LiDAR & Map!)
    dest_btns = []
    btn_labels = ["1:Plaza", "2:Harbor", "3:Intersec", "4:Museum", "M:Map"]
    bx0 = 326
    for i, bl in enumerate(btn_labels):
        dest_btns.append((i, bl, pygame.Rect(bx0 + i * 86, 14, 82, 28)))

    fmap_rect = pygame.Rect(240, 70, 800, 560)
    fmap_close_rect = pygame.Rect(fmap_rect.right - 42, fmap_rect.y + 9, 28, 26)
    user_map_override = [False]
    route_path = []  # [(wx, wy), ...] planned by A* from Ego A -> Destination B
    route_dirty = [True]
    route_idx = [0]
    arrived = [False]
    last_replan = [0.0]
    last_steer_applied = [0.0]
    stuck_since = [None]
    red_since = [None]
    # Real-time fuel tank & predictive range state (press [F] to refuel!)
    FUEL_CAP_L = 55.0
    fuel_l = [42.5]
    fuel_rate_ema = [7.4]  # smoothed L/100km
    last_loop_t = [time.time()]
    reverse_mode = [False]  # [B] Backup / Reverse with rear ComVis + auto-stop guard
    arrived_at_t = [None]

    # Optional automatic MP4 recorder (uses ffmpeg stdin pipe)
    rec_proc = None
    rec_path = cfg.get("record_mp4") or ""
    rec_dur = float(cfg.get("duration_sec") or 0.0)
    tour_mode = bool(cfg.get("tour"))
    demo_reverse = bool(cfg.get("demo_reverse"))
    t_session_start = time.time()
    ffmpeg_bin = r"C:\msys64\ucrt64\bin\ffmpeg.exe"
    if rec_path:
        import subprocess
        os.makedirs(os.path.dirname(os.path.abspath(rec_path)), exist_ok=True)
        rec_proc = subprocess.Popen([
            ffmpeg_bin, "-y",
            "-f", "rawvideo", "-vcodec", "rawvideo",
            "-s", f"{W}x{H}", "-pix_fmt", "rgb24", "-r", "20",
            "-i", "-",
            "-c:v", "libx264", "-pix_fmt", "yuv420p", "-preset", "veryfast", "-crf", "24",
            "-movflags", "+faststart", rec_path,
        ], stdin=subprocess.PIPE, stderr=subprocess.DEVNULL)
        print(f"[RECORD] Merekam ke {rec_path} (durasi {rec_dur:.0f}s, tour={tour_mode})", flush=True)

    def world_to_fmap(wx, wy):
        u = (wx - r_min_x) / max(1.0, r_max_x - r_min_x)
        v = (wy - r_min_y) / max(1.0, r_max_y - r_min_y)
        return int(fmap_rect.x + 28 + u * (fmap_rect.w - 56)), int(fmap_rect.y + 42 + v * (fmap_rect.h - 70))

    def fmap_to_world(mx, my):
        u = max(0.0, min(1.0, (mx - (fmap_rect.x + 28)) / float(fmap_rect.w - 56)))
        v = max(0.0, min(1.0, (my - (fmap_rect.y + 42)) / float(fmap_rect.h - 70)))
        return r_min_x + u * (r_max_x - r_min_x), r_min_y + v * (r_max_y - r_min_y)

    try:
        while running:
            now = time.time()
            elapsed_s = now - t_session_start
            if rec_dur > 0 and elapsed_s >= rec_dur:
                running = False
                break
            # Dedicated 45s showcase: TPP forward -> FPP Dual LCD -> TPP Reverse -> FPP Reverse!
            if demo_reverse:
                if elapsed_s < 14.0:
                    reverse_mode[0] = False
                    if cam_mode[0] != "TPP":
                        cam_mode[0] = "TPP"; cam_main.set_transform(tf_tpp)
                elif elapsed_s < 24.0:
                    reverse_mode[0] = False
                    if cam_mode[0] != "FPP":
                        cam_mode[0] = "FPP"; cam_main.set_transform(tf_fpp)
                elif elapsed_s < 37.0:
                    reverse_mode[0] = True
                    if cam_mode[0] != "TPP":
                        cam_mode[0] = "TPP"; cam_main.set_transform(tf_tpp)
                else:
                    reverse_mode[0] = True
                    if cam_mode[0] != "FPP":
                        cam_mode[0] = "FPP"; cam_main.set_transform(tf_fpp)
            # Optional scripted 5-min demo tour (only when recording MP4 & user has not overridden map manually!)
            if tour_mode and not user_map_override[0]:
                if elapsed_s < 8.0:
                    full_map_open[0] = True
                elif elapsed_s < 10.0:
                    full_map_open[0] = False
                elif 75.0 <= elapsed_s < 105.0 and cam_mode[0] != "FPP":
                    cam_mode[0] = "FPP"
                    cam_main.set_transform(tf_fpp)
                elif 105.0 <= elapsed_s < 107.0 and cam_mode[0] != "TPP":
                    cam_mode[0] = "TPP"
                    cam_main.set_transform(tf_tpp)
                elif 107.0 <= elapsed_s < 115.0:
                    if dest_idx[0] != 1:
                        dest_idx[0] = 1
                        route_dirty[0] = True
                        arrived[0] = False
                    full_map_open[0] = True
                elif 115.0 <= elapsed_s < 117.0:
                    full_map_open[0] = False
                elif 205.0 <= elapsed_s < 235.0 and cam_mode[0] != "FPP":
                    cam_mode[0] = "FPP"
                    cam_main.set_transform(tf_fpp)
                elif 235.0 <= elapsed_s < 237.0 and cam_mode[0] != "TPP":
                    cam_mode[0] = "TPP"
                    cam_main.set_transform(tf_tpp)
                elif 237.0 <= elapsed_s < 245.0:
                    if dest_idx[0] != 3:
                        dest_idx[0] = 3
                        route_dirty[0] = True
                        arrived[0] = False
                    full_map_open[0] = True
                elif 245.0 <= elapsed_s < 247.0:
                    full_map_open[0] = False

            for ev in pygame.event.get():
                if ev.type == pygame.QUIT:
                    running = False
                elif ev.type == pygame.MOUSEBUTTONDOWN and ev.button == 1:
                    if full_map_open[0]:
                        if fmap_close_rect.collidepoint(ev.pos) or not fmap_rect.collidepoint(ev.pos):
                            # Close button [X] OR clicking outside modal closes the map cleanly!
                            full_map_open[0] = False
                            user_map_override[0] = True
                        else:
                            wx_c, wy_c = fmap_to_world(ev.pos[0], ev.pos[1])
                            snapped = cmap.get_waypoint(carla.Location(x=wx_c, y=wy_c, z=0.5), project_to_road=True, lane_type=carla.LaneType.Driving)
                            dst_loc = snapped.transform.location if snapped else carla.Location(x=wx_c, y=wy_c, z=0.5)
                            custom_dest[0] = ("Custom Pin", dst_loc)
                            route_dirty[0] = True
                            arrived[0] = False
                            full_map_open[0] = False
                            user_map_override[0] = True
                    else:
                        for i, _bl, rect in dest_btns:
                            if rect.collidepoint(ev.pos):
                                if i == 4:
                                    full_map_open[0] = not full_map_open[0]
                                    user_map_override[0] = True
                                else:
                                    custom_dest[0] = None
                                    dest_idx[0] = i
                                    route_dirty[0] = True
                                    arrived[0] = False
                elif ev.type == pygame.KEYDOWN:
                    if ev.key == pygame.K_ESCAPE:
                        if full_map_open[0]:
                            full_map_open[0] = False
                            user_map_override[0] = True
                        else:
                            running = False
                    elif ev.key == pygame.K_m:
                        full_map_open[0] = not full_map_open[0]
                        user_map_override[0] = True
                    elif ev.key == pygame.K_v:
                        cam_mode[0] = "FPP" if cam_mode[0] == "TPP" else "TPP"
                        cam_main.set_transform(tf_fpp if cam_mode[0] == "FPP" else tf_tpp)
                    elif ev.key in (pygame.K_1, pygame.K_2, pygame.K_3, pygame.K_4):
                        custom_dest[0] = None
                        dest_idx[0] = ev.key - pygame.K_1
                        route_dirty[0] = True
                        arrived[0] = False
                    elif ev.key == pygame.K_r:
                        custom_dest[0] = None
                        dest_idx[0] = (dest_idx[0] + 1) % len(dest_presets)
                        route_dirty[0] = True
                        arrived[0] = False
                    elif ev.key == pygame.K_f:
                        fuel_l[0] = FUEL_CAP_L  # Instant refuel!
                        if sound_enabled[0] and snd["refuel"] is not None:
                            snd["refuel"].play()
                    elif ev.key == pygame.K_s:
                        sound_enabled[0] = not sound_enabled[0]
                    elif ev.key == pygame.K_b:
                        reverse_mode[0] = not reverse_mode[0]  # Toggle smart reverse parking mode

            etf = ego.get_transform()
            ex, ey, ez = etf.location.x, etf.location.y, etf.location.z
            yaw_rad = math.radians(etf.rotation.yaw)
            vel = ego.get_velocity()
            speed = math.hypot(vel.x, vel.y)
            c, s = math.cos(-yaw_rad), math.sin(-yaw_rad)
            trail.append((ex, ey))

            # Active destination & A* road-route planning toward B!
            dest_name, dest_loc = custom_dest[0] if custom_dest[0] is not None else dest_presets[dest_idx[0]]
            dest_dist = math.hypot(dest_loc.x - ex, dest_loc.y - ey)
            if route_dirty[0] or (not arrived[0] and not route_path and now - last_replan[0] > 3.0):
                route_path[:] = plan_route_waypoints(cmap, carla, etf.location, dest_loc)
                route_idx[0] = 0
                route_dirty[0] = False
                last_replan[0] = now

            # Only declare arrived once close to B AND NOT parked inside a traffic junction!
            wp_now_j = cmap.get_waypoint(etf.location, project_to_road=True, lane_type=carla.LaneType.Driving)
            in_junction = bool(wp_now_j is not None and wp_now_j.is_junction)
            if dest_dist < 5.0 and not in_junction:
                arrived[0] = True

            # Advance along planned A* route waypoints so Ego turns toward B at intersections!
            wp = cmap.get_waypoint(etf.location, project_to_road=True, lane_type=carla.LaneType.Driving)
            target_pt = None
            if route_path and not arrived[0]:
                while route_idx[0] < len(route_path) - 1:
                    rx_p, ry_p = route_path[route_idx[0]]
                    if math.hypot(rx_p - ex, ry_p - ey) < 6.0:
                        route_idx[0] += 1
                    else:
                        break
                # Look ~8-10 m ahead along the route
                look_i = min(len(route_path) - 1, route_idx[0] + 1)
                target_pt = route_path[look_i]
                # Re-plan if Ego drifted > 14 m off the planned route
                if math.hypot(route_path[route_idx[0]][0] - ex, route_path[route_idx[0]][1] - ey) > 14.0 and (now - last_replan[0] > 2.5):
                    route_dirty[0] = True
            elif wp is not None:
                ahead_wps = wp.next(9.0)
                if ahead_wps:
                    tw0 = ahead_wps[0].transform.location
                    target_pt = (tw0.x, tw0.y)

            heading_err = 0.0
            cross_track_err = 0.0
            can_left = False
            can_right = False
            left_solid = False
            right_solid = False
            if wp is not None:
                lw = wp.get_left_lane()
                rw = wp.get_right_lane()
                lmk_type = str(wp.left_lane_marking.type) if wp.left_lane_marking else ""
                rmk_type = str(wp.right_lane_marking.type) if wp.right_lane_marking else ""
                left_solid = lmk_type in ("Solid", "SolidSolid")
                right_solid = rmk_type in ("Solid", "SolidSolid")
                # NEVER allow left lane change across Solid / SolidSolid (double-yellow) line!
                can_left = (lw is not None and lw.lane_type == carla.LaneType.Driving
                            and (lw.lane_id * wp.lane_id > 0)
                            and not left_solid)
                can_right = (rw is not None and rw.lane_type == carla.LaneType.Driving
                             and (rw.lane_id * wp.lane_id > 0)
                             and not right_solid)
            if target_pt is not None:
                dx_w, dy_w = target_pt[0] - ex, target_pt[1] - ey
                target_yaw = math.atan2(dy_w, dx_w)
                heading_err = wrap_angle(target_yaw - yaw_rad)
                # Compute TRUE signed lateral error relative to the planned A* route point (and clamp away from yellow line!)
                rv = etf.get_right_vector()
                if wp is not None and abs(wrap_angle(math.radians(wp.transform.rotation.yaw) - yaw_rad)) < 1.2:
                    wl = wp.transform.location
                    cross_track_err = (wl.x - ex) * rv.x + (wl.y - ey) * rv.y
                    # Anti-double-yellow bias: keep car safely centered/right of any Solid/SolidSolid left marking
                    if str(wp.left_lane_marking.type) in ("Solid", "SolidSolid"):
                        cross_track_err += 0.38
                else:
                    cross_track_err = dx_w * rv.x + dy_w * rv.y

            # Mandatory Direction-of-Travel Safety Envelope (swept curved path + stopping distance!)
            d_safe_m = max(5.5, 2.5 + speed * 0.8 + (speed * speed) / (2.0 * 6.5))
            wrong_way = abs(heading_err) > 1.35  # > ~77 deg mismatch vs planned travel direction
            curv_arc = math.tan(max(-0.45, min(0.45, last_steer_applied[0]))) / 2.85
            lidar_front_block = False
            lidar_arc_hits = 0
            lidar_rear_block = False
            lidar_rear_dist_m = 99.0
            if latest_lidar[0] is not None and len(latest_lidar[0]) > 0:
                lp = latest_lidar[0]
                in_x = (lp[:, 0] > 1.2) & (lp[:, 0] < d_safe_m)
                y_arc = 0.5 * curv_arc * (lp[:, 0] ** 2)
                front_hits = in_x & (np.abs(lp[:, 1] - y_arc) < 1.25) & (lp[:, 2] > -1.3) & (lp[:, 2] < 1.1)
                lidar_arc_hits = int(np.sum(front_hits))
                if lidar_arc_hits >= 12:
                    lidar_front_block = True
                # Real 3D Rear LiDAR check: start at x < -2.65m (PAST Ego's own trunk/bumper!) & z > -1.15m (ignore asphalt!)
                rear_hits = (lp[:, 0] < -2.65) & (lp[:, 0] > -7.0) & (np.abs(lp[:, 1]) < 1.20) & (lp[:, 2] > -1.15) & (lp[:, 2] < 1.1)
                n_rear = int(np.sum(rear_hits))
                if n_rear >= 10:
                    lidar_rear_dist_m = float(np.min(np.abs(lp[rear_hits, 0])))
                    if lidar_rear_dist_m < 4.2:
                        lidar_rear_block = True

            # Gather nearby vehicles AND pedestrians
            obstacles = []
            pedestrians = []
            for v in world.get_actors().filter("vehicle.*"):
                if v.id == ego.id:
                    continue
                vl = v.get_location()
                dx, dy = vl.x - ex, vl.y - ey
                d = math.hypot(dx, dy)
                if d <= 52.0:
                    rx_l = dx * c - dy * s + (random.gauss(0.0, noise_std) if noise_std > 0 else 0.0)
                    ry_l = dx * s + dy * c + (random.gauss(0.0, noise_std) if noise_std > 0 else 0.0)
                    obstacles.append({
                        "id": str(v.id), "kind": "CAR", "wx": vl.x, "wy": vl.y, "wz": vl.z + 0.9,
                        "rel_x": rx_l, "rel_y": ry_l, "dist": d,
                    })

            for w in world.get_actors().filter("walker.pedestrian.*"):
                wl = w.get_location()
                dx, dy = wl.x - ex, wl.y - ey
                d = math.hypot(dx, dy)
                if d <= 45.0:
                    rx_l = dx * c - dy * s
                    ry_l = dx * s + dy * c
                    pedestrians.append({
                        "id": str(w.id), "kind": "PERSON", "wx": wl.x, "wy": wl.y, "wz": wl.z + 0.9,
                        "rel_x": rx_l, "rel_y": ry_l, "dist": d,
                    })

            all_obs = obstacles + pedestrians
            red_light = ego.is_at_traffic_light() and ego.get_traffic_light_state() == carla.TrafficLightState.Red
            # Auto-release stuck CARLA red lights after 6s so demo keeps flowing cleanly
            if red_light and speed < 0.5:
                if red_since[0] is None:
                    red_since[0] = now
                elif now - red_since[0] > 6.0:
                    try:
                        tl_cur = ego.get_traffic_light()
                        if tl_cur is not None:
                            tl_cur.set_state(carla.TrafficLightState.Green)
                    except Exception:
                        pass
                    red_light = False
                    red_since[0] = None
            else:
                red_since[0] = None

            # TRUE Autonomous Curbside Parking: merge into RIGHTMOST driving lane & tuck beside curb (never inside junction!)
            curb_pocket_blocked = any(
                -1.5 <= o["rel_x"] <= 12.0 and 1.1 <= o["rel_y"] <= 4.5 for o in all_obs
            )
            parking_curb = (not arrived[0]) and (not reverse_mode[0]) and (dest_dist < 32.0) and (not red_light)
            rightmost_wp = wp
            has_right_lane_to_merge = False
            if wp is not None and parking_curb:
                # Walk to the rightmost same-direction driving lane
                cur_r = wp
                for _ in range(3):
                    nxt_r = cur_r.get_right_lane()
                    if nxt_r is not None and nxt_r.lane_type == carla.LaneType.Driving and (nxt_r.lane_id * cur_r.lane_id > 0):
                        cur_r = nxt_r
                    else:
                        break
                rightmost_wp = cur_r
                has_right_lane_to_merge = (rightmost_wp.lane_id != wp.lane_id)
                if not curb_pocket_blocked:
                    rv_p = etf.get_right_vector()
                    rl = rightmost_wp.transform.location
                    # Exact signed lateral distance to rightmost lane center + tuck into road shoulder (bahu jalan!)
                    lat_to_rightmost = (rl.x - ex) * rv_p.x + (rl.y - ey) * rv_p.y
                    curb_tuck = max(1.25, min(2.05, rightmost_wp.lane_width * 0.5 + 0.25))
                    cross_track_err = lat_to_rightmost + curb_tuck
                else:
                    cross_track_err = cross_track_err * 0.5

            # Compute Paper-Grounded Waypoint Stanley + Safe RL/CBF + Predictive Causal AI Safety Shield (PC-Shield)
            cmd = ctrl.compute(
                speed, heading_err, cross_track_err, all_obs,
                red_light=(red_light or arrived[0]),
                can_overtake_left=can_left,
                can_overtake_right=can_right,
                lidar_front_block=lidar_front_block,
                last_steer=last_steer_applied[0],
                d_safe_m=d_safe_m,
                wrong_way=wrong_way,
            )
            if not arrived[0]:
                cmd = ai_shield.evaluate(
                    speed, cmd, all_obs,
                    red_light=red_light,
                    can_left=can_left, can_right=can_right,
                    left_solid=left_solid, right_solid=right_solid,
                    lidar_front_block=lidar_front_block,
                    wrong_way=wrong_way,
                    latency_ms=cfg["latency_ms"],
                )
                # Prevent HOLD_CURB_EDGE AI_PRE_SLOW from stalling the car mid-park!
                if parking_curb and cmd.get("ai_cause") == "HOLD_CURB_EDGE" and not red_light and not lidar_front_block:
                    cmd["brake"] = 0.0
                    cmd["throttle"] = 0.34 if speed < 2.8 else 0.12
                    cmd["ai_risk"] = 18.0
                    cmd["ai_cause"] = "PARKING_CURB_ALIGN"
            if arrived[0]:
                if arrived_at_t[0] is None:
                    arrived_at_t[0] = now
                elif tour_mode and (now - arrived_at_t[0] > 4.0):
                    # Auto-advance to next destination during tour recordings so car never sits parked!
                    custom_dest[0] = None
                    dest_idx[0] = (dest_idx[0] + 1) % len(dest_presets)
                    route_dirty[0] = True
                    arrived[0] = False
                    arrived_at_t[0] = None
                cmd["state"] = "PARK_HOLD" if curb_pocket_blocked else "PARKED_CURB"
                cmd["steer"] = 0.0  # Straighten wheels neatly when parked!
                cmd["ai_risk"] = 0.0
                cmd["ai_cause"] = "CURB_OCCUPIED" if curb_pocket_blocked else "PARKED_AT_CURB_B"
                cmd["ai_maneuver"] = "PARK"
                cmd["ai_d_safe"] = round(d_safe_m, 2)
                if not arrived_played[0]:
                    arrived_played[0] = True
                    if sound_enabled[0] and snd["arrive"] is not None:
                        snd["arrive"].play()
            else:
                arrived_played[0] = False
                arrived_at_t[0] = None
                if red_light and speed < 0.8 and cmd["state"] == "BRAKE":
                    cmd["state"] = "RED_LIGHT"
                elif parking_curb and cmd["brake"] < 0.7:
                    if in_junction:
                        cmd["state"] = "EXIT_JUNC"
                        cmd["throttle"] = min(cmd["throttle"], 0.30)
                    elif has_right_lane_to_merge and not curb_pocket_blocked:
                        cmd["state"] = "MERGE_CURB"
                        cmd["throttle"] = min(cmd["throttle"], 0.28)
                    else:
                        cmd["state"] = "WAIT_SLOT" if curb_pocket_blocked else "PARKING_CURB"
                        cmd["throttle"] = min(cmd["throttle"], 0.22)
            if reverse_mode[0]:
                # Smart AI Reverse: straight, steady backup using Rear ComVis + filtered 3D Rear LiDAR!
                r_obj_blk = any(math.hypot(o["rel_x"], o["rel_y"]) < 3.6 for o in all_obs if o["rel_x"] < -1.5 and abs(o["rel_y"]) < 2.8)
                r_blk = r_obj_blk or lidar_rear_block
                cmd["state"] = "REV_STOP!" if r_blk else "REVERSE_AI"
                cmd["throttle"] = 0.0 if r_blk else (0.28 if speed < 3.0 else 0.0)
                cmd["brake"] = 0.9 if r_blk else 0.0
                # Gentle damped alignment only (never wobble/noyung while backing up!)
                cmd["steer"] = max(-0.10, min(0.10, -heading_err * 0.25))
                cmd["ai_cause"] = "REAR_LIDAR_STOP" if lidar_rear_block else ("REAR_OBJ_STOP" if r_obj_blk else "REVERSE_CAM_ON")
                cmd["ai_risk"] = 95.0 if r_blk else 10.0
            last_steer_applied[0] = float(cmd["steer"])

            # Compute nearest Rear / Front / Side proximity distances (fuses actors + 3D Rear LiDAR!)
            rear_cands = [math.hypot(o["rel_x"], o["rel_y"]) for o in all_obs if o["rel_x"] < -1.0 and abs(o["rel_y"]) < 3.6]
            if lidar_rear_dist_m < 50.0:
                rear_cands.append(lidar_rear_dist_m)
            front_cands = [math.hypot(o["rel_x"], o["rel_y"]) for o in all_obs if o["rel_x"] > 1.0 and abs(o["rel_y"]) < 3.2]
            rear_dist_m = min(rear_cands) if rear_cands else 99.0
            front_dist_m = min(front_cands) if front_cands else 99.0

            # Dynamic engine throttle hum + brake pedal sound + rear parking beep
            if eng_chan[0] is not None:
                if sound_enabled[0] and (speed > 0.25 or float(cmd.get("throttle", 0.0)) > 0.05):
                    eng_vol = min(0.85, 0.14 + float(cmd.get("throttle", 0.0)) * 0.50 + min(0.25, speed * 0.02))
                    eng_chan[0].set_volume(eng_vol)
                else:
                    eng_chan[0].set_volume(0.0)
            if sound_enabled[0] and not arrived[0]:
                if float(cmd.get("brake", 0.0)) > 0.35 and speed > 0.8 and (now - last_snd_t["pedal_brk"] > 1.1):
                    if snd["pedal_brk"] is not None:
                        snd["pedal_brk"].play()
                    last_snd_t["pedal_brk"] = now
                if rear_dist_m < 8.5:
                    park_cd = 0.28 if rear_dist_m < 4.0 else 0.72
                    if now - last_snd_t["park"] > park_cd:
                        if snd["park"] is not None:
                            snd["park"].play()
                        last_snd_t["park"] = now

            # Play non-intrusive cooldown-gated ADAS audio alerts
            if sound_enabled[0] and not arrived[0]:
                ai_r_s = float(cmd.get("ai_risk", 0.0))
                if (ai_r_s >= 72.0 or wrong_way or lidar_front_block) and (now - last_snd_t["brake"] > 1.8):
                    if snd["brake"] is not None:
                        snd["brake"].play()
                    last_snd_t["brake"] = now
                elif (42.0 <= ai_r_s < 72.0) and (now - last_snd_t["caution"] > 3.2):
                    if snd["caution"] is not None:
                        snd["caution"].play()
                    last_snd_t["caution"] = now
                if (fuel_l[0] / FUEL_CAP_L) < 0.15 and (now - last_snd_t["fuel"] > 10.0):
                    if snd["fuel"] is not None:
                        snd["fuel"].play()
                    last_snd_t["fuel"] = now

            # Dynamic stuck recovery: re-plan route if jammed (not red light / not arrived) > 4.5 s
            if not arrived[0] and not red_light and speed < 0.35:
                if stuck_since[0] is None:
                    stuck_since[0] = now
                elif (now - stuck_since[0] > 4.5) and (now - last_replan[0] > 4.5):
                    route_dirty[0] = True
                    stuck_since[0] = None
            else:
                stuck_since[0] = None

            # Destination already computed above; build ComVis detection list for ROS 2 -> MATLAB
            comvis_boxes = []
            cam_tf = cam_comvis.get_transform()
            for o in all_obs:
                if o["dist"] > 42.0:
                    continue
                proj = project_point_to_cam(o["wx"], o["wy"], o["wz"], cam_tf, CV_W, CV_H, CV_FOV)
                if proj is None:
                    continue
                u, v, depth = proj
                if 4 <= u <= CV_W - 4 and 4 <= v <= CV_H - 4:
                    comvis_boxes.append({
                        "kind": o["kind"], "u": round(u, 1), "v": round(v, 1), "dist": round(depth, 1),
                    })
            cv_cars = sum(1 for b in comvis_boxes if b["kind"] == "CAR")
            cv_pers = sum(1 for b in comvis_boxes if b["kind"] == "PERSON")

            # Publish LIVE CARLA + ComVis + Safety + Destination to ROS 2 Broker (:9100) -> MATLAB (:9105)
            # Update realistic fuel consumption & predictive range (L/100km & km remaining)
            dt_loop = max(0.01, min(0.2, now - last_loop_t[0]))
            last_loop_t[0] = now
            thr_cur = float(cmd.get("throttle", 0.0))
            burn_l_per_s = 0.00028 + thr_cur * 0.0028 + (speed * speed) * 0.000012
            fuel_l[0] = max(0.0, fuel_l[0] - burn_l_per_s * dt_loop)
            inst_l_100 = (burn_l_per_s / max(0.8, speed)) * 100000.0
            fuel_rate_ema[0] = 0.96 * fuel_rate_ema[0] + 0.04 * max(4.2, min(18.5, inst_l_100))
            fuel_pct = (fuel_l[0] / FUEL_CAP_L) * 100.0
            est_range_km = (fuel_l[0] / max(3.5, fuel_rate_ema[0])) * 100.0
            seq += 1
            if seq % 2 == 0:
                try:
                    tx.sendto(json.dumps({
                        "topic": "/ego/state",
                        "seq": seq,
                        "source": "CARLA_LIVE",
                        "payload": {
                            "ego": {"x": round(ex, 2), "y": round(ey, 2), "yaw": round(etf.rotation.yaw, 2), "speed": round(speed, 2)},
                            "heading_err": round(heading_err, 4),
                            "cross_track_err": round(cross_track_err, 4),
                            "red_light": bool(red_light),
                            "destination": {"name": dest_name, "x": round(dest_loc.x, 1), "y": round(dest_loc.y, 1), "dist_m": round(dest_dist, 1)},
                            "comvis": {"cars": cv_cars, "persons": cv_pers, "red_light": bool(red_light), "detections": comvis_boxes[:12]},
                            "safety": {
                                "lidar_front_block": bool(lidar_front_block),
                                "lidar_arc_hits": lidar_arc_hits,
                                "d_safe_m": round(d_safe_m, 2),
                                "wrong_way": bool(wrong_way),
                                "steer_arc_deg": round(math.degrees(last_steer_applied[0]), 2),
                                "shield": bool(cmd["shield"]),
                                "min_ttc": cmd["min_ttc"],
                                "can_left": bool(can_left),
                                "can_right": bool(can_right),
                                "ai_risk": cmd.get("ai_risk", 0.0),
                                "ai_cause": cmd.get("ai_cause", "CLEAR"),
                                "ai_maneuver": cmd.get("ai_maneuver", "CRUISE"),
                                "ai_d_safe": cmd.get("ai_d_safe", round(d_safe_m, 2)),
                                "lidar_rear_block": bool(lidar_rear_block),
                                "lidar_rear_dist_m": round(lidar_rear_dist_m, 2),
                                "reverse_mode": bool(reverse_mode[0]),
                            },
                            "obstacles": [{"id": o["id"], "y": round(o["wy"], 2), "rel_x": round(o["rel_x"], 2), "rel_y": round(o["rel_y"], 2), "kind": o["kind"]} for o in all_obs],
                        },
                    }).encode("utf-8"), ros_addr)
                except Exception:
                    pass

            # Read CLOSED-LOOP control commands coming back from MATLAB -> ROS 2 Broker (:9002)
            try:
                while True:
                    ext = json.loads(rx.recvfrom(4096)[0].decode("utf-8"))
                    if ext.get("source") == "MATLAB_CLOSED_LOOP":
                        cmd["steer"] = float(ext.get("steer_cmd", cmd["steer"]))
                        cmd["throttle"] = float(ext.get("throttle", cmd["throttle"]))
                        cmd["brake"] = float(ext.get("brake_cmd", cmd["brake"]))
                        cmd["state"] = str(ext.get("state", cmd["state"]))
                        cmd["shield"] = bool(ext.get("shield", cmd["shield"]))
                        cmd["min_ttc"] = float(ext.get("min_ttc", cmd["min_ttc"]))
                        last_matlab_rx = now
            except BlockingIOError:
                pass
            except Exception:
                pass
            matlab_active = (now - last_matlab_rx) < 1.5

            cmd_buf.append((now + lat_s, cmd))
            if cmd_buf and cmd_buf[0][0] <= now:
                act = cmd_buf.popleft()[1]
                ego.apply_control(carla.VehicleControl(
                    throttle=float(act["throttle"]),
                    steer=float(act["steer"]),
                    brake=float(act["brake"]),
                    reverse=bool(reverse_mode[0]),
                ))

            # ---------------- RENDER EXACT SKETCH HUD ----------------
            if latest_main[0] is not None:
                screen.blit(latest_main[0], (0, 0))
            else:
                screen.fill((18, 22, 28))

            # --- GLARE-FREE PROJECTED 3D AR AI SAFETY OVERLAY (zero UE4 bloom glare!) ---
            if not full_map_open[0]:
                try:
                    m_cam_tf = cam_main.get_transform()
                    ai_r_ar = float(cmd.get("ai_risk", 0.0))
                    if ai_r_ar >= 70.0 or lidar_front_block or wrong_way:
                        ar_rgb = (248, 81, 73)
                    elif ai_r_ar >= 35.0:
                        ar_rgb = (255, 190, 40)
                    else:
                        ar_rgb = (46, 213, 115)
                    fv_w = etf.get_forward_vector()
                    rv_w = etf.get_right_vector()
                    d_end_ar = max(6.0, min(26.0, float(cmd.get("ai_d_safe", d_safe_m))))
                    z_rd = ez + 0.12
                    l_2d, r_2d = [], []
                    # In FPP, start AR corridor at 6m so it projects onto the road ahead (NOT on top of the dashboard!)
                    start_ar = 6 if cam_mode[0] == "FPP" else 3
                    for step_x in range(start_ar, max(start_ar + 4, int(d_end_ar)) + 1, 2):
                        yc_a = 0.5 * curv_arc * (step_x ** 2)
                        cx_w = ex + fv_w.x * step_x + rv_w.x * yc_a
                        cy_w = ey + fv_w.y * step_x + rv_w.y * yc_a
                        pl = project_point_to_cam(cx_w - rv_w.x * 1.15, cy_w - rv_w.y * 1.15, z_rd, m_cam_tf, W, H, 96)
                        pr = project_point_to_cam(cx_w + rv_w.x * 1.15, cy_w + rv_w.y * 1.15, z_rd, m_cam_tf, W, H, 96)
                        if pl is not None and pr is not None:
                            l_2d.append((int(pl[0]), int(pl[1])))
                            r_2d.append((int(pr[0]), int(pr[1])))
                    if len(l_2d) >= 2:
                        ar_surf = pygame.Surface((W, H), pygame.SRCALPHA)
                        poly = l_2d + list(reversed(r_2d))
                        pygame.draw.polygon(ar_surf, (ar_rgb[0], ar_rgb[1], ar_rgb[2], 38), poly)
                        pygame.draw.lines(ar_surf, (ar_rgb[0], ar_rgb[1], ar_rgb[2], 210), False, l_2d, 2)
                        pygame.draw.lines(ar_surf, (ar_rgb[0], ar_rgb[1], ar_rgb[2], 210), False, r_2d, 2)
                        pygame.draw.line(ar_surf, (ar_rgb[0], ar_rgb[1], ar_rgb[2], 240), l_2d[-1], r_2d[-1], 3)
                        screen.blit(ar_surf, (0, 0))
                        gx_t = (l_2d[-1][0] + r_2d[-1][0]) // 2 - 62
                        gy_t = max(56, min(H - 220, l_2d[-1][1] - 20))
                        screen.blit(font_sm.render(f"d_safe {d_end_ar:.1f}m | RISK {ai_r_ar:.0f}", True, ar_rgb), (gx_t, gy_t))
                    # Ghost counterfactual evasion arc (crisp cyan line)
                    if can_right and not right_solid and ai_r_ar >= 35.0:
                        curv_g = math.tan(min(0.36, last_steer_applied[0] + 0.16)) / 2.85
                        g_pts = []
                        for step_x in range(3, 16, 2):
                            yg = 0.5 * curv_g * (step_x ** 2)
                            pg = project_point_to_cam(ex + fv_w.x * step_x + rv_w.x * yg,
                                                      ey + fv_w.y * step_x + rv_w.y * yg, z_rd, m_cam_tf, W, H, 96)
                            if pg is not None:
                                g_pts.append((int(pg[0]), int(pg[1])))
                        if len(g_pts) >= 2:
                            pygame.draw.lines(screen, (56, 189, 248), False, g_pts, 3)
                    # Crisp pedestrian uncertainty ground rings
                    for p_o in pedestrians[:6]:
                        if p_o["dist"] <= 28.0:
                            ring_2d = []
                            for a_r in (0.0, 0.785, 1.571, 2.356, 3.142, 3.927, 4.712, 5.498, 6.283):
                                pr_p = project_point_to_cam(p_o["wx"] + math.cos(a_r) * 1.25,
                                                            p_o["wy"] + math.sin(a_r) * 1.25,
                                                            p_o["wz"] - 0.85, m_cam_tf, W, H, 96)
                                if pr_p is not None:
                                    ring_2d.append((int(pr_p[0]), int(pr_p[1])))
                            if len(ring_2d) >= 4:
                                pygame.draw.lines(screen, (251, 191, 36), False, ring_2d, 2)
                except Exception:
                    pass

            # 0) Top-Center Clickable Destination Menu (A -> B)
            for i, bl, rect in dest_btns:
                active = (i == dest_idx[0])
                pygame.draw.rect(screen, (35, 134, 54) if active else (22, 27, 34), rect, border_radius=5)
                pygame.draw.rect(screen, (63, 185, 80) if active else (88, 166, 255), rect, 2 if active else 1, border_radius=5)
                screen.blit(font_sm.render(bl, True, (255, 255, 255) if active else (200, 210, 220)), (rect.x + 12, rect.y + 7))

            # 1) Top-Left PiP: [LiDAR] Full 360° Vivid 32-Channel Rainbow Point Cloud
            lidar_surf = lidar_bg.copy()
            if latest_lidar[0] is not None and len(latest_lidar[0]) > 0:
                pts = latest_lidar[0]
                px = pts[:, 0]
                py = pts[:, 1]
                pz = pts[:, 2]
                # Rotated slight 3D tilt (elevated BEV) so buildings, cars, trees & road pop out!
                sx = (lcx + py * 3.1).astype(np.int32)
                sy = (lcy - px * 3.1 - pz * 4.5).astype(np.int32)
                mask = (sx >= 1) & (sx < lidar_rect.w - 1) & (sy >= 1) & (sy < lidar_rect.h - 1)
                sx, sy, pz = sx[mask], sy[mask], pz[mask]
                idx = np.clip(((pz + 2.2) / 5.2 * 255.0).astype(np.int32), 0, 255)
                # Fast numpy pixel blit (2x2 dots via array slicing!)
                arr = pygame.surfarray.pixels3d(lidar_surf)
                lut = np.array(RAINBOW_LUT, dtype=np.uint8)
                cols = lut[idx]
                arr[sx, sy] = cols
                arr[sx + 1, sy] = cols
                arr[sx, sy + 1] = cols
                del arr
            # Draw curved direction-of-travel safety corridor directly on LiDAR 3D PiP!
            arc_col = (248, 81, 73) if (lidar_front_block or wrong_way) else (63, 185, 80)
            left_pts, right_pts = [], []
            for d_x in range(2, int(d_safe_m) + 1, 2):
                yc = 0.5 * curv_arc * (d_x ** 2)
                left_pts.append((int(lcx + (yc - 1.25) * 3.1), int(lcy - d_x * 3.1)))
                right_pts.append((int(lcx + (yc + 1.25) * 3.1), int(lcy - d_x * 3.1)))
            if len(left_pts) >= 2:
                pygame.draw.lines(lidar_surf, arc_col, False, left_pts, 2)
                pygame.draw.lines(lidar_surf, arc_col, False, right_pts, 2)
            pygame.draw.circle(lidar_surf, (255, 255, 255), (lcx, lcy), 4)
            screen.blit(lidar_surf, lidar_rect.topleft)
            pygame.draw.rect(screen, (57, 197, 207), lidar_rect, 2)
            n_pts = len(latest_lidar[0]) if latest_lidar[0] is not None else 0
            screen.blit(font_sm.render(f"LiDAR 3D ({n_pts} pts)", True, (57, 197, 207)), (lidar_rect.x + 8, lidar_rect.y + 6))

            # 2) Top-Right Inner PiP: [Map] Google-Maps Style Navigation Radar (white roads, gray blocks, blue route, safety cone!)
            map_rad = 90
            map_rect = pygame.Rect(W - CV_W - 14 - map_rad * 2 - 14, 14, map_rad * 2, map_rad * 2)
            map_surf = pygame.Surface((map_rad * 2, map_rad * 2), pygame.SRCALPHA)
            mcx, mcy = map_rad, map_rad
            # Clean Google-Maps day-mode base
            pygame.draw.circle(map_surf, (232, 236, 230, 248), (mcx, mcy), map_rad)
            # Outer gray road casing, then crisp white asphalt fill (two-pass = zero seam gaps!)
            vis_segs = []
            for (ax, ay), (bx, by) in road_segs_world[::2]:
                dax, day = ax - ex, ay - ey
                if abs(dax) > 72.0 or abs(day) > 72.0:
                    continue
                arx, ary = dax * c - day * s, dax * s + day * c
                dbx, dby = bx - ex, by - ey
                brx, bry = dbx * c - dby * s, dbx * s + dby * c
                p0 = (int(mcx + ary * 1.45), int(mcy - arx * 1.45))
                p1 = (int(mcx + bry * 1.45), int(mcy - brx * 1.45))
                if (p0[0] - mcx) ** 2 + (p0[1] - mcy) ** 2 < (map_rad - 6) ** 2 and (p1[0] - mcx) ** 2 + (p1[1] - mcy) ** 2 < (map_rad - 6) ** 2:
                    vis_segs.append((p0, p1))
            for p0, p1 in vis_segs:
                pygame.draw.line(map_surf, (182, 192, 204), p0, p1, 10)
            for p0, p1 in vis_segs:
                pygame.draw.line(map_surf, (255, 255, 255), p0, p1, 7)
            # Safety shield cone ahead of Ego on the radar (green = clear, red = hazard!)
            cone_col = (234, 67, 53, 85) if (lidar_front_block or wrong_way) else (52, 168, 83, 70)
            pygame.draw.polygon(map_surf, cone_col, [(mcx, mcy), (mcx - 16, mcy - 34), (mcx + 16, mcy - 34)])
            # Draw REAL A* Google-Blue route line ahead!
            if route_path:
                route_pts = []
                for rpx, rpy in route_path[route_idx[0]:route_idx[0] + 24]:
                    dx_r, dy_r = rpx - ex, rpy - ey
                    rx_r = dx_r * c - dy_r * s
                    ry_r = dx_r * s + dy_r * c
                    px_r, py_r = int(mcx + ry_r * 1.45), int(mcy - rx_r * 1.45)
                    if (px_r - mcx) ** 2 + (py_r - mcy) ** 2 < (map_rad - 6) ** 2:
                        route_pts.append((px_r, py_r))
                if len(route_pts) >= 2:
                    pygame.draw.lines(map_surf, (13, 71, 161), False, route_pts, 6)
                    pygame.draw.lines(map_surf, (26, 115, 232), False, route_pts, 4)
            for o in obstacles:
                msx = int(mcx + o["rel_y"] * 1.45)
                msy = int(mcy - o["rel_x"] * 1.45)
                if (msx - mcx) ** 2 + (msy - mcy) ** 2 < (map_rad - 8) ** 2:
                    pygame.draw.circle(map_surf, (234, 67, 53), (msx, msy), 3)
            for p in pedestrians:
                msx = int(mcx + p["rel_y"] * 1.45)
                msy = int(mcy - p["rel_x"] * 1.45)
                if (msx - mcx) ** 2 + (msy - mcy) ** 2 < (map_rad - 8) ** 2:
                    pygame.draw.circle(map_surf, (251, 188, 4), (msx, msy), 2)
            # Destination B red Google-Maps pin clamped to radar rim
            ddx, ddy = dest_loc.x - ex, dest_loc.y - ey
            drx = ddx * c - ddy * s
            dry = ddx * s + ddy * c
            ang = math.atan2(dry, drx)
            bsx = int(mcx + math.sin(ang) * (map_rad - 10))
            bsy = int(mcy - math.cos(ang) * (map_rad - 10))
            pygame.draw.circle(map_surf, (234, 67, 53), (bsx, bsy), 6)
            pygame.draw.circle(map_surf, (255, 255, 255), (bsx, bsy), 6, 2)
            # Ego Google-Blue navigation arrow
            pygame.draw.polygon(map_surf, (26, 115, 232), [(mcx, mcy - 8), (mcx - 5, mcy + 6), (mcx, mcy + 3), (mcx + 5, mcy + 6)])
            pygame.draw.polygon(map_surf, (255, 255, 255), [(mcx, mcy - 8), (mcx - 5, mcy + 6), (mcx, mcy + 3), (mcx + 5, mcy + 6)], 1)
            # Crisp border + rotating 'N' compass badge
            pygame.draw.circle(map_surf, (255, 255, 255), (mcx, mcy), map_rad, 4)
            pygame.draw.circle(map_surf, (52, 168, 83) if not (lidar_front_block or wrong_way) else (234, 67, 53), (mcx, mcy), map_rad - 1, 2)
            n_ang = -yaw_rad
            nx = int(mcx + math.sin(n_ang) * (map_rad - 10))
            ny = int(mcy - math.cos(n_ang) * (map_rad - 10))
            pygame.draw.circle(map_surf, (32, 33, 36), (nx, ny), 8)
            screen.blit(map_surf, map_rect.topleft)
            screen.blit(font_sm.render("N", True, (255, 255, 255)), (map_rect.x + nx - 3, map_rect.y + ny - 6))
            screen.blit(font_sm.render(f"{dest_name[:9]} {dest_dist:.0f}m [M]", True, (255, 255, 255)), (map_rect.x + 28, map_rect.bottom + 4))

            # 3) Top-Right Outer PiP: [ComVis] Front Camera + Real 3D-Projected Boxes
            cv_rect = pygame.Rect(W - CV_W - 14, 14, CV_W, CV_H)
            if latest_comvis[0] is not None:
                screen.blit(latest_comvis[0], cv_rect.topleft)
            else:
                pygame.draw.rect(screen, (15, 20, 26), cv_rect)
            cam_tf = cam_comvis.get_transform()
            for o in all_obs:
                if o["dist"] > 42.0:
                    continue
                proj = project_point_to_cam(o["wx"], o["wy"], o["wz"], cam_tf, CV_W, CV_H, CV_FOV)
                if proj is None:
                    continue
                u, v, depth = proj
                if not (4 <= u <= CV_W - 4 and 4 <= v <= CV_H - 4):
                    continue
                if o["kind"] == "CAR":
                    bw = max(18, min(140, int(460.0 / max(3.5, depth))))
                    bh = max(14, int(bw * 0.65))
                    col = (63, 185, 80)
                    lbl = f"CAR {depth:.0f}m"
                else:
                    bw = max(10, min(48, int(140.0 / max(3.5, depth))))
                    bh = max(18, int(bw * 2.1))
                    col = (227, 179, 65)
                    lbl = f"PERSON {depth:.0f}m"
                bx = int(cv_rect.x + u - bw // 2)
                by = int(cv_rect.y + v - bh // 2)
                pygame.draw.rect(screen, col, (bx, by, bw, bh), 2)
                screen.blit(font_sm.render(lbl, True, col), (bx, max(cv_rect.y + 18, by - 13)))
            if red_light:
                pygame.draw.rect(screen, (248, 81, 73), (cv_rect.x + 8, cv_rect.y + 24, 92, 18))
                screen.blit(font_sm.render("RED LIGHT!", True, (255, 255, 255)), (cv_rect.x + 14, cv_rect.y + 26))
            pygame.draw.rect(screen, (63, 185, 80), cv_rect, 2)
            screen.blit(font_sm.render("ComVis CAMERA", True, (63, 185, 80)), (cv_rect.x + 8, cv_rect.y + 6))

            # 4) Rear ComVis Backup Camera (with 3D->2D boxes + dynamic parking guide lines!)
            rr_rect = pygame.Rect(W - RW - 14, cv_rect.bottom + 8, RW, RH)
            if latest_rear[0] is not None:
                screen.blit(latest_rear[0], rr_rect.topleft)
            else:
                pygame.draw.rect(screen, (15, 20, 26), rr_rect)
            r_cam_tf = cam_rear.get_transform()
            for o in all_obs:
                if o["dist"] > 30.0 or o["rel_x"] > 0.0:
                    continue
                proj_r = project_point_to_cam(o["wx"], o["wy"], o["wz"], r_cam_tf, RW, RH, R_FOV)
                if proj_r is None:
                    continue
                ur, vr, dr = proj_r
                if 4 <= ur <= RW - 4 and 4 <= vr <= RH - 4:
                    bw_r = max(14, min(90, int((310.0 if o["kind"] == "CAR" else 100.0) / max(2.5, dr))))
                    bh_r = max(12, int(bw_r * (0.65 if o["kind"] == "CAR" else 1.9)))
                    col_r = (248, 81, 73) if dr < 4.5 else ((251, 191, 36) if dr < 9.0 else (52, 211, 153))
                    pygame.draw.rect(screen, col_r, (int(rr_rect.x + ur - bw_r // 2), int(rr_rect.y + vr - bh_r // 2), bw_r, bh_r), 2)
                    screen.blit(font_sm.render(f"{o['kind']} {dr:.0f}m", True, col_r), (int(rr_rect.x + ur - bw_r // 2), max(rr_rect.y + 16, int(rr_rect.y + vr - bh_r // 2 - 12))))
            # Dynamic curved backup parking guide lines
            g_col = (248, 81, 73) if rear_dist_m < 4.5 else ((251, 191, 36) if rear_dist_m < 9.0 else (52, 211, 153))
            sh_r = int(-float(cmd["steer"]) * 70)
            pygame.draw.line(screen, g_col, (rr_rect.x + 28, rr_rect.bottom - 4), (rr_rect.x + 68 + sh_r, rr_rect.y + 52), 2)
            pygame.draw.line(screen, g_col, (rr_rect.right - 28, rr_rect.bottom - 4), (rr_rect.right - 68 + sh_r, rr_rect.y + 52), 2)
            pygame.draw.line(screen, g_col, (rr_rect.x + 56 + sh_r // 2, rr_rect.y + 72), (rr_rect.right - 56 + sh_r // 2, rr_rect.y + 72), 1)
            r_bdr = (248, 81, 73) if reverse_mode[0] else (56, 189, 248)
            pygame.draw.rect(screen, r_bdr, rr_rect, 2)
            r_lbl = "KAMERA BELAKANG [MUNDUR]" if reverse_mode[0] else "KAMERA BELAKANG [B]"
            screen.blit(font_sm.render(r_lbl, True, r_bdr), (rr_rect.x + 6, rr_rect.y + 5))

            if arrived[0]:
                arr_surf = pygame.Surface((420, 42), pygame.SRCALPHA)
                arr_surf.fill((35, 134, 54, 230))
                screen.blit(arr_surf, ((W - 420) // 2 - 60, 134))
                pygame.draw.rect(screen, (255, 255, 255), ((W - 420) // 2 - 60, 134, 420, 42), 2, border_radius=8)
                screen.blit(font.render(f"TUJUAN B TERCAPAI: {dest_name} (1-4 / M)", True, (255, 255, 255)), ((W - 420) // 2 - 42, 147))

            # Clean Dual Automotive LCD Cockpit in FPP mode: [Cluster + Fuel]   [Infotainment + PC-AI]
            if cam_mode[0] == "FPP" and not full_map_open[0]:
                # 1) Left LCD: Digital Instrument Cluster (Speed km/h, Gear, Fuel Tank & Range, TTC Bar, Steering)
                cl_rect = pygame.Rect(290, H - 190, 326, 126)
                cl_surf = pygame.Surface((cl_rect.w, cl_rect.h), pygame.SRCALPHA)
                cl_surf.fill((10, 14, 20, 236))
                screen.blit(cl_surf, cl_rect.topleft)
                pygame.draw.rect(screen, (36, 44, 56), cl_rect, 4, border_radius=12)
                pygame.draw.rect(screen, (57, 197, 207), cl_rect.inflate(-4, -4), 1, border_radius=10)
                kmh = speed * 3.6
                gear = "P" if (arrived[0] or (cmd["state"] == "BRAKE" and speed < 0.2)) else "D"
                screen.blit(font_sm.render("CLUSTER LCD  |  [F] REFUEL", True, (110, 140, 165)), (cl_rect.x + 14, cl_rect.y + 8))
                screen.blit(font_lg.render(f"{kmh:4.0f}", True, (255, 255, 255)), (cl_rect.x + 16, cl_rect.y + 28))
                screen.blit(font_sm.render("km/h", True, (57, 197, 207)), (cl_rect.x + 104, cl_rect.y + 50))
                pygame.draw.rect(screen, (35, 134, 54) if gear == "D" else (210, 153, 34), (cl_rect.x + 148, cl_rect.y + 32, 28, 30), border_radius=5)
                screen.blit(font.render(gear, True, (255, 255, 255)), (cl_rect.x + 157, cl_rect.y + 39))
                # Live Fuel Tank Gauge & Predictive Range
                fuel_col = (248, 81, 73) if fuel_pct < 18 else ((227, 179, 65) if fuel_pct < 35 else (63, 185, 80))
                pygame.draw.rect(screen, (30, 36, 46), (cl_rect.x + 14, cl_rect.y + 74, 156, 10), border_radius=4)
                pygame.draw.rect(screen, fuel_col, (cl_rect.x + 14, cl_rect.y + 74, int(156 * max(0.03, min(1.0, fuel_pct / 100.0))), 10), border_radius=4)
                screen.blit(font_sm.render(f"FUEL {fuel_l[0]:4.1f}L ({fuel_pct:2.0f}%) ~{est_range_km:3.0f}km", True, fuel_col), (cl_rect.x + 14, cl_rect.y + 88))
                # Live rotating steering wheel inside cluster LCD
                wcx, wcy, wcr = cl_rect.x + 260, cl_rect.y + 56, 30
                w_ang = -float(cmd["steer"]) * 3.2
                pygame.draw.circle(screen, (57, 197, 207), (wcx, wcy), wcr, 4)
                pygame.draw.circle(screen, (230, 237, 243), (wcx, wcy), 7)
                for spoke in (0.0, 2.094, -2.094):
                    sa = w_ang + spoke
                    pygame.draw.line(screen, (220, 228, 236), (wcx, wcy),
                                     (int(wcx + math.sin(sa) * (wcr - 3)), int(wcy - math.cos(sa) * (wcr - 3))), 3)
                pygame.draw.circle(screen, (248, 81, 73),
                                   (int(wcx + math.sin(w_ang) * (wcr - 2)), int(wcy - math.cos(w_ang) * (wcr - 2))), 4)
                ttc_val = float(cmd["min_ttc"])
                ttc_frac = max(0.05, min(1.0, ttc_val / 6.0))
                ttc_col = (248, 81, 73) if ttc_val < 1.8 else ((227, 179, 65) if ttc_val < 3.2 else (63, 185, 80))
                pygame.draw.rect(screen, (30, 36, 46), (cl_rect.x + 14, cl_rect.y + 106, 156, 8), border_radius=4)
                pygame.draw.rect(screen, ttc_col, (cl_rect.x + 14, cl_rect.y + 106, int(156 * ttc_frac), 8), border_radius=4)
                screen.blit(font_sm.render(f"TTC {ttc_val:3.1f}s" if ttc_val < 50 else "TTC CLEAR", True, ttc_col), (cl_rect.x + 182, cl_rect.y + 103))
                screen.blit(font_sm.render(f"{fuel_rate_ema[0]:4.1f} L/100km", True, (170, 195, 215)), (cl_rect.x + 182, cl_rect.y + 88))

                # 2) Right LCD: Center Console Infotainment Screen (NAV B, ROS 2 Link, ComVis, PC-AI Risk)
                in_rect = pygame.Rect(664, H - 190, 326, 126)
                in_surf = pygame.Surface((in_rect.w, in_rect.h), pygame.SRCALPHA)
                in_surf.fill((12, 18, 26, 236))
                screen.blit(in_surf, in_rect.topleft)
                pygame.draw.rect(screen, (36, 44, 56), in_rect, 4, border_radius=12)
                pygame.draw.rect(screen, (63, 185, 80) if matlab_active else (88, 166, 255), in_rect.inflate(-4, -4), 1, border_radius=10)
                screen.blit(font_sm.render("INFOTAINMENT  |  ROS 2 HUD", True, (110, 140, 165)), (in_rect.x + 14, in_rect.y + 8))
                link_col = (63, 185, 80) if matlab_active else (88, 166, 255)
                link_txt = "MATLAB <-> ROS 2" if matlab_active else "LOCAL STANDALONE"
                pygame.draw.rect(screen, link_col, (in_rect.x + 14, in_rect.y + 28, 140, 20), border_radius=4)
                screen.blit(font_sm.render(link_txt, True, (10, 14, 18)), (in_rect.x + 22, in_rect.y + 32))
                shield_col = (248, 81, 73) if cmd["shield"] else (63, 185, 80)
                pygame.draw.rect(screen, shield_col, (in_rect.x + 164, in_rect.y + 28, 146, 20), border_radius=4)
                screen.blit(font_sm.render("SHIELD: OVERRIDE" if cmd["shield"] else "SHIELD: ARMED", True, (255, 255, 255)), (in_rect.x + 178, in_rect.y + 32))
                screen.blit(font.render(f"B: {dest_name[:18]}  ({dest_dist:.0f}m)", True, (255, 255, 255)), (in_rect.x + 14, in_rect.y + 56))
                screen.blit(font_sm.render(f"ComVis : {cv_cars} CAR  |  {cv_pers} PERSON", True, (227, 179, 65)), (in_rect.x + 14, in_rect.y + 78))
                ai_r = float(cmd.get("ai_risk", 0.0))
                ai_col = (248, 81, 73) if ai_r >= 70 else ((227, 179, 65) if ai_r >= 35 else (63, 185, 80))
                ai_cause_s = str(cmd.get("ai_cause", "CLEAR"))[:18]
                pygame.draw.rect(screen, (30, 36, 46), (in_rect.x + 14, in_rect.y + 100, 108, 10), border_radius=4)
                pygame.draw.rect(screen, ai_col, (in_rect.x + 14, in_rect.y + 100, int(108 * max(0.06, min(1.0, ai_r / 100.0))), 10), border_radius=4)
                screen.blit(font_sm.render(f"PC-AI {ai_r:2.0f} | {ai_cause_s}", True, ai_col), (in_rect.x + 130, in_rect.y + 98))

            # Bottom Telemetry HUD Bar + LIVE Rotating Steering Wheel Indicator!
            hud = pygame.Surface((W - 28, 42), pygame.SRCALPHA)
            hud.fill((13, 17, 23, 215))
            screen.blit(hud, (14, H - 54))
            txt = (f"[{cam_mode[0]}-V | M:MAP | S:{'SND' if sound_enabled[0] else 'MUTE'}] {cmd['state']:<12s} | V={speed:4.1f}m/s | "
                   f"STEER={math.degrees(cmd['steer']):+5.1f}deg | CV={cv_cars}C/{cv_pers}P | "
                   f"LIDAR={'BLK!' if lidar_front_block else 'OK  '} | {'MATLAB->ROS2' if matlab_active else 'LOCAL'}")
            screen.blit(font.render(txt, True, (230, 237, 243)), (26, H - 41))
            # Live rotating steering-wheel gauge (visually turns with cmd['steer']!)
            swx, swy, swr = W - 52, H - 33, 17
            sw_ang = -float(cmd["steer"]) * 3.2  # amplify visually like a real steering wheel rotation
            pygame.draw.circle(screen, (57, 197, 207), (swx, swy), swr, 3)
            pygame.draw.circle(screen, (230, 237, 243), (swx, swy), 4)
            for spoke in (0.0, 2.094, -2.094):
                sa = sw_ang + spoke
                pygame.draw.line(screen, (230, 237, 243), (swx, swy),
                                 (int(swx + math.sin(sa) * (swr - 2)), int(swy - math.cos(sa) * (swr - 2))), 2)
            # Top red center stripe on wheel rim
            pygame.draw.circle(screen, (248, 81, 73),
                               (int(swx + math.sin(sw_ang) * (swr - 1)), int(swy - math.cos(sw_ang) * (swr - 1))), 3)

            # 3D-Style Proximity Sensor Radar Badge (Rear & Front exact distance in meters!)
            if not full_map_open[0]:
                pr_rect = pygame.Rect(424, 50, 232, 74)
                pr_surf = pygame.Surface((pr_rect.w, pr_rect.h), pygame.SRCALPHA)
                pr_surf.fill((10, 14, 22, 215))
                screen.blit(pr_surf, pr_rect.topleft)
                def zone_col(d):
                    return (248, 81, 73) if d < 4.5 else ((251, 191, 36) if d < 9.0 else (52, 211, 153))
                rc, fc = zone_col(rear_dist_m), zone_col(front_dist_m)
                pygame.draw.rect(screen, (36, 46, 62), pr_rect, 2, border_radius=8)
                # 3D-extruded top-down Ego car centered horizontally
                pcx, pcy = pr_rect.x + 58, pr_rect.y + 37
                # Front & Rear glowing radar arc waves
                for r_w, ang_s, ang_e, wc in ((22, 2.35, 3.93, rc), (30, 2.40, 3.88, rc), (22, -0.78, 0.78, fc), (30, -0.72, 0.72, fc)):
                    pygame.draw.arc(screen, wc, (pcx - r_w, pcy - r_w // 2 - 4, r_w * 2, r_w + 8), ang_s, ang_e, 2)
                # Shadow + 3D car body + roof glass
                pygame.draw.rect(screen, (4, 6, 10), (pcx - 16, pcy - 7, 34, 18), border_radius=4)
                pygame.draw.rect(screen, (56, 189, 248), (pcx - 17, pcy - 9, 34, 16), border_radius=4)
                pygame.draw.rect(screen, (15, 23, 42), (pcx - 9, pcy - 6, 18, 10), border_radius=3)
                # Taillights (left = rear) & Headlights (right = front)
                pygame.draw.line(screen, (248, 81, 73), (pcx - 17, pcy - 7), (pcx - 17, pcy + 5), 2)
                pygame.draw.line(screen, (255, 250, 200), (pcx + 17, pcy - 7), (pcx + 17, pcy + 5), 2)
                # Exact metric readouts
                screen.blit(font_sm.render("3D PROXIMITY RADAR", True, (130, 155, 180)), (pr_rect.x + 102, pr_rect.y + 9))
                r_txt = f"REAR : {rear_dist_m:4.1f} m" if rear_dist_m < 50 else "REAR : CLEAR"
                f_txt = f"FRONT: {front_dist_m:4.1f} m" if front_dist_m < 50 else "FRONT: CLEAR"
                screen.blit(font.render(r_txt, True, rc), (pr_rect.x + 102, pr_rect.y + 27))
                screen.blit(font.render(f_txt, True, fc), (pr_rect.x + 102, pr_rect.y + 47))

            # Optional FULL-SCREEN GOOGLE-MAPS STYLE NAVIGATION MAP (Press [M] -> click any road to set Destination B!)
            if full_map_open[0]:
                ov = pygame.Surface((W, H), pygame.SRCALPHA)
                ov.fill((0, 0, 0, 175))
                screen.blit(ov, (0, 0))
                pygame.draw.rect(screen, (232, 236, 230), fmap_rect, border_radius=12)
                pygame.draw.rect(screen, (26, 115, 232), fmap_rect, 3, border_radius=12)
                pygame.draw.rect(screen, (255, 255, 255), (fmap_rect.x + 3, fmap_rect.y + 3, fmap_rect.w - 6, 38), border_radius=10)
                screen.blit(font.render("CITY NAVIGATION MAP — Click any road to set Destination (B)  [M / ESC close]", True, (32, 33, 36)), (fmap_rect.x + 22, fmap_rect.y + 12))
                # Clickable red [X] close button
                pygame.draw.rect(screen, (234, 67, 53), fmap_close_rect, border_radius=5)
                screen.blit(font.render("X", True, (255, 255, 255)), (fmap_close_rect.x + 9, fmap_close_rect.y + 5))
                # Two-pass crisp Google-Maps white roads with gray casing (zero gaps!)
                for (ax, ay), (bx, by) in road_segs_world:
                    pygame.draw.line(screen, (182, 192, 204), world_to_fmap(ax, ay), world_to_fmap(bx, by), 14)
                for (ax, ay), (bx, by) in road_segs_world:
                    pygame.draw.line(screen, (255, 255, 255), world_to_fmap(ax, ay), world_to_fmap(bx, by), 10)
                # Google-Blue A* route line
                ex_f, ey_f = world_to_fmap(ex, ey)
                dx_f, dy_f = world_to_fmap(dest_loc.x, dest_loc.y)
                if len(route_path) >= 2:
                    fpts = [world_to_fmap(rpx, rpy) for rpx, rpy in route_path[route_idx[0]:]]
                    if len(fpts) >= 2:
                        pygame.draw.lines(screen, (13, 71, 161), False, fpts, 7)
                        pygame.draw.lines(screen, (26, 115, 232), False, fpts, 4)
                else:
                    pygame.draw.line(screen, (26, 115, 232), (ex_f, ey_f), (dx_f, dy_f), 4)
                # Preset landmarks
                for pn, pl in dest_presets:
                    px_p, py_p = world_to_fmap(pl.x, pl.y)
                    pygame.draw.circle(screen, (52, 168, 83), (px_p, py_p), 6)
                    pygame.draw.circle(screen, (255, 255, 255), (px_p, py_p), 6, 2)
                    screen.blit(font_sm.render(pn.split()[0], True, (32, 33, 36)), (px_p + 8, py_p - 7))
                for o in obstacles:
                    fx, fy = world_to_fmap(o["wx"], o["wy"])
                    pygame.draw.circle(screen, (234, 67, 53), (fx, fy), 4)
                for p in pedestrians:
                    fx, fy = world_to_fmap(p["wx"], p["wy"])
                    pygame.draw.circle(screen, (251, 188, 4), (fx, fy), 3)
                # Ego blue dot & Destination red pin
                pygame.draw.circle(screen, (26, 115, 232), (ex_f, ey_f), 8)
                pygame.draw.circle(screen, (255, 255, 255), (ex_f, ey_f), 8, 2)
                pygame.draw.circle(screen, (234, 67, 53), (dx_f, dy_f), 9)
                pygame.draw.circle(screen, (255, 255, 255), (dx_f, dy_f), 9, 2)
                screen.blit(font_sm.render("A: EGO", True, (13, 71, 161)), (ex_f + 10, ey_f - 6))
                screen.blit(font_sm.render(f"B: {dest_name} ({dest_dist:.0f}m)", True, (180, 35, 24)), (dx_f + 12, dy_f - 6))

            if rec_proc is not None and rec_proc.stdin is not None:
                try:
                    rec_proc.stdin.write(pygame.image.tostring(screen, "RGB"))
                except Exception:
                    pass
            pygame.display.flip()
            clock.tick(20)
    finally:
        if rec_proc is not None:
            try:
                rec_proc.stdin.close()
                rec_proc.wait(timeout=30)
                print(f"[RECORD OK] Tersimpan: {rec_path}", flush=True)
            except Exception:
                pass
        for wc in walker_ctrls:
            try:
                wc.stop()
            except Exception:
                pass
        for a in actors:
            try:
                a.destroy()
            except Exception:
                pass
        tx.close()
        rx.close()
        pygame.quit()


# ----------------------------------------------------------------------
# 4. Starting Menu GUI ("Sambung ROS 2 untuk MATLAB")
# ----------------------------------------------------------------------
def launch_menu():
    root = tk.Tk()
    root.title("MGSC 2026 — CARLA + ROS 2 + MATLAB Launcher")
    root.geometry("520x470")
    root.configure(bg="#0d1117")

    tk.Label(root, text="CARLA + ROS 2 + MATLAB", bg="#0d1117", fg="#58a6ff",
             font=("Segoe UI", 18, "bold")).pack(pady=(22, 2))
    tk.Label(root, text="Sambung ROS 2 untuk MATLAB sebelum masuk ke simulasi 3D",
             bg="#0d1117", fg="#8b949e", font=("Segoe UI", 9)).pack(pady=(0, 14))

    card = tk.Frame(root, bg="#161b22", highlightbackground="#30363d", highlightthickness=1, padx=22, pady=16)
    card.pack(fill="x", padx=22)

    host_v = tk.StringVar(value="127.0.0.1")
    tx_v = tk.IntVar(value=9100)
    rx_v = tk.IntVar(value=9002)
    town_v = tk.StringVar(value="Town10HD_Opt")
    w_v = tk.StringVar(value="ClearNoon")
    mode_v = tk.StringVar(value="rl_shield")
    spd_v = tk.DoubleVar(value=9.0)
    lat_v = tk.DoubleVar(value=50.0)
    ns_v = tk.DoubleVar(value=0.15)

    for r, (lbl, widget) in enumerate((
        ("ROS 2 Bridge IP", tk.Entry(card, textvariable=host_v, bg="#0d1117", fg="#58a6ff", relief="flat", width=22)),
        ("State TX Port", tk.Entry(card, textvariable=tx_v, bg="#0d1117", fg="#58a6ff", relief="flat", width=22)),
        ("Control RX Port", tk.Entry(card, textvariable=rx_v, bg="#0d1117", fg="#58a6ff", relief="flat", width=22)),
        ("CARLA Map", ttk.Combobox(card, textvariable=town_v, values=TOWNS, width=20, state="readonly")),
        ("Weather", ttk.Combobox(card, textvariable=w_v, values=WEATHERS, width=20, state="readonly")),
        ("Control Mode", ttk.Combobox(card, textvariable=mode_v, values=("rl_shield", "fsm_stanley"), width=20, state="readonly")),
    )):
        tk.Label(card, text=lbl, bg="#161b22", fg="#c9d1d9", font=("Segoe UI", 9)).grid(row=r, column=0, sticky="w", pady=4, padx=(0, 18))
        widget.grid(row=r, column=1, sticky="e", pady=4)

    for r, (lbl, var, mn, mx, res) in enumerate((
        ("Target Speed (m/s)", spd_v, 5.0, 14.0, 0.5),
        ("ROS 2 Latency (ms)", lat_v, 0.0, 300.0, 10.0),
        ("LiDAR Noise (m)", ns_v, 0.0, 0.8, 0.05),
    ), start=6):
        tk.Label(card, text=lbl, bg="#161b22", fg="#c9d1d9", font=("Segoe UI", 9)).grid(row=r, column=0, sticky="w", pady=3)
        tk.Scale(card, variable=var, from_=mn, to=mx, resolution=res, orient="horizontal",
                 length=175, bg="#161b22", fg="#58a6ff", highlightthickness=0, troughcolor="#21262d").grid(row=r, column=1, sticky="e")

    status_lbl = tk.Label(root, text="Status: Klik Sambung ROS 2 atau langsung PLAY", bg="#0d1117", fg="#e3b341", font=("Consolas", 9))
    status_lbl.pack(pady=(10, 6))

    def test_conn():
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.settimeout(1.2)
            pkt = json.dumps({"topic": "/ros2/ping", "ping": True, "source": "CARLA Launcher (GUI)"}).encode("utf-8")
            s.sendto(pkt, (host_v.get().strip(), int(tx_v.get())))
            raw, _ = s.recvfrom(4096)
            ack = json.loads(raw.decode("utf-8"))
            s.close()
            if ack.get("matlab_connected"):
                status_lbl.config(text=f"TERHUBUNG! ROS 2 <-> MATLAB R2025b ({host_v.get()}:{tx_v.get()})", fg="#3fb950")
            else:
                status_lbl.config(text=f"ROS 2 Broker AKTIF ({host_v.get()}:{tx_v.get()}) | MATLAB belum aktif", fg="#e3b341")
        except socket.timeout:
            status_lbl.config(text=f"Timeout: Broker ROS 2 belum merespons di {host_v.get()}:{tx_v.get()}", fg="#ff7b72")
        except Exception as exc:
            status_lbl.config(text=f"Gagal: {exc}", fg="#ff7b72")

    def on_play():
        cfg = {
            "ros_host": host_v.get().strip(), "tx_port": tx_v.get(), "rx_port": rx_v.get(),
            "town": town_v.get(), "weather": w_v.get(), "mode": mode_v.get(),
            "speed": spd_v.get(), "latency_ms": lat_v.get(), "noise_m": ns_v.get(),
        }
        root.destroy()
        run_carla_session(cfg)

    bf = tk.Frame(root, bg="#0d1117")
    bf.pack(fill="x", padx=22, pady=4)
    tk.Button(bf, text="SAMBUNG ROS 2", command=test_conn, bg="#1f6feb", fg="white",
              font=("Segoe UI", 10, "bold"), relief="flat", height=2, width=18, cursor="hand2").pack(side="left", padx=(0, 8))
    tk.Button(bf, text="PLAY CARLA SIMULATOR", command=on_play, bg="#238636", fg="white",
              font=("Segoe UI", 10, "bold"), relief="flat", height=2, cursor="hand2").pack(side="right", expand=True, fill="x")

    root.mainloop()


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--autostart", action="store_true", help="Langsung masuk HUD CARLA tanpa menu")
    ap.add_argument("--town", default="Town10HD_Opt")
    ap.add_argument("--weather", default="ClearSunset")
    ap.add_argument("--vehicle", default="vehicle.tesla.model3", help="Blueprint mobil (mis. vehicle.tesla.model3, vehicle.toyota.prius, vehicle.mercedes.coupe_2020)")
    ap.add_argument("--color", default="18,18,22", help="Warna bodi RGB custom (mis. 18,18,22 obsidian black)")
    ap.add_argument("--mode", default="rl_shield")
    ap.add_argument("--speed", type=float, default=9.0)
    ap.add_argument("--latency-ms", type=float, default=50.0)
    ap.add_argument("--noise-m", type=float, default=0.15)
    ap.add_argument("--record-mp4", default="", help="Path output MP4 untuk rekam live otomatis")
    ap.add_argument("--duration-sec", type=float, default=0.0, help="Durasi otomatis (mis. 300 = 5 menit)")
    ap.add_argument("--tour", action="store_true", help="Otomatis demo Map [M], rute A->B, dan TPP/FPP")
    ap.add_argument("--demo-reverse", action="store_true", help="Demo otomatis maju (TPP/FPP) + mundur [B] dengan kamera belakang")
    args, _ = ap.parse_known_args()
    if args.autostart:
        run_carla_session({
            "ros_host": "127.0.0.1", "tx_port": 9100, "rx_port": 9002,
            "town": args.town, "weather": args.weather, "mode": args.mode,
            "vehicle": args.vehicle, "color": args.color,
            "speed": args.speed, "latency_ms": args.latency_ms, "noise_m": args.noise_m,
            "record_mp4": args.record_mp4, "duration_sec": args.duration_sec, "tour": args.tour,
            "demo_reverse": args.demo_reverse,
        })
    else:
        launch_menu()
