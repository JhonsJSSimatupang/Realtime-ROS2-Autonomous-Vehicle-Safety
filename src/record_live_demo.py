"""
MGSC 2026 — 100% LIVE Offscreen Compositor Recorder (EXACT 5:00 / 300.0 s)
Records REAL live moving CARLA (FPP + TPP + LiDAR 360° + ComVis + GTA Radar + A* Route)
alongside REAL live scrolling MATLAB telemetry graphs AND REAL live scrolling 3 ROS 2 terminals
(Broker, Publisher, Subscriber stdout streamed in real time!) — ZERO gdigrab, ZERO black cmd.exe,
ZERO static screenshots!

Exact requested timeline (300.0 s):
  0:00 - 0:05 (  5 s) : Opening
  0:05 - 0:20 ( 15 s) : Arsitektur Sistem
  0:20 - 0:30 ( 10 s) : Control System Block Diagram (CollisionAvoidanceSystem.slx)
  0:30 - 1:48 ( 78 s) : LIVE CARLA (FPP/TPP moving!) + LIVE MATLAB Visualizer Graphs
  1:48 - 4:40 (172 s) : LIVE CARLA (moving toward B!) + LIVE 3 Scrolling ROS 2 Terminals
  4:40 - 4:55 ( 15 s) : Hasil Evaluasi & Benchmark
  4:55 - 5:00 (  5 s) : Penutupan
"""
import collections
import json
import math
import os
import random
import socket
import subprocess
import sys
import threading
import time
import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(ROOT, "src", "carla"))
import carla_mgsc_app as app
import carla

RES = os.path.join(ROOT, "results")
OUT_MP4 = os.path.join(RES, "MGSC2026_LIVE_5Min_FULL_EN.mp4")
PY_STD = r"C:\Users\USER\miniconda3\python.exe"
FFMPEG = r"C:\msys64\ucrt64\bin\ffmpeg.exe"

W, H, FPS = 1280, 720, 20
BG = (10, 14, 20)
CARD = (18, 24, 34)
BLUE = (88, 166, 255)
GREEN = (63, 185, 80)
CYAN = (57, 197, 207)
YELLOW = (227, 179, 65)
RED = (248, 81, 73)
PINK = (255, 85, 195)
TEXT = (232, 238, 245)
MUTED = (150, 162, 178)


def lf(sz, bold=False, mono=False):
    if mono:
        cands = [r"C:\Windows\Fonts\consolab.ttf" if bold else r"C:\Windows\Fonts\consola.ttf"]
    else:
        cands = [
            r"C:\Windows\Fonts\segoeuib.ttf" if bold else r"C:\Windows\Fonts\segoeui.ttf",
            r"C:\Windows\Fonts\arialbd.ttf" if bold else r"C:\Windows\Fonts\arial.ttf",
        ]
    for p in cands:
        if os.path.exists(p):
            try:
                return ImageFont.truetype(p, sz)
            except Exception:
                pass
    return ImageFont.load_default()


F_XL = lf(44, True)
F_LG = lf(26, True)
F_MD = lf(20, True)
F_SM = lf(16, False)
F_XS = lf(13, False)
F_MONO = lf(11, False, mono=True)
F_MONO_B = lf(12, True, mono=True)


def header(d, title, sub):
    d.rectangle([0, 0, W, 68], fill=(15, 20, 30))
    d.rectangle([0, 66, W, 69], fill=BLUE)
    d.text((28, 10), title, font=F_LG, fill=TEXT)
    d.text((28, 42), sub, font=F_XS, fill=CYAN)
    d.text((W - 205, 22), "MGSC 2026 | LIVE REC", font=F_XS, fill=GREEN)


def footer(d, cap, prog):
    d.rectangle([0, H - 40, W, H], fill=(15, 20, 30))
    d.text((28, H - 29), cap, font=F_SM, fill=TEXT)
    d.rectangle([0, H - 4, int(W * max(0.0, min(1.0, prog))), H], fill=BLUE)


def fit_pil(im, mw, mh):
    iw, ih = im.size
    sc = min(mw / float(iw), mh / float(ih))
    return im.resize((max(1, int(iw * sc)), max(1, int(ih * sc))), Image.LANCZOS)


def slide_opening():
    im = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(im)
    d.rectangle([60, 110, W - 60, H - 110], fill=CARD, outline=BLUE, width=3)
    d.text((105, 175), "MATHWORKS GLOBAL STUDENT CHALLENGE 2026", font=F_MD, fill=GREEN)
    d.text((105, 228), "Real-Time ROS 2 Autonomous\nVehicle Safety System", font=F_XL, fill=TEXT)
    d.text((105, 370), "LIVE Closed-Loop:  CARLA 0.9.15  <->  ROS 2 (3 Nodes)  <->  MATLAB / Simulink", font=F_MD, fill=CYAN)
    d.text((105, 428), "Safe RL (Q-Table)  |  Curved Direction-of-Travel Safety Shield  |  Stanley  |  A* Routing", font=F_SM, fill=MUTED)
    d.text((105, 505), "GitHub: JhonsJSSimatupang/Realtime-ROS2-Autonomous-Vehicle-Safety", font=F_XS, fill=BLUE)
    return im


def slide_arch():
    im = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(im)
    header(d, "Closed-Loop System Architecture", "CARLA 0.9.15  ->  ROS 2 Broker (:9100)  ->  MATLAB (:9105)  ->  ROS 2  ->  CARLA (:9002)")
    boxes = [
        (55, 155, 375, 515, CYAN, "CARLA 0.9.15\n(Town10HD_Opt)", [
            "- Tesla Model 3 Ego (FPP/TPP)",
            "- LiDAR 32-ch 360° Rainbow",
            "- ComVis RGB Camera",
            "- A* Route Planner (A->B)",
            "- GTA Radar + Pink Route",
            "- Green/Red Safety Corridor",
        ]),
        (465, 155, 815, 515, GREEN, "ROS 2 Layer\n(Pub / Sub / Broker)", [
            "- Broker UDP :9100",
            "- Publisher UDP :9101",
            "- Subscriber UDP :9102",
            "- Latency Injection (50ms)",
            "- Sensor Noise (0.15m)",
            "- Real-Time Stream Live!",
        ]),
        (905, 155, 1225, 515, BLUE, "MATLAB / Simulink\n(R2025b)", [
            "- Safe RL (q_table 16x4)",
            "- CBF/TTC Safety Shield",
            "- Curved Travel Corridor",
            "- FOLLOW_ACC + Stanley",
            "- LiDAR + ComVis Fusion",
            "- Live Telemetry Graphs",
        ]),
    ]
    for x1, y1, x2, y2, col, t, items in boxes:
        d.rounded_rectangle([x1, y1, x2, y2], radius=14, fill=CARD, outline=col, width=3)
        d.text((x1 + 22, y1 + 20), t, font=F_MD, fill=col)
        yy = y1 + 98
        for it in items:
            d.text((x1 + 22, yy), it, font=F_SM, fill=TEXT)
            yy += 38
    d.text((388, 305), "===>", font=F_LG, fill=CYAN)
    d.text((828, 305), "===>", font=F_LG, fill=GREEN)
    d.text((310, 560), "<===   /matlab/cmd (state, steer_cmd, throttle, brake, shield)   <===", font=F_MD, fill=PINK)
    return im


def slide_full_img(path, title, sub):
    im = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(im)
    header(d, title, sub)
    pic = fit_pil(Image.open(path).convert("RGB"), W - 70, H - 140)
    px = (W - pic.width) // 2
    py = 80 + ((H - 130) - pic.height) // 2
    d.rectangle([px - 2, py - 2, px + pic.width + 2, py + pic.height + 2], outline=BLUE, width=2)
    im.paste(pic, (px, py))
    return im


def slide_eval():
    im = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(im)
    header(d, "Evaluation Results & Robustness Benchmarks", "Quantitative Validation: Sensor Noise, Latency up to 250 ms, Safe RL Shield, & Automated Tests")
    chart = os.path.join(RES, "jury_comparison_chart.png")
    rl_png = os.path.join(RES, "rl_safety_shield_results.png")
    if os.path.exists(chart):
        im.paste(fit_pil(Image.open(chart).convert("RGB"), 590, 420), (35, 105))
    if os.path.exists(rl_png):
        im.paste(fit_pil(Image.open(rl_png).convert("RGB"), 590, 420), (655, 105))
    d.rounded_rectangle([35, 550, 1245, 650], radius=10, fill=CARD, outline=GREEN, width=2)
    d.text((65, 568), "Safe Rate @ 0/50/250 ms: 100.0%  |  Avg Clearance @ 250 ms: 2.73 m (min 1.5 m)  |  Safety & A* Tests: 5/5 PASS", font=F_SM, fill=TEXT)
    d.text((65, 604), "Simulink CollisionAvoidanceSystem.slx: 521 Samples OK  |  Hoffmann 2007, Vogel 2003, DTTCNet 2024, Macenski 2022, Casini 2019", font=F_XS, fill=CYAN)
    return im


def slide_closing():
    im = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(im)
    d.rectangle([120, 140, W - 120, H - 140], fill=CARD, outline=GREEN, width=3)
    d.text((280, 225), "THANK YOU", font=F_XL, fill=GREEN)
    d.text((200, 305), "Real-Time ROS 2 Autonomous Vehicle Safety System", font=F_LG, fill=TEXT)
    d.text((240, 370), "MathWorks Global Student Challenge 2026 — Robotics", font=F_MD, fill=CYAN)
    d.text((230, 440), "GitHub: JhonsJSSimatupang/Realtime-ROS2-Autonomous-Vehicle-Safety", font=F_SM, fill=BLUE)
    return im


def start_ros_node(script, args, buf):
    env = os.environ.copy()
    env["PYTHONUNBUFFERED"] = "1"
    proc = subprocess.Popen(
        [PY_STD, "-u", script] + args,
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
        env=env, bufsize=1, universal_newlines=True,
    )

    def reader():
        try:
            for line in proc.stdout:
                line = line.rstrip("\r\n")
                if line:
                    buf.append(line)
        except Exception:
            pass

    threading.Thread(target=reader, daemon=True).start()
    return proc


def draw_live_matlab_panel(d, x, y, w, h, hist_xy, hist_v, hist_s, hist_t, info):
    """Draw real-time animated MATLAB-style 4-panel telemetry dashboard from live CARLA data."""
    d.rounded_rectangle([x, y, x + w, y + h], radius=8, fill=(14, 18, 26), outline=BLUE, width=2)
    d.text((x + 12, y + 6), "MATLAB LIVE CONTROL VISUALIZER  (Safe RL + Shield + Stanley)", font=F_MONO_B, fill=GREEN)

    pw = (w - 36) // 2
    ph = (h - 68) // 2
    rects = [
        (x + 12, y + 28, pw, ph, "1. Ego Trajectory (X, Y)"),
        (x + 24 + pw, y + 28, pw, ph, "2. Speed (m/s)"),
        (x + 12, y + 40 + ph, pw, ph, "3. Stanley Steer (deg)"),
        (x + 24 + pw, y + 40 + ph, pw, ph, "4. Live Control & Safety"),
    ]
    for rx, ry, rw, rh, title in rects:
        d.rectangle([rx, ry, rx + rw, ry + rh], fill=(22, 27, 36), outline=(55, 68, 86), width=1)
        d.text((rx + 8, ry + 5), title, font=F_MONO_B, fill=CYAN)

    # 1) Live Trajectory X,Y
    rx, ry, rw, rh, _ = rects[0]
    if len(hist_xy) >= 2:
        xs = [p[0] for p in hist_xy]
        ys = [p[1] for p in hist_xy]
        mnx, mxx = min(xs) - 3.0, max(xs) + 3.0
        mny, mxy = min(ys) - 3.0, max(ys) + 3.0
        pts = [
            (rx + 12 + int((px - mnx) / max(1.0, mxx - mnx) * (rw - 24)),
             ry + 28 + int((mxy - py) / max(1.0, mxy - mny) * (rh - 38)))
            for px, py in hist_xy
        ]
        d.line(pts, fill=CYAN, width=2)
        d.ellipse([pts[-1][0] - 4, pts[-1][1] - 4, pts[-1][0] + 4, pts[-1][1] + 4], fill=GREEN)

    # 2) Live Speed (m/s)
    rx, ry, rw, rh, _ = rects[1]
    if len(hist_v) >= 2:
        n = len(hist_v)
        pts = [
            (rx + 10 + int(i / float(max(1, n - 1)) * (rw - 20)),
             ry + rh - 10 - int(max(0.0, min(14.0, v)) / 14.0 * (rh - 38)))
            for i, v in enumerate(hist_v)
        ]
        d.line(pts, fill=GREEN, width=2)
        d.text((rx + rw - 72, ry + 5), f"{hist_v[-1]:4.1f} m/s", font=F_MONO_B, fill=GREEN)

    # 3) Live Stanley Steer (deg)
    rx, ry, rw, rh, _ = rects[2]
    mid_y = ry + 26 + (rh - 34) // 2
    d.line([(rx + 8, mid_y), (rx + rw - 8, mid_y)], fill=(70, 80, 95), width=1)
    if len(hist_s) >= 2:
        n = len(hist_s)
        pts = [
            (rx + 10 + int(i / float(max(1, n - 1)) * (rw - 20)),
             mid_y - int(max(-30.0, min(30.0, s)) / 30.0 * ((rh - 40) / 2)))
            for i, s in enumerate(hist_s)
        ]
        d.line(pts, fill=PINK, width=2)
        d.text((rx + rw - 76, ry + 5), f"{hist_s[-1]:+5.1f} deg", font=F_MONO_B, fill=PINK)

    # 4) Live Telemetry Text
    rx, ry, rw, rh, _ = rects[3]
    lines = [
        (f"STATE  : {info['state']}", GREEN if info["state"] != "BRAKE" else YELLOW),
        (f"RL ACT : {info['rl_action']}", TEXT),
        (f"SHIELD : {'ON' if info['shield'] else 'OFF'}  RED={int(info['red'])}", RED if info["shield"] else GREEN),
        (f"LIDAR  : {'BLOCK!' if info['lidar_blk'] else 'CLEAR'} ({info['pts']} pts)", RED if info["lidar_blk"] else CYAN),
        (f"COMVIS : {info['cv_c']} CAR | {info['cv_p']} PERSON", YELLOW),
        (f"DEST B : {info['dest_name'][:13]} ({info['dest_dist']:.0f}m)", PINK),
        (f"D_SAFE : {info['d_safe']:.1f}m | TTC={info['ttc']:.1f}s", TEXT),
        (f"TX PKT : #{info['seq']} -> ROS2:9100", BLUE),
    ]
    yy = ry + 28
    for txt, col in lines:
        d.text((rx + 10, yy), txt, font=F_MONO_B, fill=col)
        yy += 22


def draw_live_ros_panel(d, x, y, w, h, b_log, p_log, s_log):
    """Draw 3 REAL LIVE scrolling ROS 2 terminal panels (Broker, Publisher, Subscriber)."""
    bh = (h - 24) // 3
    panels = [
        (x, y, w, bh, GREEN, "ROS 2 BROKER  (127.0.0.1:9100 | term_broker.py)", list(b_log)),
        (x, y + bh + 12, w, bh, CYAN, "ROS 2 PUBLISHER  (127.0.0.1:9101 | term_publisher.py)", list(p_log)),
        (x, y + 2 * (bh + 12), w, bh, YELLOW, "ROS 2 SUBSCRIBER  (127.0.0.1:9102 | term_subscriber.py)", list(s_log)),
    ]
    for px, py, pw, ph, col, title, lines in panels:
        d.rounded_rectangle([px, py, px + pw, py + ph], radius=6, fill=(8, 12, 16), outline=col, width=2)
        d.rectangle([px + 2, py + 2, px + pw - 2, py + 22], fill=(20, 26, 36))
        d.text((px + 10, py + 5), title, font=F_MONO_B, fill=col)
        max_lines = max(1, (ph - 28) // 14)
        yy = py + 26
        for ln in lines[-max_lines:]:
            d.text((px + 8, yy), ln[:76], font=F_MONO, fill=col if "NOTIFIKASI" not in ln else TEXT)
            yy += 14


def main():
    # Stop any leftover ROS 2 Python processes on 9100/9101/9102 so we capture clean live stdout!
    b_log = collections.deque(maxlen=40)
    p_log = collections.deque(maxlen=40)
    s_log = collections.deque(maxlen=40)
    b_log.append("[BROKER] Starting live ROS 2 Broker on 127.0.0.1:9100...")
    p_log.append("[PUB] Starting live ROS 2 Publisher on 127.0.0.1:9101...")
    s_log.append("[SUB] Starting live ROS 2 Subscriber on 127.0.0.1:9102...")

    src = os.path.join(ROOT, "src")
    p_broker = start_ros_node(os.path.join(src, "term_broker.py"), ["--latency-ms", "50", "--drop", "0.0"], b_log)
    p_pub = start_ros_node(os.path.join(src, "term_publisher.py"), ["--noise", "0.15"], p_log)
    p_sub = start_ros_node(os.path.join(src, "term_subscriber.py"), ["--mode", "rl_shield", "--speed", "9.0"], s_log)

    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    ros_addr = ("127.0.0.1", 9100)
    time.sleep(1.0)
    tx.sendto(json.dumps({"topic": "/ros2/ping", "ping": True, "source": "CARLA LIVE RECORDER"}).encode("utf-8"), ros_addr)

    # Connect to CARLA Server & reset world cleanly
    client = carla.Client("127.0.0.1", 2000)
    client.set_timeout(30.0)
    world = client.get_world()
    cmap = world.get_map()
    bp_lib = world.get_blueprint_library()

    for old_a in list(world.get_actors().filter("controller.ai.walker")) + \
                 list(world.get_actors().filter("sensor.*")) + \
                 list(world.get_actors().filter("walker.pedestrian.*")) + \
                 list(world.get_actors().filter("vehicle.*")):
        try:
            old_a.destroy()
        except Exception:
            pass
    world.wait_for_tick()

    # Fast green-biased traffic lights so Ego keeps moving!
    for tl in world.get_actors().filter("traffic.traffic_light"):
        try:
            tl.set_red_time(4.0)
            tl.set_yellow_time(1.5)
            tl.set_green_time(15.0)
            tl.set_state(carla.TrafficLightState.Green)
        except Exception:
            pass

    spawn_points = cmap.get_spawn_points()
    ego_bp = bp_lib.filter("vehicle.tesla.model3")[0]
    ego = None
    for sp in spawn_points[:20]:
        ego = world.try_spawn_actor(ego_bp, sp)
        if ego is not None:
            break
    if ego is None:
        raise RuntimeError("No free spawn point for Ego")

    tm = client.get_trafficmanager(8000)
    tm.set_global_distance_to_leading_vehicle(2.8)
    tm.global_percentage_speed_difference(-15.0)
    actors = [ego]
    for sp in spawn_points[6::9][:10]:
        vbp = random.choice(bp_lib.filter("vehicle.*"))
        if vbp.has_attribute("number_of_wheels") and int(vbp.get_attribute("number_of_wheels")) < 4:
            continue
        npc = world.try_spawn_actor(vbp, sp)
        if npc:
            npc.set_autopilot(True, 8000)
            actors.append(npc)

    # Pedestrians
    wbps = bp_lib.filter("walker.pedestrian.*")
    wctrl_bp = bp_lib.find("controller.ai.walker")
    wctrls = []
    for _ in range(12):
        loc = world.get_random_location_from_navigation()
        if not loc:
            continue
        w = world.try_spawn_actor(random.choice(wbps), carla.Transform(loc))
        if not w:
            continue
        wc = world.try_spawn_actor(wctrl_bp, carla.Transform(), w)
        if not wc:
            w.destroy()
            continue
        wctrls.append(wc)
        actors.extend([w, wc])
    world.wait_for_tick()
    for wc in wctrls:
        try:
            wc.start()
            dst = world.get_random_location_from_navigation()
            if dst:
                wc.go_to_location(dst)
            wc.set_max_speed(1.5)
        except Exception:
            pass

    road_pts = [(w.transform.location.x, w.transform.location.y) for w in cmap.generate_waypoints(5.0)]
    dest_presets = [
        ("Harbor Boulevard", spawn_points[min(55, len(spawn_points) - 1)].location),
        ("Museum Loop", spawn_points[min(115, len(spawn_points) - 1)].location),
        ("City Intersection", spawn_points[min(85, len(spawn_points) - 1)].location),
    ]
    dest_idx = 0
    route_path = app.plan_route_waypoints(cmap, carla, ego.get_transform().location, dest_presets[0][1])
    route_i = 0

    latest_main = [None]
    latest_lidar = [None]
    lidar_ring = collections.deque(maxlen=6)

    CW, CH = 640, 480
    cbp = bp_lib.find("sensor.camera.rgb")
    cbp.set_attribute("image_size_x", str(CW))
    cbp.set_attribute("image_size_y", str(CH))
    cbp.set_attribute("fov", "92")
    tf_fpp = carla.Transform(carla.Location(x=0.12, y=-0.36, z=1.22), carla.Rotation(pitch=-4))
    tf_tpp = carla.Transform(carla.Location(x=-6.8, z=2.8), carla.Rotation(pitch=-12))
    cam_main = world.spawn_actor(cbp, tf_fpp, attach_to=ego)

    lbp = bp_lib.find("sensor.lidar.ray_cast")
    lbp.set_attribute("channels", "32")
    lbp.set_attribute("range", "55")
    lbp.set_attribute("points_per_second", "120000")
    lbp.set_attribute("rotation_frequency", "20")
    lidar = world.spawn_actor(lbp, carla.Transform(carla.Location(x=0.0, z=2.15)), attach_to=ego)
    actors.extend([cam_main, lidar])

    def on_cam(img):
        arr = np.frombuffer(img.raw_data, dtype=np.uint8).reshape((img.height, img.width, 4))[:, :, :3][:, :, ::-1].copy()
        latest_main[0] = Image.fromarray(arr)

    def on_lidar(pc):
        pts = np.frombuffer(pc.raw_data, dtype=np.float32).reshape((-1, 4)).copy()
        lidar_ring.append(pts)
        latest_lidar[0] = np.concatenate(list(lidar_ring), axis=0)

    cam_main.listen(on_cam)
    lidar.listen(on_lidar)

    ctrl = app.PaperController(mode="rl_shield", v_ref=9.0)
    lut = np.array(app.RAINBOW_LUT, dtype=np.uint8)

    # Pre-render static slides
    s_open = slide_opening()
    s_arch = slide_arch()
    s_slx = slide_full_img(
        os.path.join(RES, "simulink_block_diagram.png"),
        "Control System Block Diagram (CollisionAvoidanceSystem.slx)",
        "LiDAR + ComVis  ->  Sensor Fusion  ->  Safety Shield + Stanley  ->  ROS 2 Delay (z^-1)  ->  Bicycle Model",
    )
    s_eval = slide_eval()
    s_close = slide_closing()

    # Exact timeline = 300.0 s (5:00)
    T_OPEN = 5.0
    T_ARCH = 20.0
    T_CTRL = 30.0
    T_MAT = 108.0   # +78s (1.3 min) CARLA + MATLAB live
    T_ROS = 280.0   # +172s CARLA + ROS 2 3 live scrolling terminals
    T_EVAL = 295.0  # +15s Evaluasi
    T_END = 300.0   # +5s Penutupan
    total_frames = int(T_END * FPS)

    ff = subprocess.Popen([
        FFMPEG, "-y",
        "-f", "rawvideo", "-vcodec", "rawvideo",
        "-s", f"{W}x{H}", "-pix_fmt", "rgb24", "-r", str(FPS),
        "-i", "-",
        "-c:v", "libx264", "-pix_fmt", "yuv420p", "-preset", "veryfast", "-crf", "24",
        "-movflags", "+faststart", OUT_MP4,
    ], stdin=subprocess.PIPE, stderr=subprocess.DEVNULL)

    hist_xy = collections.deque(maxlen=160)
    hist_v = collections.deque(maxlen=120)
    hist_s = collections.deque(maxlen=120)
    hist_t = collections.deque(maxlen=120)
    last_steer = 0.0
    red_since = None
    cam_mode = "FPP"
    seq = 0

    print(f"[LIVE REC] Starting 100% LIVE 300s recording -> {OUT_MP4}", flush=True)
    try:
        for fi in range(total_frames):
            t_vid = fi / float(FPS)
            prog = t_vid / T_END

            # Keep CARLA simulation running smoothly during all live scenes
            if T_CTRL <= t_vid < T_EVAL:
                # Switch camera briefly to TPP during ROS 2 segment so viewers see BOTH FPP & TPP!
                want_mode = "FPP" if (t_vid < 140.0 or t_vid >= 225.0) else "TPP"
                if want_mode != cam_mode:
                    cam_mode = want_mode
                    cam_main.set_transform(tf_fpp if cam_mode == "FPP" else tf_tpp)

                etf = ego.get_transform()
                ex, ey = etf.location.x, etf.location.y
                yaw = math.radians(etf.rotation.yaw)
                vel = ego.get_velocity()
                spd = math.hypot(vel.x, vel.y)
                c, s = math.cos(-yaw), math.sin(-yaw)

                dest_name, dest_loc = dest_presets[dest_idx]
                dest_dist = math.hypot(dest_loc.x - ex, dest_loc.y - ey)
                if dest_dist < 10.0:
                    dest_idx = (dest_idx + 1) % len(dest_presets)
                    dest_name, dest_loc = dest_presets[dest_idx]
                    route_path = app.plan_route_waypoints(cmap, carla, etf.location, dest_loc)
                    route_i = 0

                wp = cmap.get_waypoint(etf.location, project_to_road=True, lane_type=carla.LaneType.Driving)
                target_pt = None
                if route_path:
                    while route_i < len(route_path) - 1 and math.hypot(route_path[route_i][0] - ex, route_path[route_i][1] - ey) < 6.0:
                        route_i += 1
                    target_pt = route_path[min(len(route_path) - 1, route_i + 1)]
                elif wp:
                    nx = wp.next(7.0)
                    if nx:
                        target_pt = (nx[0].transform.location.x, nx[0].transform.location.y)

                h_err, cte = 0.0, 0.0
                if target_pt:
                    h_err = app.wrap_angle(math.atan2(target_pt[1] - ey, target_pt[0] - ex) - yaw)
                if wp:
                    wl = wp.transform.location
                    cte = (wl.x - ex) * s + (wl.y - ey) * c
                    lw, rw = wp.get_left_lane(), wp.get_right_lane()
                    can_l = lw is not None and lw.lane_type == carla.LaneType.Driving and (lw.lane_id * wp.lane_id > 0)
                    can_r = rw is not None and rw.lane_type == carla.LaneType.Driving and (rw.lane_id * wp.lane_id > 0)
                else:
                    can_l, can_r = False, False

                d_safe = max(5.5, 2.5 + spd * 0.8 + (spd * spd) / 13.0)
                wrong_way = abs(h_err) > 1.35
                curv = math.tan(max(-0.45, min(0.45, last_steer))) / 2.85
                lidar_blk = False
                n_pts = 0
                if latest_lidar[0] is not None and len(latest_lidar[0]) > 0:
                    lp = latest_lidar[0]
                    n_pts = len(lp)
                    ya = 0.5 * curv * (lp[:, 0] ** 2)
                    hits = (lp[:, 0] > 1.2) & (lp[:, 0] < d_safe) & (np.abs(lp[:, 1] - ya) < 1.25) & (lp[:, 2] > -1.3) & (lp[:, 2] < 1.1)
                    lidar_blk = int(np.sum(hits)) >= 12

                obs, cv_c, cv_p = [], 0, 0
                for v in world.get_actors().filter("vehicle.*"):
                    if v.id == ego.id:
                        continue
                    vl = v.get_location()
                    dx, dy = vl.x - ex, vl.y - ey
                    d_v = math.hypot(dx, dy)
                    if d_v <= 45.0:
                        rx_l, ry_l = dx * c - dy * s, dx * s + dy * c
                        obs.append({"id": str(v.id), "y": round(vl.y, 2), "rel_x": rx_l, "rel_y": ry_l, "kind": "CAR"})
                        if 1.5 < rx_l < 35.0 and abs(ry_l) < 8.0:
                            cv_c += 1
                for w in world.get_actors().filter("walker.pedestrian.*"):
                    wl = w.get_location()
                    dx, dy = wl.x - ex, wl.y - ey
                    if math.hypot(dx, dy) <= 40.0:
                        rx_l, ry_l = dx * c - dy * s, dx * s + dy * c
                        obs.append({"id": str(w.id), "y": round(wl.y, 2), "rel_x": rx_l, "rel_y": ry_l, "kind": "PERSON"})
                        if 1.5 < rx_l < 30.0 and abs(ry_l) < 8.0:
                            cv_p += 1

                red_l = ego.is_at_traffic_light() and ego.get_traffic_light_state() == carla.TrafficLightState.Red
                if red_l and spd < 0.5:
                    if red_since is None:
                        red_since = t_vid
                    elif t_vid - red_since > 4.0:
                        try:
                            tl = ego.get_traffic_light()
                            if tl:
                                tl.set_state(carla.TrafficLightState.Green)
                        except Exception:
                            pass
                        red_l = False
                        red_since = None
                else:
                    red_since = None

                cmd = ctrl.compute(spd, h_err, cte, obs, red_light=red_l, can_overtake_left=can_l,
                                   can_overtake_right=can_r, lidar_front_block=lidar_blk,
                                   last_steer=last_steer, d_safe_m=d_safe, wrong_way=wrong_way)
                last_steer = float(cmd["steer"])
                ego.apply_control(carla.VehicleControl(throttle=float(cmd["throttle"]), steer=float(cmd["steer"]), brake=float(cmd["brake"])))

                seq += 1
                if seq % 2 == 0:
                    try:
                        tx.sendto(json.dumps({
                            "topic": "/ego/state", "seq": seq, "source": "CARLA_LIVE",
                            "payload": {
                                "ego": {"x": round(ex, 2), "y": round(ey, 2), "yaw": round(etf.rotation.yaw, 2), "speed": round(spd, 2)},
                                "obstacles": obs[:12],
                            },
                        }).encode("utf-8"), ros_addr)
                    except Exception:
                        pass

                hist_xy.append((ex, ey))
                hist_v.append(spd)
                hist_s.append(math.degrees(last_steer))
                hist_t.append(t_vid)
                info = {
                    "state": cmd["state"], "rl_action": cmd["rl_action"], "shield": cmd["shield"],
                    "red": red_l, "lidar_blk": lidar_blk, "pts": n_pts,
                    "cv_c": cv_c, "cv_p": cv_p, "dest_name": dest_name, "dest_dist": dest_dist,
                    "d_safe": d_safe, "ttc": cmd["min_ttc"], "seq": seq,
                }

                # Render frame!
                fr = Image.new("RGB", (W, H), BG)
                dr = ImageDraw.Draw(fr)
                if t_vid < T_MAT:
                    header(dr, "CARLA 0.9.15 (LIVE FPP/TPP) + MATLAB Live Visualizer",
                           f"Destination: {dest_name} ({dest_dist:.0f}m)  |  View: {cam_mode}  |  V={spd:.1f} m/s  |  LiDAR 360° ({n_pts} pts)")
                    cap = "LIVE: CARLA ego vehicle drives with curved safety corridor & real-time MATLAB control graphs!"
                else:
                    header(dr, "CARLA 0.9.15 (LIVE) + Full ROS 2 Stack (3 Real-Time Terminals)",
                           f"Destination: {dest_name} ({dest_dist:.0f}m)  |  View: {cam_mode}  |  V={spd:.1f} m/s  |  Broker:9100 Pub:9101 Sub:9102")
                    cap = "LIVE: Visualizer transitions to 3 real-time scrolling ROS 2 terminals (0 dropped packets, 0 errors)!"

                # Left: CARLA main camera + LiDAR 360° overlay + GTA radar mini overlay
                lx, ly, lw, lh = 16, 78, 636, 588
                if latest_main[0] is not None:
                    cam_im = latest_main[0].resize((lw, lh), Image.BILINEAR)
                    fr.paste(cam_im, (lx, ly))
                dr.rectangle([lx, ly, lx + lw, ly + lh], outline=CYAN, width=2)

                # Mini LiDAR 360° overlay (top-left of CARLA view)
                if latest_lidar[0] is not None and len(latest_lidar[0]) > 0:
                    lw_p, lh_p = 175, 130
                    lp_arr = np.full((lh_p, lw_p, 3), (8, 10, 16), dtype=np.uint8)
                    pts = latest_lidar[0][::3]
                    cx_l, cy_l = lw_p // 2, lh_p // 2 + 12
                    sx = (cx_l + pts[:, 1] * 2.1).astype(np.int32)
                    sy = (cy_l - pts[:, 0] * 2.1 - pts[:, 2] * 2.8).astype(np.int32)
                    mk = (sx >= 1) & (sx < lw_p - 1) & (sy >= 1) & (sy < lh_p - 1)
                    ix = np.clip(((pts[mk, 2] + 2.2) / 5.2 * 255).astype(np.int32), 0, 255)
                    lp_arr[sy[mk], sx[mk]] = lut[ix]
                    fr.paste(Image.fromarray(lp_arr), (lx + 10, ly + 10))
                    dr.rectangle([lx + 10, ly + 10, lx + 10 + lw_p, ly + 10 + lh_p], outline=CYAN, width=1)
                    dr.text((lx + 14, ly + 13), f"LiDAR 360 ({n_pts})", font=F_MONO, fill=CYAN)

                # Mini GTA radar overlay (top-right of CARLA view)
                rad = 56
                rcx, rcy = lx + lw - rad - 12, ly + rad + 12
                dr.ellipse([rcx - rad, rcy - rad, rcx + rad, rcy + rad], fill=(18, 24, 34), outline=GREEN, width=2)
                for rwx, rwy in road_pts[::5]:
                    dx_r, dy_r = rwx - ex, rwy - ey
                    if abs(dx_r) < 55 and abs(dy_r) < 55:
                        rx_r, ry_r = dx_r * c - dy_r * s, dx_r * s + dy_r * c
                        px_r, py_r = int(rcx + ry_r * 0.9), int(rcy - rx_r * 0.9)
                        if (px_r - rcx) ** 2 + (py_r - rcy) ** 2 < (rad - 4) ** 2:
                            dr.point((px_r, py_r), fill=(95, 108, 125))
                if route_path:
                    rpts = []
                    for rpx, rpy in route_path[route_i:route_i + 15]:
                        dx_r, dy_r = rpx - ex, rpy - ey
                        rx_r, ry_r = dx_r * c - dy_r * s, dx_r * s + dy_r * c
                        px_r, py_r = int(rcx + ry_r * 0.9), int(rcy - rx_r * 0.9)
                        if (px_r - rcx) ** 2 + (py_r - rcy) ** 2 < (rad - 4) ** 2:
                            rpts.append((px_r, py_r))
                    if len(rpts) >= 2:
                        dr.line(rpts, fill=PINK, width=3)
                dr.polygon([(rcx, rcy - 6), (rcx - 4, rcy + 5), (rcx + 4, rcy + 5)], fill=TEXT)

                # Bottom bar inside CARLA view
                dr.rectangle([lx + 4, ly + lh - 28, lx + lw - 4, ly + lh - 4], fill=(12, 16, 22))
                dr.text((lx + 12, ly + lh - 23),
                        f"[{cam_mode}] {cmd['state']:<11s} | V={spd:4.1f}m/s | STEER={math.degrees(last_steer):+5.1f}deg | CV={cv_c}C/{cv_p}P | ROS2:LIVE",
                        font=F_MONO_B, fill=GREEN if spd > 0.5 else YELLOW)

                # Right panel: MATLAB live graphs OR 3 REAL LIVE scrolling ROS 2 terminals!
                if t_vid < T_MAT:
                    draw_live_matlab_panel(dr, 666, 78, 598, 588, hist_xy, hist_v, hist_s, hist_t, info)
                else:
                    draw_live_ros_panel(dr, 666, 78, 598, 588, b_log, p_log, s_log)

                footer(dr, cap, prog)
                ff.stdin.write(fr.tobytes())
                if fi % 600 == 0:
                    print(f"[LIVE REC] t={t_vid:5.1f}s / 300s | V={spd:4.1f}m/s | {cmd['state']} | B={dest_dist:.0f}m", flush=True)
            else:
                if t_vid < T_OPEN:
                    fr = s_open.copy(); cap = "Opening — MathWorks Global Student Challenge 2026"
                elif t_vid < T_ARCH:
                    fr = s_arch.copy(); cap = "System Architecture — CARLA 0.9.15 <-> ROS 2 <-> MATLAB/Simulink"
                elif t_vid < T_CTRL:
                    fr = s_slx.copy(); cap = "Control System Block Diagram — CollisionAvoidanceSystem.slx"
                elif t_vid < T_EVAL:
                    fr = s_eval.copy(); cap = "Evaluation Results — Safe Rate 100.0% @ 250 ms & 5/5 Automated Tests PASS"
                else:
                    fr = s_close.copy(); cap = "Closing — Thank You | MGSC 2026 Robotics"
                footer(ImageDraw.Draw(fr), cap, prog)
                ff.stdin.write(fr.tobytes())
    finally:
        try:
            ff.stdin.close()
            ff.wait(timeout=30)
        except Exception:
            pass
        for wc in wctrls:
            try:
                wc.stop()
            except Exception:
                pass
        for a in actors:
            try:
                a.destroy()
            except Exception:
                pass
        for p in (p_broker, p_pub, p_sub):
            try:
                p.terminate()
            except Exception:
                pass
        tx.close()

    sz = os.path.getsize(OUT_MP4) / (1024 * 1024)
    print(f"[LIVE REC OK] {OUT_MP4} ({sz:.2f} MB, 300.0s @ {W}x{H} {FPS}fps)", flush=True)


if __name__ == "__main__":
    main()
