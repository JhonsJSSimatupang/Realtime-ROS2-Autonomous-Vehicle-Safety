"""
MGSC 2026 Submission Demo Video Generator
Produces results/MGSC2026_Submission_Demo.mp4 (1280x720, 24 FPS, H.264 yuv420p)
combining live CARLA closed-loop screenshots, animated overtake GIF, upgraded
Simulink block diagram, MATLAB dashboard, jury metrics, and paper citations.
"""
import os
import subprocess
import tempfile
import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
RES = os.path.join(ROOT, "results")
UPLOAD_DIR = r"C:\Users\USER\.gemini\antigravity\brain\0b408db4-2f9d-4138-a259-3b9c9f3d8bee\.user_uploaded"
OUT_MP4 = os.path.join(RES, "MGSC2026_Submission_Demo.mp4")

W, H, FPS = 1280, 720, 24
BG = (10, 14, 20)
CARD = (20, 26, 36)
BLUE = (88, 166, 255)
GREEN = (63, 185, 80)
CYAN = (57, 197, 207)
PINK = (255, 110, 200)
TEXT = (232, 238, 245)
MUTED = (150, 162, 178)


def load_font(size, bold=False):
    candidates = [
        r"C:\Windows\Fonts\segoeuib.ttf" if bold else r"C:\Windows\Fonts\segoeui.ttf",
        r"C:\Windows\Fonts\arialbd.ttf" if bold else r"C:\Windows\Fonts\arial.ttf",
        r"C:\Windows\Fonts\consolab.ttf" if bold else r"C:\Windows\Fonts\consola.ttf",
    ]
    for p in candidates:
        if os.path.exists(p):
            try:
                return ImageFont.truetype(p, size)
            except Exception:
                pass
    return ImageFont.load_default()


F_XL = load_font(46, True)
F_LG = load_font(30, True)
F_MD = load_font(22, True)
F_SM = load_font(18, False)
F_XS = load_font(15, False)


def draw_header(draw, title, subtitle):
    draw.rectangle([0, 0, W, 82], fill=(15, 20, 30))
    draw.rectangle([0, 80, W, 83], fill=BLUE)
    draw.text((40, 16), title, font=F_LG, fill=TEXT)
    draw.text((40, 52), subtitle, font=F_XS, fill=CYAN)
    draw.text((W - 220, 26), "MGSC 2026 | ROBOTICS", font=F_XS, fill=GREEN)


def draw_footer(draw, caption, progress):
    draw.rectangle([0, H - 52, W, H], fill=(15, 20, 30))
    draw.text((40, H - 36), caption, font=F_SM, fill=TEXT)
    bar_w = int(W * max(0.0, min(1.0, progress)))
    draw.rectangle([0, H - 4, bar_w, H], fill=BLUE)


def fit_image(path, max_w, max_h):
    im = Image.open(path).convert("RGB")
    iw, ih = im.size
    scale = min(max_w / float(iw), max_h / float(ih))
    nw, nh = max(1, int(iw * scale)), max(1, int(ih * scale))
    return im.resize((nw, nh), Image.LANCZOS)


def make_title_card():
    im = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(im)
    d.rectangle([60, 120, W - 60, H - 120], fill=CARD, outline=BLUE, width=3)
    d.text((110, 185), "MATHWORKS GLOBAL STUDENT CHALLENGE 2026", font=F_MD, fill=GREEN)
    d.text((110, 240), "Real-Time ROS 2 Autonomous\nVehicle Safety System", font=F_XL, fill=TEXT)
    d.text((110, 385), "Closed-Loop CARLA 0.9.15  <->  ROS 2 (Pub/Sub/Broker)  <->  MATLAB / Simulink", font=F_MD, fill=CYAN)
    d.text((110, 445), "Safe RL (Q-Learning)  |  CBF/TTC + Direction-of-Travel Safety Shield  |  Stanley Control", font=F_SM, fill=MUTED)
    d.text((110, 520), "GitHub: JhonsJSSimatupang/Realtime-ROS2-Autonomous-Vehicle-Safety", font=F_XS, fill=BLUE)
    return im


def make_arch_card():
    im = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(im)
    draw_header(d, "1. Closed-Loop System Architecture", "CARLA 0.9.15  ->  ROS 2 Broker (:9100)  ->  MATLAB (:9105)  ->  ROS 2  ->  CARLA (:9002)")
    boxes = [
        (60, 190, 380, 530, CYAN, "CARLA 0.9.15\n(Town10HD_Opt)", [
            "- Tesla Model 3 Ego",
            "- LiDAR 32-ch 360°",
            "- ComVis RGB Camera",
            "- A* Route Planner (A->B)",
            "- GTA Radar & Map [M]",
            "- FPP/TPP Camera [V]",
        ]),
        (465, 190, 815, 530, GREEN, "ROS 2 Layer\n(Pub / Sub / Broker)", [
            "- Broker UDP :9100",
            "- Publisher UDP :9101",
            "- Subscriber UDP :9102",
            "- Latency Injection (0-250ms)",
            "- Noise & Drop Injection",
            "- Native rclpy ca_bridge",
        ]),
        (900, 190, 1220, 530, BLUE, "MATLAB / Simulink\n(R2025b)", [
            "- Safe RL (q_table 16x4)",
            "- CBF/TTC Safety Shield",
            "- Curved Travel Corridor",
            "- FOLLOW_ACC + Stanley",
            "- LiDAR + ComVis Fusion",
            "- Live Telemetry Graphs",
        ]),
    ]
    for x1, y1, x2, y2, col, title, items in boxes:
        d.rounded_rectangle([x1, y1, x2, y2], radius=14, fill=CARD, outline=col, width=3)
        d.text((x1 + 22, y1 + 22), title, font=F_MD, fill=col)
        yy = y1 + 100
        for it in items:
            d.text((x1 + 22, yy), it, font=F_SM, fill=TEXT)
            yy += 38
    # Arrows
    d.text((390, 330), "===>", font=F_LG, fill=CYAN)
    d.text((825, 330), "===>", font=F_LG, fill=GREEN)
    d.text((390, 565), "<===   /matlab/cmd (steer, throttle, brake, state, shield)   <===", font=F_MD, fill=PINK)
    return im


def make_image_slide(img_path, title, subtitle):
    im = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(im)
    draw_header(d, title, subtitle)
    pic = fit_image(img_path, W - 80, H - 170)
    px = (W - pic.width) // 2
    py = 96 + ((H - 165) - pic.height) // 2
    d.rectangle([px - 3, py - 3, px + pic.width + 3, py + pic.height + 3], outline=BLUE, width=2)
    im.paste(pic, (px, py))
    return im


def make_dual_slide(p1, p2, title, subtitle):
    im = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(im)
    draw_header(d, title, subtitle)
    a = fit_image(p1, (W - 110) // 2, H - 175)
    b = fit_image(p2, (W - 110) // 2, H - 175)
    ay = 98 + ((H - 165) - a.height) // 2
    by = 98 + ((H - 165) - b.height) // 2
    im.paste(a, (40, ay))
    im.paste(b, (W // 2 + 15, by))
    return im


def make_summary_card():
    im = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(im)
    draw_header(d, "Verified Results & Scientific Grounding", "MathWorks Global Student Challenge 2026 — Robotics")
    d.rounded_rectangle([60, 120, 620, 590], radius=12, fill=CARD, outline=GREEN, width=3)
    d.text((90, 145), "KEY VERIFIED METRICS", font=F_MD, fill=GREEN)
    stats = [
        "Safe Rate @ 0 / 50 / 250 ms  :  100.0%",
        "Avg Clearance @ 250 ms       :  2.73 m  (min safe 1.5 m)",
        "Baseline Clearance @ 250 ms  :  2.98 m  (PASS)",
        "Automated Safety & A* Tests  :  5 / 5 PASSED",
        "Curved Swept-Path Corridor   :  ACTIVE (CARLA + MATLAB)",
        "Wrong-Way Brake Override     :  ACTIVE",
    ]
    y = 205
    for s in stats:
        d.text((90, y), s, font=F_SM, fill=TEXT)
        y += 56

    d.rounded_rectangle([660, 120, 1220, 590], radius=12, fill=CARD, outline=BLUE, width=3)
    d.text((690, 145), "VERIFIED PAPER REFERENCES", font=F_MD, fill=BLUE)
    refs = [
        "1. Hoffmann et al. (IEEE ACC 2007)\n   Stanley Lateral Controller",
        "2. Vogel (2003) & DTTCNet (IEEE TMC 2024)\n   Time-to-Collision (TTC) Risk Assessment",
        "3. Macenski et al. (Science Robotics 2022)\n   ROS 2 Architecture & DDS",
        "4. Casini et al. (ECRTS 2019)\n   Response-Time Analysis for ROS 2 Chains",
        "5. Safe RL + CBF Safety Filters\n   Formal Safety Shield for Q-Learning",
    ]
    y = 205
    for r in refs:
        d.text((690, y), r, font=F_SM, fill=TEXT)
        y += 72
    return im


def write_frames(ffmpeg_proc, img, n_frames, caption, frame_idx, total_frames):
    for i in range(n_frames):
        fr = img.copy()
        d = ImageDraw.Draw(fr)
        draw_footer(d, caption, (frame_idx + i) / float(max(1, total_frames)))
        ffmpeg_proc.stdin.write(fr.tobytes())
    return frame_idx + n_frames


def main():
    segments = []
    # 1) Title
    segments.append(("still", make_title_card(), 5.0, "MGSC 2026 — Real-Time ROS 2 Autonomous Vehicle Safety"))
    # 2) Architecture
    segments.append(("still", make_arch_card(), 6.0, "Closed-loop: CARLA 0.9.15 <-> ROS 2 Broker (:9100) <-> MATLAB/Simulink (:9105)"))
    # 3) Live CARLA Screenshots (if present)
    carla_shot1 = os.path.join(UPLOAD_DIR, "media_1797756816470_bc543411.jpg")
    carla_shot2 = os.path.join(UPLOAD_DIR, "media_1797756320890_ebd0034f.jpg")
    if os.path.exists(carla_shot1):
        segments.append(("still", make_image_slide(
            carla_shot1,
            "2. Live Closed-Loop: CARLA + LiDAR 360° + ComVis + MATLAB",
            "Full 360° LiDAR (14,572 pts)  |  GTA Radar & Pink Route  |  ComVis (3 Cars, 5 Persons)  |  CTRL: MATLAB->ROS2"
        ), 6.0, "MATLAB controls Tesla Model 3 live over ROS 2 with curved safety corridor & ComVis detections"))
    if os.path.exists(carla_shot2):
        segments.append(("still", make_image_slide(
            carla_shot2,
            "3. Smooth Autonomous Driving & Multi-Class Perception",
            "Cruise Home (7.6 m/s)  |  ComVis: 4 Cars (Green) + 3 Persons (Yellow)  |  A* Navigation to Destination B"
        ), 5.0, "Real-time vehicle tracking & pedestrian safety in CARLA Town10HD_Opt"))
    # 4) Animated Overtake GIF
    gif_path = os.path.join(RES, "overtake_live_demo.gif")
    gif_frames = []
    if os.path.exists(gif_path):
        g = Image.open(gif_path)
        for fi in range(min(g.n_frames, 120)):
            g.seek(fi)
            base = Image.new("RGB", (W, H), BG)
            d = ImageDraw.Draw(base)
            draw_header(d, "4. Live Overtake & Collision Avoidance Animation", "3-Tier Decision Planner + Stanley Lateral Control + Safety Margin Verification")
            fr = g.convert("RGB")
            scale = min((W - 80) / float(fr.width), (H - 170) / float(fr.height))
            nw, nh = int(fr.width * scale), int(fr.height * scale)
            fr = fr.resize((nw, nh), Image.LANCZOS)
            px, py = (W - nw) // 2, 96 + ((H - 165) - nh) // 2
            d.rectangle([px - 3, py - 3, px + nw + 3, py + nh + 3], outline=CYAN, width=2)
            base.paste(fr, (px, py))
            gif_frames.append(base)
    if gif_frames:
        segments.append(("gif", gif_frames, 8.0, "Autonomous overtaking & return-to-lane trajectory with zero collisions"))
    # 5) Simulink Block Diagram
    slx_png = os.path.join(RES, "simulink_block_diagram.png")
    if os.path.exists(slx_png):
        segments.append(("still", make_image_slide(
            slx_png,
            "5. Simulink Block Diagram (CollisionAvoidanceSystem.slx)",
            "LiDAR + ComVis  ->  Sensor Fusion  ->  Safety Shield + Stanley  ->  ROS 2 Delay (z^-1)  ->  Bicycle Model"
        ), 6.0, "Auto-connected to 3 ROS 2 CMD terminals via StartFcn / StopFcn callbacks"))
    # 6) MATLAB Live Dashboard
    dash_png = os.path.join(RES, "matlab_live_dashboard_snapshot.png")
    if os.path.exists(dash_png):
        segments.append(("still", make_image_slide(
            dash_png,
            "6. MATLAB 5-Panel Live Control Dashboard",
            "Top-Down Road View  |  Speed Tracking  |  Stanley Steering  |  Clearance Margin  |  Safe RL Shield State"
        ), 5.0, "Full visual proof of real-time stability under noise & communication delay"))
    # 7) Jury Benchmarks & RL Safety Shield
    j_png = os.path.join(RES, "jury_comparison_chart.png")
    rl_png = os.path.join(RES, "rl_safety_shield_results.png")
    if os.path.exists(j_png) and os.path.exists(rl_png):
        segments.append(("still", make_dual_slide(
            j_png, rl_png,
            "7. Robustness Benchmarks (0 / 50 / 250 ms Latency)",
            "Safe Rate = 100.0% @ 250 ms Latency  |  Avg Clearance = 2.73 m (above 1.5 m safety threshold)"
        ), 6.0, "Safety Shield guarantees zero collisions even under severe 250 ms ROS 2 delay"))
    # 8) Summary & References
    segments.append(("still", make_summary_card(), 6.0, "Thank You! Ready for MathWorks Global Student Challenge 2026"))

    total_frames = sum(int(s[2] * FPS) for s in segments)
    cmd = [
        r"C:\msys64\ucrt64\bin\ffmpeg.exe", "-y",
        "-f", "rawvideo", "-vcodec", "rawvideo",
        "-s", f"{W}x{H}", "-pix_fmt", "rgb24", "-r", str(FPS),
        "-i", "-",
        "-c:v", "libx264", "-pix_fmt", "yuv420p", "-preset", "medium", "-crf", "22",
        "-movflags", "+faststart",
        OUT_MP4,
    ]
    proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stderr=subprocess.PIPE)
    fidx = 0
    for kind, payload, dur, cap in segments:
        nf = int(dur * FPS)
        if kind == "still":
            fidx = write_frames(proc, payload, nf, cap, fidx, total_frames)
        else:
            for i in range(nf):
                fr = payload[int(i * len(payload) / float(nf))].copy()
                d = ImageDraw.Draw(fr)
                draw_footer(d, cap, (fidx + i) / float(max(1, total_frames)))
                proc.stdin.write(fr.tobytes())
            fidx += nf
    proc.stdin.close()
    err = proc.stderr.read().decode("utf-8", errors="ignore")
    proc.wait()
    if proc.returncode != 0:
        raise RuntimeError(f"ffmpeg failed ({proc.returncode}): {err[-500:]}")
    sz_mb = os.path.getsize(OUT_MP4) / (1024 * 1024)
    print(f"[VIDEO OK] {OUT_MP4} ({sz_mb:.2f} MB, {total_frames/FPS:.1f}s @ {W}x{H} {FPS}fps)")


if __name__ == "__main__":
    main()
