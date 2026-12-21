"""
MGSC 2026 Exact 5-Minute (300s) Storyboard Demo Video Generator
Exact timing requested:
  -   5 s : Opening
  -  15 s : Arsitektur Sistem
  -  10 s : Control System Block Diagram (CollisionAvoidanceSystem.slx)
  -  78 s (1.3 min) : Mobil CARLA (bergerak!) + MATLAB Live Visualizer
  - 172 s (2.87 min): Mobil CARLA (bergerak menuju tujuan B!) + ROS 2 Lengkap (3 Terminal)
  -  15 s : Hasil Evaluasi & Benchmark
  -   5 s : Penutupan
Total = 300.0 s (EXACTLY 5:00)

Uses ONLY verified high-motion ranges from results/MGSC2026_Live_5Min_Demo.mp4
so the car drives smoothly, turns, switches FPP/TPP, and reaches Destination B!
"""
import os
import subprocess
import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
RES = os.path.join(ROOT, "results")
UPLOAD_DIR = r"C:\Users\USER\.gemini\antigravity\brain\0b408db4-2f9d-4138-a259-3b9c9f3d8bee\.user_uploaded"
OUT_MP4 = os.path.join(RES, "MGSC2026_Final_5Min_Exact.mp4")
CARLA_CLIP = os.path.join(RES, "MGSC2026_Live_5Min_Demo.mp4")

W, H, FPS = 1280, 720, 20
BG = (10, 14, 20)
CARD = (20, 26, 36)
BLUE = (88, 166, 255)
GREEN = (63, 185, 80)
CYAN = (57, 197, 207)
PINK = (255, 110, 200)
TEXT = (232, 238, 245)
MUTED = (150, 162, 178)


def load_font(size, bold=False):
    for p in (
        r"C:\Windows\Fonts\segoeuib.ttf" if bold else r"C:\Windows\Fonts\segoeui.ttf",
        r"C:\Windows\Fonts\arialbd.ttf" if bold else r"C:\Windows\Fonts\arial.ttf",
    ):
        if os.path.exists(p):
            try:
                return ImageFont.truetype(p, size)
            except Exception:
                pass
    return ImageFont.load_default()


F_XL = load_font(44, True)
F_LG = load_font(28, True)
F_MD = load_font(21, True)
F_SM = load_font(17, False)
F_XS = load_font(14, False)


def header(d, title, subtitle):
    d.rectangle([0, 0, W, 74], fill=(15, 20, 30))
    d.rectangle([0, 72, W, 75], fill=BLUE)
    d.text((34, 12), title, font=F_LG, fill=TEXT)
    d.text((34, 46), subtitle, font=F_XS, fill=CYAN)
    d.text((W - 210, 24), "MGSC 2026 | ROBOTICS", font=F_XS, fill=GREEN)


def footer(d, cap, prog):
    d.rectangle([0, H - 46, W, H], fill=(15, 20, 30))
    d.text((34, H - 32), cap, font=F_SM, fill=TEXT)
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
    d.text((105, 370), "CARLA 0.9.15  <->  ROS 2 (Pub/Sub/Broker)  <->  MATLAB / Simulink", font=F_MD, fill=CYAN)
    d.text((105, 430), "Safe RL (Q-Learning)  |  CBF/TTC + Curved Travel Corridor Shield  |  Stanley  |  A* Routing", font=F_SM, fill=MUTED)
    d.text((105, 505), "GitHub: JhonsJSSimatupang/Realtime-ROS2-Autonomous-Vehicle-Safety", font=F_XS, fill=BLUE)
    return im


def slide_arch():
    im = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(im)
    header(d, "Arsitektur Sistem Closed-Loop", "CARLA 0.9.15  ->  ROS 2 Broker (:9100)  ->  MATLAB (:9105)  ->  ROS 2  ->  CARLA (:9002)")
    boxes = [
        (55, 165, 375, 515, CYAN, "CARLA 0.9.15\n(Town10HD_Opt)", [
            "- Tesla Model 3 Ego",
            "- LiDAR 32-ch 360°",
            "- ComVis RGB Camera",
            "- A* Route Planner (A->B)",
            "- GTA Radar & Map [M]",
            "- FPP/TPP Camera [V]",
        ]),
        (465, 165, 815, 515, GREEN, "ROS 2 Layer\n(Pub / Sub / Broker)", [
            "- Broker UDP :9100",
            "- Publisher UDP :9101",
            "- Subscriber UDP :9102",
            "- Latency Injection (0-250ms)",
            "- Noise & Drop Injection",
            "- Native rclpy ca_bridge",
        ]),
        (905, 165, 1225, 515, BLUE, "MATLAB / Simulink\n(R2025b)", [
            "- Safe RL (q_table 16x4)",
            "- CBF/TTC Safety Shield",
            "- Curved Travel Corridor",
            "- FOLLOW_ACC + Stanley",
            "- LiDAR + ComVis Fusion",
            "- Live Visualizer Graphs",
        ]),
    ]
    for x1, y1, x2, y2, col, t, items in boxes:
        d.rounded_rectangle([x1, y1, x2, y2], radius=14, fill=CARD, outline=col, width=3)
        d.text((x1 + 22, y1 + 20), t, font=F_MD, fill=col)
        yy = y1 + 98
        for it in items:
            d.text((x1 + 22, yy), it, font=F_SM, fill=TEXT)
            yy += 38
    d.text((388, 315), "===>", font=F_LG, fill=CYAN)
    d.text((828, 315), "===>", font=F_LG, fill=GREEN)
    d.text((310, 560), "<===   /matlab/cmd (state, steer_cmd, throttle, brake, shield)   <===", font=F_MD, fill=PINK)
    return im


def slide_full_image(path, title, sub):
    im = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(im)
    header(d, title, sub)
    pic = fit_pil(Image.open(path).convert("RGB"), W - 70, H - 155)
    px = (W - pic.width) // 2
    py = 86 + ((H - 140) - pic.height) // 2
    d.rectangle([px - 2, py - 2, px + pic.width + 2, py + pic.height + 2], outline=BLUE, width=2)
    im.paste(pic, (px, py))
    return im


def slide_eval():
    im = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(im)
    header(d, "Hasil Evaluasi & Benchmark Robustness", "Validasi Kuantitatif: Noise, Latensi hingga 250 ms, Safe RL Shield, & Automated Tests")
    chart = os.path.join(RES, "jury_comparison_chart.png")
    rl_png = os.path.join(RES, "rl_safety_shield_results.png")
    if os.path.exists(chart):
        pc = fit_pil(Image.open(chart).convert("RGB"), 590, 420)
        im.paste(pc, (35, 110))
    if os.path.exists(rl_png):
        pr = fit_pil(Image.open(rl_png).convert("RGB"), 590, 420)
        im.paste(pr, (655, 110))
    d.rounded_rectangle([35, 550, 1245, 650], radius=10, fill=CARD, outline=GREEN, width=2)
    d.text((65, 568), "Safe Rate @ 0 / 50 / 250 ms:  100.0%   |   Avg Clearance @ 250 ms:  2.73 m (min safe 1.5 m)   |   Automated Safety & A* Tests:  5 / 5 PASS", font=F_SM, fill=TEXT)
    d.text((65, 604), "Simulink CollisionAvoidanceSystem.slx:  521 Samples OK   |   Referensi: Hoffmann 2007, Vogel 2003, DTTCNet 2024, Macenski 2022, Casini 2019", font=F_XS, fill=CYAN)
    return im


def slide_closing():
    im = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(im)
    d.rectangle([120, 140, W - 120, H - 140], fill=CARD, outline=GREEN, width=3)
    d.text((280, 225), "TERIMA KASIH", font=F_XL, fill=GREEN)
    d.text((200, 305), "Real-Time ROS 2 Autonomous Vehicle Safety System", font=F_LG, fill=TEXT)
    d.text((240, 370), "MathWorks Global Student Challenge 2026 — Robotics", font=F_MD, fill=CYAN)
    d.text((230, 440), "GitHub: JhonsJSSimatupang/Realtime-ROS2-Autonomous-Vehicle-Safety", font=F_SM, fill=BLUE)
    return im


def write_still(proc, img, secs, cap, idx, total):
    n = int(round(secs * FPS))
    for i in range(n):
        fr = img.copy()
        d = ImageDraw.Draw(fr)
        footer(d, cap, (idx + i) / float(max(1, total)))
        proc.stdin.write(fr.tobytes())
    return idx + n


def extract_moving_frames(ranges):
    """Collect frames ONLY from high-motion ranges of CARLA_CLIP (skips stopped red-light segments)."""
    cap_cv = cv2.VideoCapture(CARLA_CLIP)
    src_fps = cap_cv.get(cv2.CAP_PROP_FPS) or 20.0
    frames = []
    for s0, s1 in ranges:
        cap_cv.set(cv2.CAP_PROP_POS_FRAMES, int(s0 * src_fps))
        count = int((s1 - s0) * src_fps)
        for _ in range(count):
            ok, f = cap_cv.read()
            if not ok:
                break
            frames.append(f)
    cap_cv.release()
    return frames


def write_split_frames(proc, moving_frames, right_img, title, sub, cap, secs, idx, total):
    n_out = int(round(secs * FPS))
    bg = Image.new("RGB", (W, H), BG)
    bd = ImageDraw.Draw(bg)
    header(bd, title, sub)
    rp = fit_pil(right_img, 580, 540)
    rx = 665 + (580 - rp.width) // 2
    ry = 95 + (540 - rp.height) // 2
    bd.rectangle([rx - 2, ry - 2, rx + rp.width + 2, ry + rp.height + 2], outline=GREEN, width=2)
    bg.paste(rp, (rx, ry))

    m = len(moving_frames)
    for i in range(n_out):
        frame = moving_frames[i % m]
        fr = bg.copy()
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        cl = fit_pil(Image.fromarray(rgb), 615, 540)
        cx = 28 + (615 - cl.width) // 2
        cy = 95 + (540 - cl.height) // 2
        fr.paste(cl, (cx, cy))
        d = ImageDraw.Draw(fr)
        d.rectangle([cx - 2, cy - 2, cx + cl.width + 2, cy + cl.height + 2], outline=CYAN, width=2)
        footer(d, cap, (idx + i) / float(max(1, total)))
        proc.stdin.write(fr.tobytes())
    return idx + n_out


def main():
    slx_png = os.path.join(RES, "simulink_block_diagram.png")
    matlab_dash = os.path.join(RES, "matlab_live_dashboard_snapshot.png")
    ros2_3term = os.path.join(UPLOAD_DIR, "media_1797755743452_a768f7f6.png")

    # EXACT requested durations = 300.0 s (5:00)
    d_open  = 5.0
    d_arch  = 15.0
    d_ctrl  = 10.0
    d_mat   = 78.0   # 1.3 menit: CARLA bergerak + MATLAB Visualizer
    d_ros   = 172.0  # Sisanya: CARLA bergerak menuju tujuan + ROS 2 Lengkap
    d_eval  = 15.0
    d_close = 5.0
    total = int(round((d_open + d_arch + d_ctrl + d_mat + d_ros + d_eval + d_close) * FPS))

    print(f"[PLAN] Total = {total/FPS:.1f}s (5+{d_arch:.0f}+{d_ctrl:.0f}+{d_mat:.0f}+{d_ros:.0f}+{d_eval:.0f}+{d_close:.0f})", flush=True)
    # Verified high-motion ranges from MGSC2026_Live_5Min_Demo.mp4 (skips stopped frames!)
    frames_mat = extract_moving_frames([(30.0, 95.0), (118.0, 145.0)])
    frames_ros = extract_moving_frames([(115.0, 172.0), (205.0, 290.0)])
    print(f"[FRAMES] mat={len(frames_mat)}, ros={len(frames_ros)}", flush=True)

    proc = subprocess.Popen([
        r"C:\msys64\ucrt64\bin\ffmpeg.exe", "-y",
        "-f", "rawvideo", "-vcodec", "rawvideo",
        "-s", f"{W}x{H}", "-pix_fmt", "rgb24", "-r", str(FPS),
        "-i", "-",
        "-c:v", "libx264", "-pix_fmt", "yuv420p", "-preset", "veryfast", "-crf", "24",
        "-movflags", "+faststart", OUT_MP4,
    ], stdin=subprocess.PIPE, stderr=subprocess.PIPE)

    idx = 0
    idx = write_still(proc, slide_opening(), d_open, "Opening — MathWorks Global Student Challenge 2026", idx, total)
    idx = write_still(proc, slide_arch(), d_arch, "Arsitektur Sistem — CARLA 0.9.15 <-> ROS 2 <-> MATLAB/Simulink", idx, total)
    idx = write_still(proc, slide_full_image(
        slx_png,
        "Control System Block Diagram (CollisionAvoidanceSystem.slx)",
        "LiDAR + ComVis  ->  Sensor Fusion  ->  Safety Shield + Stanley  ->  ROS 2 Delay (z^-1)  ->  Bicycle Model"
    ), d_ctrl, "Blok Diagram Kontrol Simulink (StartFcn/StopFcn terhubung ke 3 terminal ROS 2)", idx, total)
    idx = write_split_frames(
        proc, frames_mat, Image.open(matlab_dash).convert("RGB"),
        "CARLA 0.9.15 (Bergerak Live) + MATLAB Live Visualizer",
        "Kiri: CARLA HUD (FPP/TPP, LiDAR 360°, ComVis, GTA Radar [M])  |  Kanan: MATLAB 5-Panel Dashboard",
        "Mobil CARLA melaju bersama visualisasi MATLAB (Speed, Steer, Clearance Margin, Safe RL Shield)",
        d_mat, idx, total,
    )
    idx = write_split_frames(
        proc, frames_ros, Image.open(ros2_3term).convert("RGB"),
        "CARLA 0.9.15 (Menuju Tujuan B) + ROS 2 Lengkap (3 Terminal)",
        "Broker (:9100 hijau)  |  Publisher (:9101 biru)  |  Subscriber (:9102 kuning)  |  DROPPED=0",
        "Mobil bergerak menuju tujuan B dengan komunikasi live /ego/state & /vehicle/cmd di 3 terminal ROS 2",
        d_ros, idx, total,
    )
    idx = write_still(proc, slide_eval(), d_eval, "Hasil Evaluasi — Safe Rate 100.0% @ 250 ms & 5/5 Automated Safety Tests PASSED", idx, total)
    idx = write_still(proc, slide_closing(), d_close, "Penutupan — Terima Kasih | MGSC 2026 Robotics", idx, total)

    proc.stdin.close()
    err = proc.stderr.read().decode("utf-8", errors="ignore")
    proc.wait()
    if proc.returncode != 0:
        raise RuntimeError(err[-500:])
    sz = os.path.getsize(OUT_MP4) / (1024 * 1024)
    print(f"[EXACT 5MIN OK] {OUT_MP4} ({sz:.2f} MB, {total/FPS:.1f}s @ {W}x{H} {FPS}fps)")


if __name__ == "__main__":
    main()
