"""
MGSC 2026 Final Storyboard Demo Video Generator
Follows the exact requested 4-act sequence:
  1. Arsitektur Sistem (CARLA <-> ROS 2 <-> MATLAB/Simulink)
  2. MATLAB Full Control Block Diagram (CollisionAvoidanceSystem.slx)
  3. CARLA (Live Moving!) + MATLAB Live Visualizer
  4. Visualizer hides -> FULL ROS 2 (Broker + Publisher + Subscriber) + CARLA stays!
  5. Verified Metrics & Paper References

Outputs: results/MGSC2026_Final_Storyboard_Demo.mp4 (1280x720, 24 FPS, H.264 yuv420p)
"""
import os
import subprocess
import cv2
from PIL import Image, ImageDraw, ImageFont

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
RES = os.path.join(ROOT, "results")
UPLOAD_DIR = r"C:\Users\USER\.gemini\antigravity\brain\0b408db4-2f9d-4138-a259-3b9c9f3d8bee\.user_uploaded"
OUT_MP4 = os.path.join(RES, "MGSC2026_Final_5Min_Storyboard.mp4")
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


def slide_title():
    im = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(im)
    d.rectangle([60, 110, W - 60, H - 110], fill=CARD, outline=BLUE, width=3)
    d.text((105, 175), "MATHWORKS GLOBAL STUDENT CHALLENGE 2026", font=F_MD, fill=GREEN)
    d.text((105, 228), "Real-Time ROS 2 Autonomous\nVehicle Safety System", font=F_XL, fill=TEXT)
    d.text((105, 370), "Closed-Loop:  CARLA 0.9.15  <->  ROS 2 (Pub/Sub/Broker)  <->  MATLAB / Simulink", font=F_MD, fill=CYAN)
    d.text((105, 428), "Safe RL (Q-Learning)  |  CBF/TTC + Curved Travel Corridor Shield  |  Stanley Control  |  A* Routing", font=F_SM, fill=MUTED)
    d.text((105, 505), "GitHub: JhonsJSSimatupang/Realtime-ROS2-Autonomous-Vehicle-Safety", font=F_XS, fill=BLUE)
    return im


def slide_arch():
    im = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(im)
    header(d, "1. Arsitektur Sistem Closed-Loop", "CARLA 0.9.15  ->  ROS 2 Broker (:9100)  ->  MATLAB (:9105)  ->  ROS 2  ->  CARLA (:9002)")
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


def slide_closing():
    im = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(im)
    header(d, "5. Hasil Benchmark & Referensi Paper", "MathWorks Global Student Challenge 2026 — Robotics")
    chart = os.path.join(RES, "jury_comparison_chart.png")
    if os.path.exists(chart):
        pc = fit_pil(Image.open(chart).convert("RGB"), 640, 440)
        im.paste(pc, (40, 120))
    d.rounded_rectangle([710, 120, 1240, 560], radius=12, fill=CARD, outline=GREEN, width=3)
    d.text((738, 145), "HASIL TERVERIFIKASI", font=F_MD, fill=GREEN)
    lines = [
        "Safe Rate @ 0/50/250 ms : 100.0%",
        "Avg Clearance @ 250 ms  : 2.73 m",
        "Safety & A* Unit Tests  : 5 / 5 PASS",
        "Curved Safety Corridor  : ACTIVE",
        "Simulink Samples Logged : 521 OK",
        "",
        "REFERENSI PAPER:",
        "- Hoffmann et al. (IEEE ACC 2007)",
        "- Vogel (2003) & DTTCNet (2024)",
        "- Macenski et al. (Sci. Rob. 2022)",
        "- Casini et al. (ECRTS 2019)",
    ]
    y = 195
    for ln in lines:
        d.text((738, y), ln, font=F_SM, fill=TEXT if not ln.startswith("REF") else BLUE)
        y += 30
    return im


def write_still(proc, img, secs, cap, idx, total):
    n = int(secs * FPS)
    for i in range(n):
        fr = img.copy()
        d = ImageDraw.Draw(fr)
        footer(d, cap, (idx + i) / float(max(1, total)))
        proc.stdin.write(fr.tobytes())
    return idx + n


def write_split_carla(proc, right_img, title, sub, cap, start_sec, dur_sec, idx, total):
    """Plays real moving CARLA video frames on the LEFT + right_img (MATLAB or ROS2) on the RIGHT."""
    cap_cv = cv2.VideoCapture(CARLA_CLIP)
    src_fps = cap_cv.get(cv2.CAP_PROP_FPS) or 20.0
    n_out = int(dur_sec * FPS)
    cap_cv.set(cv2.CAP_PROP_POS_FRAMES, int(start_sec * src_fps))

    # Pre-render static background + right panel once for blazing speed!
    bg = Image.new("RGB", (W, H), BG)
    bd = ImageDraw.Draw(bg)
    header(bd, title, sub)
    rp = fit_pil(right_img, 580, 540)
    rx = 665 + (580 - rp.width) // 2
    ry = 95 + (540 - rp.height) // 2
    bd.rectangle([rx - 2, ry - 2, rx + rp.width + 2, ry + rp.height + 2], outline=GREEN, width=2)
    bg.paste(rp, (rx, ry))

    for i in range(n_out):
        ok, frame = cap_cv.read()
        if not ok:
            cap_cv.set(cv2.CAP_PROP_POS_FRAMES, int(30.0 * src_fps))
            ok, frame = cap_cv.read()
        fr = bg.copy()
        if ok:
            rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            cl = fit_pil(Image.fromarray(rgb), 615, 540)
            cx = 28 + (615 - cl.width) // 2
            cy = 95 + (540 - cl.height) // 2
            fr.paste(cl, (cx, cy))
            d_box = ImageDraw.Draw(fr)
            d_box.rectangle([cx - 2, cy - 2, cx + cl.width + 2, cy + cl.height + 2], outline=CYAN, width=2)
        d = ImageDraw.Draw(fr)
        footer(d, cap, (idx + i) / float(max(1, total)))
        proc.stdin.write(fr.tobytes())
    cap_cv.release()
    return idx + n_out


def main():
    slx_png = os.path.join(RES, "simulink_block_diagram.png")
    matlab_dash = os.path.join(RES, "matlab_live_dashboard_snapshot.png")
    ros2_3term = os.path.join(UPLOAD_DIR, "media_1797755743452_a768f7f6.png")

    d1, d2, d3, d4, d5, d6 = 8.0, 12.0, 25.0, 110.0, 125.0, 20.0
    total = int((d1 + d2 + d3 + d4 + d5 + d6) * FPS)  # EXACTLY 300.0 s (5:00)!

    proc = subprocess.Popen([
        r"C:\msys64\ucrt64\bin\ffmpeg.exe", "-y",
        "-f", "rawvideo", "-vcodec", "rawvideo",
        "-s", f"{W}x{H}", "-pix_fmt", "rgb24", "-r", str(FPS),
        "-i", "-",
        "-c:v", "libx264", "-pix_fmt", "yuv420p", "-preset", "veryfast", "-crf", "23",
        "-movflags", "+faststart", OUT_MP4,
    ], stdin=subprocess.PIPE, stderr=subprocess.PIPE)

    idx = 0
    # 1. Title + Arsitektur
    idx = write_still(proc, slide_title(), d1, "MathWorks Global Student Challenge 2026 — Robotics", idx, total)
    idx = write_still(proc, slide_arch(), d2, "Act 1: Arsitektur Closed-Loop CARLA <-> ROS 2 <-> MATLAB/Simulink", idx, total)
    # 2. Full Simulink Control Block Diagram
    idx = write_still(proc, slide_full_image(
        slx_png,
        "2. MATLAB / Simulink — Full Control System Block Diagram",
        "LiDAR + ComVis  ->  Sensor Fusion  ->  Safety Shield + Stanley  ->  ROS 2 Delay (z^-1)  ->  Bicycle Model"
    ), d3, "Act 2: Blok diagram lengkap CollisionAvoidanceSystem.slx (StartFcn/StopFcn ke 3 terminal ROS 2)", idx, total)
    # 3. CARLA (Live Moving!) + MATLAB Visualizer
    idx = write_split_carla(
        proc, Image.open(matlab_dash).convert("RGB"),
        "3. CARLA 0.9.15 (Live) + MATLAB Control Visualizer",
        "Kiri: CARLA HUD (LiDAR 360° + ComVis + GTA Radar [M] + A* Route)  |  Kanan: MATLAB 5-Panel Live Dashboard",
        "Act 3: CARLA berjalan live berdampingan dengan MATLAB Visualizer (Speed, Steer, Clearance, Safe RL)",
        start_sec=28.0, dur_sec=d4, idx=idx, total=total,
    )
    # 4. Visualizer hilang -> ROS 2 Lengkap (Broker + Pub + Sub) + CARLA tetap ada!
    idx = write_split_carla(
        proc, Image.open(ros2_3term).convert("RGB"),
        "4. CARLA 0.9.15 (Tetap Aktif) + ROS 2 Lengkap (3 Terminal)",
        "Visualizer berganti ke ROS 2: Broker (:9100 hijau)  |  Publisher (:9101 biru)  |  Subscriber (:9102 kuning)",
        "Act 4: Komunikasi real-time /ego/state & /vehicle/cmd aktif di 3 terminal ROS 2 (DROPPED=0)",
        start_sec=138.0, dur_sec=d5, idx=idx, total=total,
    )
    # 5. Closing Results & References
    idx = write_still(proc, slide_closing(), d6, "Act 5: Terima kasih — Safe Rate 100.0% @ 250 ms & 5/5 Automated Tests PASSED", idx, total)

    proc.stdin.close()
    err = proc.stderr.read().decode("utf-8", errors="ignore")
    proc.wait()
    if proc.returncode != 0:
        raise RuntimeError(err[-500:])
    sz = os.path.getsize(OUT_MP4) / (1024 * 1024)
    print(f"[STORYBOARD VIDEO OK] {OUT_MP4} ({sz:.2f} MB, {total/FPS:.1f}s @ {W}x{H} {FPS}fps)")


if __name__ == "__main__":
    main()
