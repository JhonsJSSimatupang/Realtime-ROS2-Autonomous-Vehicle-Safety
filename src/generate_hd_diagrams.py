"""
Generate ultra-crisp HD (2400x1350, DPI=220) engineering diagrams for README & Final Report:
  1. results/system_architecture_hd.png
  2. results/control_pipeline_hd.png
"""
import os
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
RES = os.path.join(ROOT, "results")
os.makedirs(RES, exist_ok=True)


def box(ax, x, y, w, h, title, lines, fc="#161b22", ec="#58a6ff", title_c="#58a6ff", fs_t=11, fs_b=8.5):
    p = FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.008,rounding_size=0.018",
                       facecolor=fc, edgecolor=ec, linewidth=2.2)
    ax.add_patch(p)
    ax.text(x + w / 2, y + h - 0.025, title, color=title_c, fontsize=fs_t, fontweight="bold", ha="center", va="top")
    ax.text(x + 0.018, y + h - 0.072, "\n".join(lines), color="#e6edf3", fontsize=fs_b,
            ha="left", va="top", linespacing=1.35, family="monospace")


def arrow(ax, x1, y1, x2, y2, label="", color="#39c5cf", rad=0.0, ly_off=0.025):
    ar = FancyArrowPatch((x1, y1), (x2, y2),
                         connectionstyle=f"arc3,rad={rad}",
                         arrowstyle="-|>,head_length=8,head_width=5",
                         color=color, linewidth=2.4)
    ax.add_patch(ar)
    if label:
        mx, my = (x1 + x2) / 2, (y1 + y2) / 2 + ly_off
        ax.text(mx, my, label, color=color, fontsize=8.5, fontweight="bold", ha="center", va="center",
                bbox=dict(boxstyle="round,pad=0.22", facecolor="#0d1117", edgecolor=color, linewidth=1.0))


def make_system_arch():
    fig = plt.figure(figsize=(12, 6.75), dpi=200, facecolor="#0d1117")
    ax = fig.add_axes([0, 0, 1, 1], facecolor="#0d1117")
    ax.set_xlim(0, 1); ax.set_ylim(0, 1); ax.axis("off")

    ax.text(0.5, 0.945, "REAL-TIME CLOSED-LOOP SYSTEM ARCHITECTURE (MGSC 2026)",
            color="#58a6ff", fontsize=17, fontweight="bold", ha="center")
    ax.text(0.5, 0.905, "CARLA 0.9.15 (Town10HD_Opt)   <-->   ROS 2 Layer (Pub / Sub / Broker)   <-->   MATLAB & Simulink R2025b",
            color="#8b949e", fontsize=10, ha="center")

    # Outer zone frames
    zones = [
        (0.03, 0.20, 0.27, 0.65, "#39c5cf", "1. CARLA 0.9.15 SIMULATOR"),
        (0.36, 0.20, 0.28, 0.65, "#3fb950", "2. ROS 2 COMMUNICATION"),
        (0.70, 0.20, 0.27, 0.65, "#58a6ff", "3. MATLAB & SIMULINK"),
    ]
    for zx, zy, zw, zh, zc, zt in zones:
        zp = FancyBboxPatch((zx, zy), zw, zh, boxstyle="round,pad=0.01,rounding_size=0.02",
                            facecolor="#0f151e", edgecolor=zc, linewidth=1.8, linestyle="--")
        ax.add_patch(zp)
        ax.text(zx + zw / 2, zy + zh - 0.015, zt, color=zc, fontsize=10, fontweight="bold", ha="center", va="top")

    # CARLA boxes
    box(ax, 0.05, 0.60, 0.23, 0.19, "Sensors & World",
        ["• Tesla Model 3 Ego", "• 32-ch 360° LiDAR", "• ComVis RGB 320x180", "• NPC Cars & 18 Walkers"], ec="#39c5cf", title_c="#39c5cf")
    box(ax, 0.05, 0.39, 0.23, 0.18, "A* Route & HUD",
        ["• A* Planner (A -> B)", "• GTA Radar + Map [M]", "• FPP / TPP Cam [V]", "• Curved Arc Overlay"], ec="#39c5cf", title_c="#39c5cf")
    box(ax, 0.05, 0.23, 0.23, 0.13, "UDP Bridge RX :9002",
        ["• carla_mgsc_app.py", "• Applies VehicleControl"], ec="#39c5cf", title_c="#39c5cf", fs_b=8.0)

    # ROS 2 boxes
    box(ax, 0.38, 0.56, 0.24, 0.23, "ROS 2 Broker :9100",
        ["• term_broker.py", "• Latency (0-250 ms)", "• Packet Drop (0-20%)", "• Jitter & Burst Drop", "• /matlab/hello ACK"], ec="#3fb950", title_c="#3fb950")
    box(ax, 0.38, 0.39, 0.24, 0.13, "Publisher :9101",
        ["• term_publisher.py", "• Noise Injection"], ec="#39c5cf", title_c="#39c5cf", fs_b=8.0)
    box(ax, 0.38, 0.23, 0.24, 0.13, "Subscriber :9102",
        ["• term_subscriber.py", "• Safe RL + Shield Node"], ec="#e3b341", title_c="#e3b341", fs_b=8.0)

    # MATLAB boxes
    box(ax, 0.72, 0.57, 0.23, 0.22, "Closed-Loop :9105",
        ["• matlab_ros2_carla_loop", "• Safe RL (q_table 16x4)", "• CBF/TTC Safety Shield", "• FOLLOW_ACC + Stanley"], ec="#58a6ff", title_c="#58a6ff")
    box(ax, 0.72, 0.38, 0.23, 0.16, "Simulink (.slx)",
        ["• LiDAR + ComVis Fusion", "• Delay (z^-1) & Plant", "• StartFcn / StopFcn"], ec="#ff7b72", title_c="#ff7b72", fs_b=8.0)
    box(ax, 0.72, 0.23, 0.23, 0.12, "Live Visualizer",
        ["• X-Y, Speed, Steer, TTC", "• ComVis & Dest B"], ec="#bc8cff", title_c="#bc8cff", fs_b=8.0)

    # Internal arrows
    arrow(ax, 0.165, 0.60, 0.165, 0.57, "", "#39c5cf")
    arrow(ax, 0.165, 0.39, 0.165, 0.36, "", "#39c5cf")
    arrow(ax, 0.50, 0.56, 0.50, 0.52, "", "#3fb950")
    arrow(ax, 0.835, 0.57, 0.835, 0.54, "", "#58a6ff")

    # Cross-zone arrows
    arrow(ax, 0.28, 0.69, 0.38, 0.69, "/ego/state\n10-20 Hz", "#39c5cf", ly_off=0.045)
    arrow(ax, 0.62, 0.69, 0.72, 0.69, "forward\n:9105", "#3fb950", ly_off=0.045)
    arrow(ax, 0.72, 0.145, 0.28, 0.145, "/matlab/cmd  (state, steer_cmd, throttle, brake_cmd, shield)   -->   CARLA RX :9002", "#ff55c3", ly_off=-0.032)
    ax.plot([0.835, 0.835, 0.72], [0.22, 0.145, 0.145], color="#ff55c3", linewidth=2.2)
    ax.plot([0.28, 0.165, 0.165], [0.145, 0.145, 0.22], color="#ff55c3", linewidth=2.2)

    # Footer badge
    ax.text(0.5, 0.055, "Native ROS 2 Package Ready: src/ros2_ws/src/ca_bridge/ (rclpy/DDS)   |   Verified: 9/9 Robustness PASS · 5/5 Unit Tests PASS · 0 Collisions",
            color="#3fb950", fontsize=9.5, fontweight="bold", ha="center",
            bbox=dict(boxstyle="round,pad=0.35", facecolor="#161b22", edgecolor="#3fb950", linewidth=1.2))

    out = os.path.join(RES, "system_architecture_hd.png")
    fig.savefig(out, dpi=200, facecolor="#0d1117")
    plt.close(fig)
    print("Saved:", out)


def make_control_pipeline():
    fig = plt.figure(figsize=(12, 6.75), dpi=200, facecolor="#0d1117")
    ax = fig.add_axes([0, 0, 1, 1], facecolor="#0d1117")
    ax.set_xlim(0, 1); ax.set_ylim(0, 1); ax.axis("off")

    ax.text(0.5, 0.94, "MULTI-MODAL PERCEPTION, SAFETY SHIELD & CONTROL PIPELINE",
            color="#58a6ff", fontsize=17, fontweight="bold", ha="center")
    ax.text(0.5, 0.898, "Grounded in Hoffmann 2007 · Vogel 2003 · DTTCNet IEEE 2024 · Macenski 2022 · Casini 2019 · Safe RL + CBF",
            color="#8b949e", fontsize=9.5, ha="center")

    box(ax, 0.04, 0.54, 0.19, 0.26, "LiDAR 32-ch 360°",
        ["• 120-140k pts/s", "• Rolling 6-8 sweeps", "• Curved arc check:", "  y = 0.5·(tan δ/L)·x²", "• d_safe(v) envelope"], ec="#39c5cf", title_c="#39c5cf", fs_b=8.0)
    box(ax, 0.04, 0.22, 0.19, 0.25, "ComVis RGB Cam",
        ["• 320×180, FOV 75°", "• Detects: CAR,", "  PERSON, RED_LIGHT", "• Distance (m)", "• 2D bounding boxes"], ec="#e3b341", title_c="#e3b341", fs_b=8.0)

    box(ax, 0.28, 0.36, 0.18, 0.30, "Sensor Fusion",
        ["• Fuses 3D range", "  + semantic class", "• Computes TTC:", "  (Δx - 3.2) / v", "• Checks lane_left", "  & lane_right"], ec="#3fb950", title_c="#3fb950", fs_b=8.0)

    box(ax, 0.51, 0.54, 0.20, 0.26, "Safe RL Policy",
        ["• Q-Table (16×4)", "• 4-bit state:", "  [hb, rb, lb, home]", "• Trained 350 eps", "• Actions: CRUISE,", "  RIGHT, LEFT, BRAKE"], ec="#bc8cff", title_c="#bc8cff", fs_b=8.0)
    box(ax, 0.51, 0.22, 0.20, 0.25, "A* Route Planner",
        ["• Town10HD_Opt graph", "• Lane-change pen 3×", "• Replan if off >18m", "• Stuck replan >4.5s", "• Stop at ARRIVED_B"], ec="#ff55c3", title_c="#ff55c3", fs_b=8.0)

    box(ax, 0.76, 0.48, 0.20, 0.32, "MANDATORY SHIELD",
        ["• CBF / TTC < 1.8 s", "• Red Light Override", "• LiDAR Arc Block", "• Wrong-Way (>77°)", "• No Curb Overtake", "• FOLLOW_ACC fallback"], ec="#f85149", title_c="#f85149", fs_b=8.0)
    box(ax, 0.76, 0.18, 0.20, 0.23, "Stanley + Plant",
        ["• δ = ψ_err + atan(...)", "• Track wp centerline", "• Brake / Throttle", "• Bicycle Model", "• L = 2.85 m (Tesla)"], ec="#58a6ff", title_c="#58a6ff", fs_b=8.0)

    arrow(ax, 0.23, 0.65, 0.28, 0.56, "", "#39c5cf")
    arrow(ax, 0.23, 0.36, 0.28, 0.46, "", "#e3b341")
    arrow(ax, 0.46, 0.54, 0.51, 0.64, "", "#3fb950")
    arrow(ax, 0.46, 0.46, 0.51, 0.36, "", "#3fb950")
    arrow(ax, 0.71, 0.66, 0.76, 0.66, "RL act", "#bc8cff", ly_off=0.03)
    arrow(ax, 0.71, 0.34, 0.76, 0.30, "route", "#ff55c3", ly_off=-0.03)
    arrow(ax, 0.86, 0.48, 0.86, 0.41, "", "#f85149")

    # Feedback arrow bottom
    ax.plot([0.86, 0.86, 0.135, 0.135], [0.18, 0.09, 0.09, 0.22], color="#39c5cf", linewidth=2.0, linestyle="--")
    ax.text(0.50, 0.09, "CLOSED-LOOP STATE FEEDBACK  (ego x, y, yaw, speed, steer)", color="#39c5cf",
            fontsize=9, fontweight="bold", ha="center", va="center",
            bbox=dict(boxstyle="round,pad=0.25", facecolor="#0d1117", edgecolor="#39c5cf", linewidth=1.0))

    out = os.path.join(RES, "control_pipeline_hd.png")
    fig.savefig(out, dpi=200, facecolor="#0d1117")
    plt.close(fig)
    print("Saved:", out)


if __name__ == "__main__":
    make_system_arch()
    make_control_pipeline()
