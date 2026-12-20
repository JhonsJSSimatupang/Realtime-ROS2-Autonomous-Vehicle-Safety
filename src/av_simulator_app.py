"""
MGSC 2026 — Standalone Autonomous Vehicle Safety Simulator (.exe)
Game-like Starting Menu with "Test / Connect to ROS 2", 3 Challenge Stages,
and rich road hazards:
  - Traffic Cones, Construction Barricade, Stalled Car
  - Potholes (lubang jalan), Speed Bumps (polisi tidur), Ramp/Slope Zone (tanjakan +6% grade)
  - Moving Cross-Traffic at the intersection (x = 0)
  - Animated Rain + Fog visual disturbance mode
  - Real-time Scoring, Safety Shield, and UDP JSON bridge (:9001 TX / :9002 RX)
"""
import collections
import json
import math
import os
import random
import socket
import sys
import time
import tkinter as tk


def resource_path(rel_path):
    base = getattr(sys, "_MEIPASS", os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))
    return os.path.join(base, rel_path)


def load_q_table():
    for p in (
        resource_path(os.path.join("src", "ros2_ws", "src", "ca_bridge", "ca_bridge", "q_table.json")),
        resource_path("q_table.json"),
    ):
        if os.path.exists(p):
            try:
                with open(p, "r", encoding="utf-8") as fh:
                    return json.load(fh)["q_table"]
            except Exception:
                pass
    q = [[0.0, 0.0, 0.0, 0.0] for _ in range(16)]
    for s in range(16):
        hb, rb, lb = (s >> 3) & 1, (s >> 2) & 1, (s >> 1) & 1
        q[s][1 if (hb and not rb) else (2 if (hb and not lb) else (3 if hb else 0))] = 10.0
    return q


ACTIONS = ("CRUISE_HOME", "OVERTAKE_RIGHT", "OVERTAKE_LEFT", "BRAKE")
STAGES = {
    "stage1": ("Stage 1: City Baseline (3 Obstacles)", 0.0, 0.10, False),
    "stage2": ("Stage 2: Road Hazards (Tanjakan + Lubang + Polisi Tidur)", 60.0, 0.20, False),
    "stage3": ("Stage 3: Extreme Storm (Rain + Fog + 180 ms Latency)", 180.0, 0.35, True),
}


class AVSimulatorApp:
    def __init__(self, root):
        self.root = root
        self.root.title("MGSC 2026 — Autonomous Vehicle Safety Game Simulator")
        self.root.geometry("1160x690")
        self.root.configure(bg="#0d1117")
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)

        self.Q = load_q_table()
        self.tx = None
        self.rx = None
        self.running = False
        self.after_id = None

        self.host_var = tk.StringVar(value="127.0.0.1")
        self.tx_port_var = tk.IntVar(value=9001)
        self.rx_port_var = tk.IntVar(value=9002)
        self.mode_var = tk.StringVar(value="rl_shield")
        self.stage_var = tk.StringVar(value="stage2")
        self.lat_var = tk.DoubleVar(value=60.0)
        self.noise_var = tk.DoubleVar(value=0.20)
        self.speed_var = tk.DoubleVar(value=9.0)

        self.cmd_buf = collections.deque()
        self.trail = collections.deque(maxlen=280)
        self.extra_obs = []
        self.rain_drops = [(random.uniform(0, 1130), random.uniform(0, 410)) for _ in range(95)]
        self.weather_storm = False
        self.force_aeb = False
        self.udp_tx_count = 0
        self.udp_rx_count = 0
        self.last_ext_cmd_t = 0.0
        self.lidar_angle = 0.0
        self.score = 1000
        self.collisions = 0
        self.cleared_ids = set()
        self.road_grade_pct = 0.0
        self.reset_state()

        self.menu_frame = tk.Frame(self.root, bg="#0d1117")
        self.sim_frame = tk.Frame(self.root, bg="#0d1117")
        self._build_menu()
        self._build_sim_ui()
        self.show_menu()

    def reset_state(self):
        st = self.stage_var.get()
        self.ex, self.ey, self.yaw, self.v = -115.0, -1.75, 0.0, 9.0
        self.steer, self.accel, self.brk, self.aeb = 0.0, 0.0, 0.0, False
        self.state_name = "CRUISE_HOME"
        self.shield_on = False
        self.min_ttc = 99.0
        self.min_clear = 99.0
        self.road_grade_pct = 0.0
        self.force_aeb = False
        self.score = 1000
        self.collisions = 0
        self.cleared_ids.clear()
        self.trail.clear()
        self.cmd_buf.clear()

        self.base_obs = [
            {"id": "Obs_Cone_0", "x": -85.0, "y": -2.25, "kind": "cone"},
            {"id": "Obs_Cone_1", "x": -84.0, "y": -1.35, "kind": "cone"},
            {"id": "Obs_Barricade_1", "x": -55.0, "y": -1.75, "kind": "barricade"},
            {"id": "Obs_Stalled_Car", "x": 35.0, "y": -1.75, "kind": "car"},
        ]
        # Road surface hazards for Stage 2 & Stage 3
        if st in ("stage2", "stage3"):
            self.base_obs.extend([
                {"id": "Hazard_Pothole_1", "x": -32.0, "y": -1.75, "kind": "pothole"},
                {"id": "Hazard_SpeedBump", "x": 16.0, "y": -1.75, "kind": "bump"},
            ])
        # Slope / Ramp zone (Tanjakan) from x = -25 to x = +5
        self.ramp_zone = (-25.0, 5.0, 6.5) if st in ("stage2", "stage3") else None
        self.weather_storm = (st == "stage3")

        self.bg_cars = [
            {"x": -10.0, "y": -5.25, "v": 6.2, "axis": "x", "color": "#8b949e"},
            {"x": 65.0, "y": 1.75, "v": -5.8, "axis": "x", "color": "#d29922"},
            {"x": 0.0, "y": 16.0, "v": -5.5, "axis": "y", "color": "#f85149"},
        ]

    # ------------------------------------------------------------------
    # GAME STARTING MENU + CONNECT TO ROS 2
    # ------------------------------------------------------------------
    def _build_menu(self):
        f = self.menu_frame
        tk.Label(f, text="MGSC 2026 — AUTONOMOUS SAFETY SIMULATOR", bg="#0d1117", fg="#58a6ff",
                 font=("Segoe UI", 21, "bold")).pack(pady=(34, 4))
        tk.Label(f, text="Hubungkan ke ROS 2 terlebih dahulu, pilih stage rintangan, lalu mulai simulasi!",
                 bg="#0d1117", fg="#8b949e", font=("Segoe UI", 10)).pack(pady=(0, 18))

        card = tk.Frame(f, bg="#161b22", highlightbackground="#30363d", highlightthickness=1, padx=26, pady=20)
        card.pack()

        tk.Label(card, text="1. Koneksi ROS 2 & MATLAB Bridge", bg="#161b22", fg="#e6edf3",
                 font=("Segoe UI", 12, "bold")).grid(row=0, column=0, columnspan=2, sticky="w", pady=(0, 10))

        for r, (lbl, var) in enumerate((
            ("ROS 2 Bridge Host / IP", self.host_var),
            ("State TX Port (Game -> ROS 2)", self.tx_port_var),
            ("Control RX Port (ROS 2/MATLAB -> Game)", self.rx_port_var),
        ), start=1):
            tk.Label(card, text=lbl, bg="#161b22", fg="#c9d1d9", font=("Segoe UI", 9)).grid(row=r, column=0, sticky="w", pady=4, padx=(0, 20))
            tk.Entry(card, textvariable=var, bg="#0d1117", fg="#58a6ff", insertbackground="#58a6ff",
                     relief="flat", width=22, font=("Consolas", 10)).grid(row=r, column=1, pady=4, ipady=2, sticky="e")

        self.conn_status = tk.Label(card, text="Status: Belum dites (siap pakai mode Lokal RL atau ROS 2)",
                                    bg="#161b22", fg="#e3b341", font=("Consolas", 9))
        self.conn_status.grid(row=4, column=0, sticky="w", pady=(8, 10))
        tk.Button(card, text="TEST / HUBUNGKAN ROS 2", command=self.test_ros2_conn,
                  bg="#1f6feb", fg="white", relief="flat", font=("Segoe UI", 9, "bold"),
                  padx=12, pady=5, cursor="hand2").grid(row=4, column=1, sticky="e", pady=(8, 10))

        # Stage selector
        tk.Label(card, text="2. Pilih Stage Tantangan", bg="#161b22", fg="#e6edf3",
                 font=("Segoe UI", 12, "bold")).grid(row=5, column=0, columnspan=2, sticky="w", pady=(6, 6))
        sf = tk.Frame(card, bg="#161b22")
        sf.grid(row=6, column=0, columnspan=2, sticky="w", pady=(0, 8))
        for key, (label, lat, ns, _storm) in STAGES.items():
            tk.Radiobutton(
                sf, text=label, variable=self.stage_var, value=key,
                command=lambda l=lat, n=ns: (self.lat_var.set(l), self.noise_var.set(n)),
                bg="#161b22", fg="#e6edf3", selectcolor="#21262d",
                activebackground="#161b22", activeforeground="#58a6ff", font=("Segoe UI", 9)
            ).pack(anchor="w")

        # Controller mode
        tk.Label(card, text="3. Sumber Kontrol Mobil", bg="#161b22", fg="#e6edf3",
                 font=("Segoe UI", 12, "bold")).grid(row=7, column=0, columnspan=2, sticky="w", pady=(6, 4))
        mf = tk.Frame(card, bg="#161b22")
        mf.grid(row=8, column=0, columnspan=2, sticky="w", pady=(0, 10))
        for txt, val in (
            ("Safe RL + CBF/TTC Shield (Built-in + Stream UDP ke ROS 2)", "rl_shield"),
            ("Full External ROS 2 / MATLAB Only (Semua data gerak dari :9002)", "external"),
        ):
            tk.Radiobutton(mf, text=txt, variable=self.mode_var, value=val,
                           bg="#161b22", fg="#e6edf3", selectcolor="#21262d",
                           activebackground="#161b22", activeforeground="#58a6ff", font=("Segoe UI", 9)).pack(anchor="w")

        self._menu_slider(card, 9, "Target Speed (m/s)", self.speed_var, 5.0, 14.0, 0.5)
        self._menu_slider(card, 10, "ROS 2 Latency (ms)", self.lat_var, 0.0, 300.0, 10.0)
        self._menu_slider(card, 11, "LiDAR Sensor Noise (m)", self.noise_var, 0.0, 0.8, 0.05)

        tk.Button(card, text="PLAY SIMULATOR", command=self.start_sim,
                  bg="#238636", fg="white", activebackground="#2ea043",
                  font=("Segoe UI", 12, "bold"), relief="flat", height=2, width=44, cursor="hand2"
                  ).grid(row=12, column=0, columnspan=2, pady=(16, 2))

    def _menu_slider(self, parent, row, lbl, var, mn, mx, res):
        tk.Label(parent, text=lbl, bg="#161b22", fg="#c9d1d9", font=("Segoe UI", 9)).grid(row=row, column=0, sticky="w", pady=2)
        tk.Scale(parent, variable=var, from_=mn, to=mx, resolution=res, orient="horizontal",
                 length=230, bg="#161b22", fg="#58a6ff", highlightthickness=0, troughcolor="#21262d"
                 ).grid(row=row, column=1, sticky="e")

    def test_ros2_conn(self):
        host = self.host_var.get().strip()
        tx_p = int(self.tx_port_var.get())
        rx_p = int(self.rx_port_var.get())
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.settimeout(0.3)
            ping = json.dumps({"ping": True, "t_ue": time.time(), "ego": {"x": -115, "y": -1.75, "yaw": 0, "speed": 0}, "obstacles": []})
            s.sendto(ping.encode("utf-8"), (host, tx_p))
            s.close()
            self.conn_status.config(text=f"UDP Socket OK -> {host}:{tx_p} (RX :{rx_p} siap)", fg="#3fb950")
        except Exception as exc:
            self.conn_status.config(text=f"Gagal: {exc}", fg="#ff7b72")

    # ------------------------------------------------------------------
    # GAMEPLAY / SIMULATOR SCREEN
    # ------------------------------------------------------------------
    def _build_sim_ui(self):
        f = self.sim_frame
        top = tk.Frame(f, bg="#161b22", padx=12, pady=8, highlightbackground="#30363d", highlightthickness=1)
        top.pack(fill="x", padx=12, pady=(10, 6))
        self.lbl_title = tk.Label(top, text="MGSC 2026 — CityCompact Autonomous Safety Simulator",
                                  bg="#161b22", fg="#58a6ff", font=("Segoe UI", 12, "bold"))
        self.lbl_title.pack(side="left")
        self.lbl_weather = tk.Label(top, text="CLEAR", bg="#30363d", fg="#e6edf3", font=("Consolas", 9, "bold"), padx=8, pady=3)
        self.lbl_weather.pack(side="right", padx=(6, 0))
        self.lbl_conn = tk.Label(top, text="UDP READY", bg="#1f6feb", fg="white", font=("Consolas", 9, "bold"), padx=8, pady=3)
        self.lbl_conn.pack(side="right")

        kf = tk.Frame(f, bg="#0d1117")
        kf.pack(fill="x", padx=12, pady=(0, 6))
        self.kpi_vars = {}
        for title, key, color in (
            ("STATE", "state", "#58a6ff"),
            ("SCORE", "score", "#3fb950"),
            ("SPEED (m/s)", "v", "#3fb950"),
            ("SLOPE / GRADE", "grade", "#e3b341"),
            ("STEER (deg)", "steer", "#d2a8ff"),
            ("MIN TTC (s)", "ttc", "#e3b341"),
            ("CLEARANCE", "clr", "#3fb950"),
            ("SHIELD / COL", "shield", "#3fb950"),
            ("ROS2 TX/RX", "udp", "#79c0ff"),
        ):
            box = tk.Frame(kf, bg="#161b22", highlightbackground="#30363d", highlightthickness=1, padx=8, pady=5)
            box.pack(side="left", expand=True, fill="x", padx=2)
            tk.Label(box, text=title, bg="#161b22", fg="#8b949e", font=("Segoe UI", 7, "bold")).pack(anchor="w")
            lbl = tk.Label(box, text="-", bg="#161b22", fg=color, font=("Consolas", 12, "bold"))
            lbl.pack(anchor="w")
            self.kpi_vars[key] = lbl

        self.cv = tk.Canvas(f, width=1130, height=415, bg="#1b2028", highlightthickness=1, highlightbackground="#30363d")
        self.cv.pack(padx=12, pady=4)

        bar = tk.Frame(f, bg="#161b22", padx=10, pady=9, highlightbackground="#30363d", highlightthickness=1)
        bar.pack(fill="x", padx=12, pady=(6, 10))
        for txt, bg, cmd in (
            ("+ Car", "#d29922", lambda: self._spawn("car")),
            ("+ Cone", "#e36209", lambda: self._spawn("cone")),
            ("+ Lubang", "#6e7681", lambda: self._spawn("pothole")),
            ("+ Polisi Tidur", "#8957e5", lambda: self._spawn("bump")),
            ("Hujan/Kabut", "#1f6feb", self.toggle_storm),
            ("Force AEB", "#da3633", self.toggle_aeb),
            ("Clear Extra", "#30363d", lambda: self.extra_obs.clear()),
            ("Reset", "#238636", self.reset_lap),
            ("Menu", "#21262d", self.show_menu),
        ):
            tk.Button(bar, text=txt, bg=bg, fg="white", relief="flat", font=("Segoe UI", 9, "bold"),
                      padx=9, pady=6, cursor="hand2", command=cmd).pack(side="left", padx=3)

        tk.Label(bar, text="Lat(ms):", bg="#161b22", fg="#8b949e", font=("Segoe UI", 8)).pack(side="left", padx=(8, 2))
        tk.Scale(bar, variable=self.lat_var, from_=0, to=300, resolution=10, orient="horizontal",
                 length=80, bg="#161b22", fg="#58a6ff", highlightthickness=0, troughcolor="#21262d").pack(side="left")
        tk.Label(bar, text="Noise:", bg="#161b22", fg="#8b949e", font=("Segoe UI", 8)).pack(side="left", padx=(6, 2))
        tk.Scale(bar, variable=self.noise_var, from_=0, to=0.8, resolution=0.05, orient="horizontal",
                 length=75, bg="#161b22", fg="#58a6ff", highlightthickness=0, troughcolor="#21262d").pack(side="left")

    def _spawn(self, kind):
        nx = min(68.0, self.ex + 26.0)
        self.extra_obs.append({"id": f"Dyn_{kind}_{len(self.extra_obs)}", "x": nx, "y": -1.75, "kind": kind})

    def toggle_storm(self):
        self.weather_storm = not self.weather_storm

    def toggle_aeb(self):
        self.force_aeb = not self.force_aeb

    def reset_lap(self):
        self.reset_state()

    def show_menu(self):
        self.running = False
        if self.after_id:
            self.root.after_cancel(self.after_id)
            self.after_id = None
        self._close_sockets()
        self.sim_frame.pack_forget()
        self.menu_frame.pack(fill="both", expand=True)

    def start_sim(self):
        self.reset_state()
        self.extra_obs.clear()
        self.udp_tx_count = 0
        self.udp_rx_count = 0
        self._open_sockets()
        self.menu_frame.pack_forget()
        self.sim_frame.pack(fill="both", expand=True)
        self.running = True
        self.last_t = time.time()
        self.last_tx = 0.0
        self._tick()

    def _open_sockets(self):
        self._close_sockets()
        try:
            self.tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.rx.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self.rx.bind(("0.0.0.0", int(self.rx_port_var.get())))
            self.rx.setblocking(False)
        except Exception as exc:
            self.lbl_conn.config(text=f"UDP ERR: {exc}", bg="#da3633")

    def _close_sockets(self):
        for s in (self.tx, self.rx):
            if s:
                try:
                    s.close()
                except Exception:
                    pass
        self.tx = self.rx = None

    def _tick(self):
        if not self.running:
            return
        now = time.time()
        dt = min(0.06, max(0.01, now - self.last_t))
        self.last_t = now
        self.lidar_angle = (self.lidar_angle + dt * 5.2) % (2.0 * math.pi)

        all_obs = self.base_obs + self.extra_obs
        noise_std = float(self.noise_var.get()) + (0.18 if self.weather_storm else 0.0)
        lat_s = float(self.lat_var.get()) / 1000.0
        v_ref = float(self.speed_var.get()) * (0.85 if self.weather_storm else 1.0)

        # Determine road slope (tanjakan) resistance
        self.road_grade_pct = 0.0
        if self.ramp_zone and self.ramp_zone[0] <= self.ex <= self.ramp_zone[1]:
            self.road_grade_pct = self.ramp_zone[2]

        # Move background traffic cars
        for bc in self.bg_cars:
            if bc["axis"] == "x":
                bc["x"] += bc["v"] * dt
                if bc["x"] > 85.0:
                    bc["x"] = -125.0
                elif bc["x"] < -125.0:
                    bc["x"] = 85.0
            else:
                bc["y"] += bc["v"] * dt
                if bc["y"] < -24.0:
                    bc["y"] = 24.0

        # LiDAR Perception (range drops slightly in storm/fog!)
        lidar_range = 42.0 if self.weather_storm else 65.0
        c, s = math.cos(-self.yaw), math.sin(-self.yaw)
        obs_list = []
        min_d = 999.0
        min_ttc = 99.0
        for o in all_obs:
            dx, dy = o["x"] - self.ex, o["y"] - self.ey
            d = math.hypot(dx, dy)
            if o["kind"] != "bump":
                min_d = min(min_d, d)
            if d < 1.35 and o["kind"] in ("cone", "barricade", "car") and o["id"] not in self.cleared_ids:
                self.collisions += 1
                self.score = max(0, self.score - 200)
                self.cleared_ids.add(o["id"])
            if self.ex > o["x"] + 3.0 and o["id"] not in self.cleared_ids:
                self.score += 50
                self.cleared_ids.add(o["id"])
            if d <= lidar_range:
                rx = dx * c - dy * s + (random.gauss(0.0, noise_std) if noise_std > 0 else 0.0)
                ry = dx * s + dy * c + (random.gauss(0.0, noise_std) if noise_std > 0 else 0.0)
                oy_n = o["y"] + (random.gauss(0.0, noise_std) if noise_std > 0 else 0.0)
                obs_list.append({"id": o["id"], "kind": o["kind"], "x": o["x"], "y": oy_n, "rel_x": rx, "rel_y": ry, "dist": d})
                if rx > 0 and abs(oy_n - self.ey) < 1.85 and self.v > 0.2 and o["kind"] != "bump":
                    min_ttc = min(min_ttc, max(0.1, rx - 3.8) / self.v)

        # Send UDP State @ 20 Hz to ROS 2 / MATLAB
        if self.tx and now - self.last_tx >= 0.05:
            self.last_tx = now
            pkt = {
                "seq": self.udp_tx_count + 1, "t_ue": round(now, 4),
                "ego": {"x": round(self.ex, 3), "y": round(self.ey, 3), "z": 0.0,
                        "yaw": round(math.degrees(self.yaw), 2), "speed": round(self.v, 3),
                        "grade_pct": self.road_grade_pct, "storm": self.weather_storm},
                "obstacles": obs_list,
            }
            try:
                self.tx.sendto(json.dumps(pkt).encode("utf-8"), (self.host_var.get().strip(), int(self.tx_port_var.get())))
                self.udp_tx_count += 1
            except Exception:
                pass

        # Read external ROS 2 / MATLAB commands
        ext_cmd = None
        if self.rx:
            while True:
                try:
                    raw, _ = self.rx.recvfrom(8192)
                    ext_cmd = json.loads(raw.decode("utf-8"))
                    self.udp_rx_count += 1
                    self.last_ext_cmd_t = now
                except BlockingIOError:
                    break
                except Exception:
                    break

        use_external = (self.mode_var.get() == "external") or (now - self.last_ext_cmd_t < 0.8)
        if ext_cmd is not None:
            cmd = ext_cmd
            self.state_name = str(cmd.get("state", cmd.get("safe_action", "EXT_ROS2")))
            self.shield_on = bool(cmd.get("shield_active", cmd.get("shield", False)))
        elif not use_external:
            def blk(ty, mn=-5.0, mx=32.0):
                return 1 if any(mn <= o["rel_x"] <= mx and abs(o["y"] - ty) < 1.9 and o["kind"] != "bump" for o in obs_list) else 0

            near_bump = any(0.0 <= o["rel_x"] <= 14.0 and abs(o["y"] - self.ey) < 2.2 and o["kind"] == "bump" for o in obs_list)
            hb, rb, lb = blk(-1.75, -5.0, 32.0), blk(-5.25, -6.0, 32.0), blk(1.75, -6.0, 32.0)
            in_home = 1 if abs(self.ey + 1.75) < 1.2 else 0
            s_idx = (hb << 3) | (rb << 2) | (lb << 1) | in_home
            rl_act = ACTIONS[max(range(4), key=lambda i: self.Q[s_idx][i])]
            safe_act, shield = rl_act, False
            if self.force_aeb:
                safe_act, shield = "BRAKE", True
            elif (rl_act == "CRUISE_HOME" and hb) or (rl_act == "OVERTAKE_RIGHT" and rb) or (rl_act == "OVERTAKE_LEFT" and lb):
                shield = True
                safe_act = "OVERTAKE_RIGHT" if not rb else ("OVERTAKE_LEFT" if not lb else "BRAKE")

            if safe_act == "OVERTAKE_RIGHT":
                ty, tv, brk, aeb = -5.25, v_ref * 0.78, 0.0, False
            elif safe_act == "OVERTAKE_LEFT":
                ty, tv, brk, aeb = 1.75, v_ref * 0.78, 0.0, False
            elif safe_act == "BRAKE":
                ty, tv, brk, aeb = self.ey, 0.0, 1.0, True
            else:
                ty, tv, brk, aeb = -1.75, v_ref, 0.0, False
            if near_bump:
                tv = min(tv, 4.2)  # Slow down smoothly for speed bump!

            accel = max(-2.5, min(2.2, (tv - self.v) * 1.1)) if not aeb else 0.0
            steer = max(-0.42, min(0.42, -self.yaw + math.atan2(0.85 * (ty - self.ey), max(2.0, self.v))))
            cmd = {"steer_cmd": steer, "accel_cmd": accel, "brake_cmd": brk, "aeb_active": aeb}
            self.state_name, self.shield_on = ("SLOW_BUMP" if near_bump and not hb else safe_act), shield
        else:
            cmd = None
            self.state_name = "WAIT_ROS2"

        if cmd is not None:
            self.cmd_buf.append((now + lat_s, cmd))
        if self.cmd_buf and self.cmd_buf[0][0] <= now:
            act = self.cmd_buf.popleft()[1]
            self.steer = float(act.get("steer_cmd", self.steer))
            self.accel = float(act.get("accel_cmd", self.accel))
            self.brk = float(act.get("brake_cmd", self.brk))
            self.aeb = bool(act.get("aeb_active", self.aeb))

        if not (use_external and now - self.last_ext_cmd_t >= 0.8):
            # Include gravity resistance on ramp (tanjakan)
            slope_drag = 9.81 * (self.road_grade_pct / 100.0) * 0.85
            if self.aeb or self.brk > 0.05 or self.force_aeb:
                self.v = max(0.0, self.v - (7.0 + slope_drag) * dt)
            else:
                self.v = max(0.0, min(14.0, self.v + (self.accel - slope_drag * 0.35) * dt))
            self.ex += self.v * math.cos(self.yaw) * dt
            self.ey += self.v * math.sin(self.yaw) * dt
            self.yaw += (self.v / 2.75) * math.tan(self.steer) * dt
            if self.ex > 78.0:
                self.reset_state()

        self.min_ttc = min_ttc
        self.min_clear = min_d
        self.trail.append((self.ex, self.ey))

        self._render(all_obs, lidar_range, dt)
        self._update_hud(now)
        self.after_id = self.root.after(20, self._tick)

    def _wx(self, x):
        return ((x + 125.0) / 210.0) * 1130.0

    def _wy(self, y):
        return 207.0 - (y / 22.0) * 415.0

    def _render(self, all_obs, lidar_range, dt):
        cv = self.cv
        cv.delete("all")
        # Grass, sidewalks, main road & cross road
        cv.create_rectangle(0, 0, 1130, 415, fill="#1a261d", outline="")
        cv.create_rectangle(0, self._wy(10.0), 1130, self._wy(-10.0), fill="#3d444d", outline="")
        cv.create_rectangle(0, self._wy(7.0), 1130, self._wy(-7.0), fill="#21262d", outline="")
        cv.create_rectangle(self._wx(-7.0), 0, self._wx(7.0), 415, fill="#21262d", outline="")

        # Ramp / Tanjakan Zone shading
        if self.ramp_zone:
            x0, x1, g = self.ramp_zone
            cv.create_rectangle(self._wx(x0), self._wy(7.0), self._wx(x1), self._wy(-7.0),
                                fill="#2d333b", outline="#e3b341", dash=(6, 4), width=2)
            cv.create_text((self._wx(x0) + self._wx(x1)) / 2, self._wy(8.3),
                           text=f"TANJAKAN / RAMP (+{g:.1f}% GRADE)", fill="#e3b341", font=("Consolas", 9, "bold"))

        # Zebra crosswalks
        for z in range(-6, 7):
            cv.create_rectangle(self._wx(-11.0), self._wy(z + 0.3), self._wx(-7.6), self._wy(z - 0.3), fill="#c9d1d9", outline="")
            cv.create_rectangle(self._wx(7.6), self._wy(z + 0.3), self._wx(11.0), self._wy(z - 0.3), fill="#c9d1d9", outline="")

        # Markings
        cv.create_line(0, self._wy(0.15), 1130, self._wy(0.15), fill="#e3b341", width=2)
        cv.create_line(0, self._wy(-0.15), 1130, self._wy(-0.15), fill="#e3b341", width=2)
        for ly in (-3.5, 3.5):
            cv.create_line(0, self._wy(ly), 1130, self._wy(ly), fill="#8b949e", width=1, dash=(10, 8))

        # Buildings framing intersection
        for bx0, by0, bx1, by1 in ((-42, 11.5, -14, 19), (14, 11.5, 42, 19), (-42, -19, -14, -11.5), (14, -19, 42, -11.5)):
            cv.create_rectangle(self._wx(bx0), self._wy(by1), self._wx(bx1), self._wy(by0), fill="#30363d", outline="#484f58", width=2)

        # Ego overtake trail
        if len(self.trail) > 1:
            pts = []
            for tx, ty in self.trail:
                pts.extend((self._wx(tx), self._wy(ty)))
            cv.create_line(*pts, fill="#39c5cf", width=2.6)

        # Background traffic cars
        for bc in self.bg_cars:
            px, py = self._wx(bc["x"]), self._wy(bc["y"])
            if bc["axis"] == "x":
                cv.create_rectangle(px - 12, py - 8, px + 12, py + 8, fill=bc["color"], outline="#0d1117")
            else:
                cv.create_rectangle(px - 8, py - 12, px + 8, py + 12, fill=bc["color"], outline="#0d1117")

        # Obstacles & hazards
        for o in all_obs:
            px, py = self._wx(o["x"]), self._wy(o["y"])
            k = o["kind"]
            if k == "cone":
                cv.create_polygon(px, py - 7, px - 6, py + 6, px + 6, py + 6, fill="#ff7b25", outline="#fff")
            elif k == "barricade":
                cv.create_rectangle(px - 7, py - 12, px + 7, py + 12, fill="#f85149", outline="#fff")
            elif k == "pothole":
                cv.create_oval(px - 11, py - 8, px + 11, py + 8, fill="#090c10", outline="#6e7681", width=2)
                cv.create_text(px, py - 14, text="LUBANG", fill="#8b949e", font=("Consolas", 7))
            elif k == "bump":
                cv.create_rectangle(px - 5, py - 16, px + 5, py + 16, fill="#e3b341", outline="#000", width=1)
                cv.create_text(px, py + 22, text="BUMP", fill="#e3b341", font=("Consolas", 7))
            else:
                cv.create_rectangle(px - 13, py - 9, px + 13, py + 9, fill="#da3633", outline="#fff")

        # Ego LiDAR scan ring
        ex, ey = self._wx(self.ex), self._wy(self.ey)
        r_px = 60 if lidar_range >= 60 else 40
        cv.create_oval(ex - r_px, ey - r_px, ex + r_px, ey + r_px, outline="#39c5cf", dash=(4, 4), width=1)
        cv.create_line(ex, ey, ex + r_px * math.cos(self.lidar_angle), ey + r_px * math.sin(self.lidar_angle), fill="#39c5cf", width=2)

        # Ego vehicle
        c, s = math.cos(-self.yaw), math.sin(-self.yaw)
        poly = []
        for lx, ly in ((-13, -9), (13, -9), (13, 9), (-13, 9)):
            poly.extend((ex + lx * c - ly * s, ey + lx * s + ly * c))
        cv.create_polygon(*poly, fill="#1f6feb", outline="#e6edf3", width=2)
        cv.create_oval(ex - 4, ey - 4, ex + 4, ey + 4, fill="#39c5cf", outline="#fff")

        # Rain & fog visual effect
        if self.weather_storm:
            new_drops = []
            for rx, ry in self.rain_drops:
                cv.create_line(rx, ry, rx - 8, ry + 18, fill="#79c0ff", width=1)
                nrx = (rx - 140 * dt) % 1130
                nry = (ry + 360 * dt) % 415
                new_drops.append((nrx, nry))
            self.rain_drops = new_drops

    def _update_hud(self, now):
        self.kpi_vars["state"].config(text=self.state_name)
        self.kpi_vars["score"].config(text=str(self.score), fg="#3fb950" if self.score >= 800 else "#e3b341")
        self.kpi_vars["v"].config(text=f"{self.v:.1f}")
        self.kpi_vars["grade"].config(text=f"+{self.road_grade_pct:.1f}%")
        self.kpi_vars["steer"].config(text=f"{math.degrees(self.steer):+.1f}")
        self.kpi_vars["ttc"].config(text=f"{min(self.min_ttc, 99.0):.1f}")
        self.kpi_vars["clr"].config(text=f"{self.min_clear:.2f}m" if self.min_clear < 50 else ">50m",
                                    fg="#ff7b72" if self.min_clear < 1.8 else "#3fb950")
        sh = self.kpi_vars["shield"]
        sh.config(text=f"{'ON' if self.shield_on else 'OFF'} / {self.collisions}",
                  fg="#ff7b72" if (self.shield_on or self.collisions > 0) else "#3fb950")
        self.kpi_vars["udp"].config(text=f"{self.udp_tx_count}/{self.udp_rx_count}")
        self.lbl_weather.config(text="RAIN + FOG" if self.weather_storm else "CLEAR",
                                bg="#1f6feb" if self.weather_storm else "#30363d")
        if now - self.last_ext_cmd_t < 0.8:
            self.lbl_conn.config(text="ROS 2 LIVE", bg="#238636")
        else:
            self.lbl_conn.config(text="UDP READY (LOCAL RL)", bg="#1f6feb")

    def on_close(self):
        self.running = False
        self._close_sockets()
        self.root.destroy()


def main():
    root = tk.Tk()
    AVSimulatorApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()
