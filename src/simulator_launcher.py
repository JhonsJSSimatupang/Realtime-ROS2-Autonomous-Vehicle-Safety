"""
MGSC 2026 — Pre-Launch Desktop Simulator Launcher (Pure Tkinter, Zero Extra Deps)

Lets you pick your Control System mode, ROS 2 latency, sensor noise, packet drop,
and target speed BEFORE hitting LAUNCH SIMULATOR -> automatically starts:
  - 3 Live Terminals: [1] Broker, [2] Publisher, [3] Subscriber (with chosen params!)
  - Unreal Engine 5.8 Standalone Game Mode (-game, CityCompact)
  - Optional MATLAB R2025b (Simulink block diagram + benchmark)
"""
import os
import subprocess
import sys
import tkinter as tk
from tkinter import ttk, messagebox

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
SRC = os.path.join(ROOT, "src")
PY_EXE = r"F:\Unreall\UE_5.8\Engine\Binaries\ThirdParty\Python3\Win64\python.exe"
if not os.path.exists(PY_EXE):
    PY_EXE = sys.executable

UE_EXE = r"F:\Unreall\UE_5.8\Engine\Binaries\Win64\UnrealEditor.exe"
UPROJECT = r"C:\Users\USER\Documents\Unreal Projects\ROS2CollisionSim\ROS2CollisionSim.uproject"
MATLAB_EXE = r"C:\Program Files\MATLAB\R2025b\bin\matlab.exe"


class LauncherApp:
    def __init__(self, root):
        self.root = root
        self.root.title("MGSC 2026 — Autonomous Vehicle Simulator Launcher")
        self.root.geometry("540x500")
        self.root.configure(bg="#0d1117")
        self.root.resizable(False, False)
        self.procs = []

        style = ttk.Style()
        style.theme_use("clam")
        style.configure("TLabel", background="#0d1117", foreground="#e6edf3", font=("Segoe UI", 10))
        style.configure("Title.TLabel", font=("Segoe UI", 14, "bold"), foreground="#58a6ff")
        style.configure("Sub.TLabel", font=("Segoe UI", 9), foreground="#8b949e")
        style.configure("TCheckbutton", background="#161b22", foreground="#e6edf3", font=("Segoe UI", 9))

        # Header
        ttk.Label(root, text="Autonomous Vehicle Simulator Launcher", style="Title.TLabel").pack(pady=(16, 2))
        ttk.Label(root, text="Configure ROS 2 & Control System before launching Unreal Engine -game", style="Sub.TLabel").pack(pady=(0, 12))

        # Card
        card = tk.Frame(root, bg="#161b22", highlightbackground="#30363d", highlightthickness=1, padx=18, pady=14)
        card.pack(fill="x", padx=22)

        # Control mode
        tk.Label(card, text="Control System Mode", bg="#161b22", fg="#c9d1d9", font=("Segoe UI", 9, "bold")).grid(row=0, column=0, sticky="w", pady=4)
        self.mode_var = tk.StringVar(value="rl_shield")
        modes = [
            ("Safe RL + CBF/TTC Safety Shield (q_table.json)", "rl_shield"),
            ("Rule-Based FSM + Stanley + AEB", "fsm_stanley"),
        ]
        mf = tk.Frame(card, bg="#161b22")
        mf.grid(row=1, column=0, columnspan=2, sticky="w", pady=(0, 10))
        for txt, val in modes:
            tk.Radiobutton(
                mf, text=txt, variable=self.mode_var, value=val,
                bg="#161b22", fg="#e6edf3", selectcolor="#21262d",
                activebackground="#161b22", activeforeground="#58a6ff",
                font=("Segoe UI", 9)
            ).pack(anchor="w")

        # Sliders
        self.speed_var = self._add_slider(card, 2, "Target Speed (m/s)", 5.0, 14.0, 0.5, 9.0)
        self.lat_var = self._add_slider(card, 3, "ROS 2 Latency (ms)", 0, 300, 10, 50)
        self.noise_var = self._add_slider(card, 4, "Sensor Noise (m)", 0.0, 0.8, 0.05, 0.15)
        self.drop_var = self._add_slider(card, 5, "Packet Drop (%)", 0, 30, 2, 0)

        # Targets checkboxes
        cf = tk.Frame(root, bg="#161b22", highlightbackground="#30363d", highlightthickness=1, padx=18, pady=10)
        cf.pack(fill="x", padx=22, pady=12)
        self.chk_terms = tk.BooleanVar(value=True)
        self.chk_ue = tk.BooleanVar(value=True)
        self.chk_ml = tk.BooleanVar(value=False)
        for txt, var in (
            ("Launch 3 ROS 2 Terminals (Broker, Publisher, Subscriber)", self.chk_terms),
            ("Launch Unreal Engine 5.8 Standalone Game (-game, CityCompact)", self.chk_ue),
            ("Also Open MATLAB R2025b (Simulink Block Diagram)", self.chk_ml),
        ):
            ttk.Checkbutton(cf, text=txt, variable=var).pack(anchor="w", pady=2)

        # Action Buttons
        bf = tk.Frame(root, bg="#0d1117")
        bf.pack(fill="x", padx=22, pady=4)
        tk.Button(
            bf, text="LAUNCH SIMULATOR", command=self.launch,
            bg="#238636", fg="white", activebackground="#2ea043",
            font=("Segoe UI", 11, "bold"), relief="flat", height=2, cursor="hand2"
        ).pack(side="left", expand=True, fill="x", padx=(0, 8))
        tk.Button(
            bf, text="STOP ALL", command=self.stop_all,
            bg="#da3633", fg="white", activebackground="#f85149",
            font=("Segoe UI", 11, "bold"), relief="flat", height=2, width=12, cursor="hand2"
        ).pack(side="right")

        self.status_lbl = tk.Label(root, text="Status: Ready", bg="#0d1117", fg="#8b949e", font=("Consolas", 9))
        self.status_lbl.pack(pady=(10, 0))

    def _add_slider(self, parent, row, label, mn, mx, res, default):
        var = tk.DoubleVar(value=default)
        tk.Label(parent, text=label, bg="#161b22", fg="#c9d1d9", font=("Segoe UI", 9)).grid(row=row, column=0, sticky="w", pady=3)
        s = tk.Scale(
            parent, variable=var, from_=mn, to=mx, resolution=res, orient="horizontal",
            length=220, bg="#161b22", fg="#58a6ff", highlightthickness=0, troughcolor="#21262d"
        )
        s.grid(row=row, column=1, sticky="e", pady=2)
        return var

    def launch(self):
        mode = self.mode_var.get()
        spd = self.speed_var.get()
        lat = self.lat_var.get()
        noise = self.noise_var.get()
        drop = self.drop_var.get() / 100.0

        launched = []
        if self.chk_terms.get():
            b_cmd = f'cmd.exe /k title [1] ROS2 BROKER (lat={int(lat)}ms drop={int(drop*100)}%%) && color 0B && "{PY_EXE}" "{SRC}\\term_broker.py" --latency-ms {lat} --drop {drop}'
            s_cmd = f'cmd.exe /k title [3] ROS2 SUBSCRIBER (mode={mode}) && color 0D && "{PY_EXE}" "{SRC}\\term_subscriber.py" --mode {mode} --speed {spd}'
            p_cmd = f'cmd.exe /k title [2] ROS2 PUBLISHER (noise={noise:.2f}m) && color 0A && "{PY_EXE}" "{SRC}\\term_publisher.py" --noise {noise}'
            for c in (b_cmd, s_cmd, p_cmd):
                self.procs.append(subprocess.Popen(c, shell=True))
            launched.append("3 Terminals")

        if self.chk_ue.get() and os.path.exists(UE_EXE):
            ue_args = [
                UE_EXE, UPROJECT, "/Game/Maps/CityCompact",
                "-game", "-windowed", "-ResX=1280", "-ResY=720", "-nosplash",
            ]
            self.procs.append(subprocess.Popen(ue_args))
            launched.append("UE5 -game")

        if self.chk_ml.get() and os.path.exists(MATLAB_EXE):
            ml_cmd = [MATLAB_EXE, "-r", "cd('C:/Users/USER/Desktop/Realtime-ROS2-Autonomous-Vehicle-Safety/src/matlab'); build_simulink_model;"]
            self.procs.append(subprocess.Popen(ml_cmd))
            launched.append("MATLAB Simulink")

        self.status_lbl.config(text=f"Status: LIVE -> {', '.join(launched)}", fg="#3fb950")

    def stop_all(self):
        for p in self.procs:
            try:
                p.terminate()
            except Exception:
                pass
        self.procs.clear()
        os.system('taskkill /F /FI "WINDOWTITLE eq [1] ROS2 BROKER*" >nul 2>&1')
        os.system('taskkill /F /FI "WINDOWTITLE eq [2] ROS2 PUBLISHER*" >nul 2>&1')
        os.system('taskkill /F /FI "WINDOWTITLE eq [3] ROS2 SUBSCRIBER*" >nul 2>&1')
        self.status_lbl.config(text="Status: Stopped", fg="#ff7b72")


def main():
    root = tk.Tk()
    LauncherApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()
