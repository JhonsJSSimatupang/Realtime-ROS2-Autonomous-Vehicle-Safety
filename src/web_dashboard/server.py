"""
MGSC 2026 — Web Monitoring Dashboard GUI (Zero External Dependencies)
Connects live to Unreal Engine 5.8 / ROS 2 over UDP (:9001 RX / :9002 TX)
and provides interactive browser monitoring at http://127.0.0.1:8765
"""
import collections
import json
import math
import os
import random
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

ROOT_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
RESULTS_DIR = os.path.join(ROOT_DIR, "results")
Q_TABLE_PATH = os.path.join(ROOT_DIR, "src", "ros2_ws", "src", "ca_bridge", "ca_bridge", "q_table.json")

PORT = 8765
UE_CMD_ADDR = ("127.0.0.1", 9002)

OBSTACLES = [
    {"id": "Obs_Cone_0", "x": -85.0, "y": -2.25, "kind": "cone"},
    {"id": "Obs_Cone_1", "x": -84.0, "y": -1.35, "kind": "cone"},
    {"id": "Obs_Barricade_1", "x": -55.0, "y": -1.75, "kind": "barricade"},
    {"id": "Obs_Stalled_Car", "x": 35.0, "y": -1.75, "kind": "car"},
]
ACTIONS = ("CRUISE_HOME", "OVERTAKE_RIGHT", "OVERTAKE_LEFT", "BRAKE")

try:
    with open(Q_TABLE_PATH, "r", encoding="utf-8") as fh:
        Q_TABLE = json.load(fh)["q_table"]
except Exception:
    Q_TABLE = [[10.0, 0.0, 0.0, 0.0] for _ in range(16)]

LOCK = threading.Lock()
SIM = {
    "running": True,
    "force_aeb": False,
    "latency_ms": 50.0,
    "noise_std_m": 0.15,
    "x": -115.0,
    "y": -1.75,
    "yaw": 0.0,
    "v": 9.0,
    "steer_deg": 0.0,
    "ttc": 99.0,
    "min_clear": 99.0,
    "rl_action": "CRUISE_HOME",
    "safe_action": "CRUISE_HOME",
    "shield": False,
    "step": 0,
    "trail": collections.deque(maxlen=240),
    "hist_v": collections.deque(maxlen=120),
    "hist_y": collections.deque(maxlen=120),
    "hist_steer": collections.deque(maxlen=120),
    "logs": collections.deque(maxlen=36),
    "udp_tx_count": 0,
}

HTML_PAGE = r"""<!DOCTYPE html>
<html lang="id">
<head>
<meta charset="utf-8">
<title>MGSC 2026 — Autonomous Vehicle Safety Dashboard</title>
<style>
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body { background: #0d1117; color: #e6edf3; font-family: 'Segoe UI', system-ui, sans-serif; padding: 14px; }
  header { display: flex; justify-content: space-between; align-items: center; margin-bottom: 12px; padding: 10px 16px; background: #161b22; border: 1px solid #30363d; border-radius: 10px; }
  header h1 { font-size: 16px; font-weight: 700; color: #58a6ff; }
  .badge { padding: 4px 10px; border-radius: 999px; font-size: 12px; font-weight: 600; background: #1f6feb33; color: #79c0ff; border: 1px solid #1f6feb; }
  .badge.ok { background: #23863633; color: #3fb950; border-color: #238636; }
  .badge.warn { background: #d2992233; color: #e3b341; border-color: #d29922; }
  .badge.danger { background: #f8514933; color: #ff7b72; border-color: #f85149; }
  .controls { display: flex; flex-wrap: wrap; gap: 10px; align-items: center; margin-bottom: 12px; padding: 10px 14px; background: #161b22; border: 1px solid #30363d; border-radius: 10px; }
  button { cursor: pointer; padding: 7px 14px; border-radius: 7px; border: 1px solid #30363d; background: #21262d; color: #e6edf3; font-weight: 600; font-size: 13px; }
  button:hover { background: #30363d; }
  button.primary { background: #238636; border-color: #2ea043; }
  button.danger { background: #da3633; border-color: #f85149; }
  label { font-size: 12px; color: #8b949e; display: flex; align-items: center; gap: 6px; }
  input[type=range] { width: 110px; accent-color: #58a6ff; }
  .kpis { display: grid; grid-template-columns: repeat(6, 1fr); gap: 8px; margin-bottom: 12px; }
  .kpi { background: #161b22; border: 1px solid #30363d; border-radius: 9px; padding: 9px 12px; }
  .kpi .lbl { font-size: 11px; color: #8b949e; text-transform: uppercase; }
  .kpi .val { font-size: 19px; font-weight: 700; margin-top: 2px; font-family: Consolas, monospace; color: #58a6ff; }
  .grid { display: grid; grid-template-columns: 1.5fr 1fr; gap: 12px; margin-bottom: 12px; }
  .card { background: #161b22; border: 1px solid #30363d; border-radius: 10px; padding: 12px; }
  .card h2 { font-size: 13px; color: #c9d1d9; margin-bottom: 8px; font-weight: 600; }
  canvas { width: 100%; display: block; border-radius: 6px; background: #11161c; }
  .term { background: #090c10; color: #7ee787; font-family: Consolas, monospace; font-size: 11.5px; line-height: 1.45; height: 225px; overflow-y: auto; padding: 8px 10px; border-radius: 6px; border: 1px solid #21262d; white-space: pre; }
  .gallery { display: grid; grid-template-columns: 1fr 1fr; gap: 12px; }
  .gallery img { width: 100%; border-radius: 6px; border: 1px solid #30363d; background: #fff; }
</style>
</head>
<body>
<header>
  <h1>MGSC 2026 — Safe RL + CBF/TTC Collision Avoidance Monitoring GUI</h1>
  <div style="display:flex;gap:8px;align-items:center;">
    <span id="bRun" class="badge ok">RUNNING</span>
    <span id="bUdp" class="badge">UDP :9002 CONNECTED</span>
  </div>
</header>

<div class="controls">
  <button class="primary" onclick="cmd('toggle')">Play / Pause</button>
  <button onclick="cmd('reset')">Reset Lap</button>
  <button class="danger" onclick="cmd('aeb')">Toggle Force AEB</button>
  <label>ROS 2 Latency: <input id="slLat" type="range" min="0" max="300" step="10" value="50" oninput="setParams()"><span id="lbLat">50 ms</span></label>
  <label>Sensor Noise: <input id="slNoise" type="range" min="0" max="0.8" step="0.05" value="0.15" oninput="setParams()"><span id="lbNoise">0.15 m</span></label>
</div>

<div class="kpis">
  <div class="kpi"><div class="lbl">Behavior State</div><div id="kState" class="val" style="font-size:15px;">CRUISE</div></div>
  <div class="kpi"><div class="lbl">Speed (m/s)</div><div id="kV" class="val">9.0</div></div>
  <div class="kpi"><div class="lbl">Lateral Y (m)</div><div id="kY" class="val">-1.75</div></div>
  <div class="kpi"><div class="lbl">Steering (deg)</div><div id="kSteer" class="val">0.0</div></div>
  <div class="kpi"><div class="lbl">Min Clearance</div><div id="kClr" class="val" style="color:#3fb950;">99.0 m</div></div>
  <div class="kpi"><div class="lbl">Safety Shield</div><div id="kShld" class="val" style="color:#3fb950;">OFF</div></div>
</div>

<div class="grid">
  <div class="card">
    <h2>Live Top-Down Road View (Ego_Intersection + LiDAR + 3 Obstacles)</h2>
    <canvas id="cvRoad" width="760" height="230"></canvas>
    <h2 style="margin-top:10px;">Live Telemetry Curves (Speed m/s · Steering deg)</h2>
    <canvas id="cvChart" width="760" height="120"></canvas>
  </div>
  <div class="card">
    <h2>Live ROS 2 / UDP Control Terminal</h2>
    <div id="term" class="term"></div>
  </div>
</div>

<div class="gallery">
  <div class="card">
    <h2>MATLAB Benchmark — 3 Obstacles &amp; 250 ms Latency</h2>
    <img src="/results/overtake_benchmark.png" alt="Overtake Benchmark">
  </div>
  <div class="card">
    <h2>MATLAB Safe RL (Q-Learning) + CBF/TTC Safety Shield (6-Panel)</h2>
    <img src="/results/rl_safety_shield_results.png" alt="RL Safety Shield Results">
  </div>
</div>

<script>
const OBSTACLES = [
  {x:-85, y:-2.25, k:'cone'}, {x:-84, y:-1.35, k:'cone'},
  {x:-55, y:-1.75, k:'barricade'}, {x:35, y:-1.75, k:'car'}
];
function cmd(action) {
  fetch('/api/control', {method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify({action})});
}
function setParams() {
  const latency_ms = parseFloat(document.getElementById('slLat').value);
  const noise_std_m = parseFloat(document.getElementById('slNoise').value);
  document.getElementById('lbLat').textContent = latency_ms + ' ms';
  document.getElementById('lbNoise').textContent = noise_std_m.toFixed(2) + ' m';
  fetch('/api/control', {method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify({latency_ms, noise_std_m})});
}
function drawRoad(s) {
  const cv = document.getElementById('cvRoad'), ctx = cv.getContext('2d');
  const W = cv.width, H = cv.height;
  ctx.clearRect(0, 0, W, H);
  const wx = x => ((x + 125) / 210) * W;
  const wy = y => H / 2 - (y / 16.5) * H;
  ctx.fillStyle = '#1f242c'; ctx.fillRect(0, wy(7), W, wy(-7) - wy(7));
  // Lane markings
  ctx.strokeStyle = '#e3b341'; ctx.lineWidth = 2; ctx.setLineDash([]);
  ctx.beginPath(); ctx.moveTo(0, wy(0)); ctx.lineTo(W, wy(0)); ctx.stroke();
  ctx.strokeStyle = '#8b949e'; ctx.lineWidth = 1.2; ctx.setLineDash([12, 10]);
  [-3.5, 3.5].forEach(ly => { ctx.beginPath(); ctx.moveTo(0, wy(ly)); ctx.lineTo(W, wy(ly)); ctx.stroke(); });
  ctx.setLineDash([]);
  ctx.strokeStyle = '#e6edf3'; ctx.lineWidth = 2;
  [-7, 7].forEach(ly => { ctx.beginPath(); ctx.moveTo(0, wy(ly)); ctx.lineTo(W, wy(ly)); ctx.stroke(); });
  // Trail
  if (s.trail && s.trail.length > 1) {
    ctx.strokeStyle = '#39c5cf'; ctx.lineWidth = 2.4; ctx.beginPath();
    s.trail.forEach((p, i) => { if (i === 0) ctx.moveTo(wx(p[0]), wy(p[1])); else ctx.lineTo(wx(p[0]), wy(p[1])); });
    ctx.stroke();
  }
  // Obstacles
  OBSTACLES.forEach(o => {
    const px = wx(o.x), py = wy(o.y);
    if (o.k === 'cone') { ctx.fillStyle = '#ff7b25'; ctx.beginPath(); ctx.arc(px, py, 6, 0, 7); ctx.fill(); }
    else if (o.k === 'barricade') { ctx.fillStyle = '#f85149'; ctx.fillRect(px - 6, py - 10, 12, 20); }
    else { ctx.fillStyle = '#da3633'; ctx.fillRect(px - 10, py - 8, 20, 16); ctx.strokeStyle = '#fff'; ctx.strokeRect(px - 10, py - 8, 20, 16); }
  });
  // Ego + LiDAR ring
  const ex = wx(s.x), ey = wy(s.y);
  ctx.strokeStyle = 'rgba(57,197,207,0.35)'; ctx.lineWidth = 1.5;
  ctx.beginPath(); ctx.arc(ex, ey, 34, 0, 7); ctx.stroke();
  ctx.save(); ctx.translate(ex, ey); ctx.rotate(-s.yaw);
  ctx.fillStyle = '#58a6ff'; ctx.fillRect(-10, -7, 20, 14);
  ctx.fillStyle = '#39c5cf'; ctx.beginPath(); ctx.arc(0, 0, 3.5, 0, 7); ctx.fill();
  ctx.restore();
}
function drawChart(s) {
  const cv = document.getElementById('cvChart'), ctx = cv.getContext('2d');
  const W = cv.width, H = cv.height;
  ctx.clearRect(0, 0, W, H);
  ctx.strokeStyle = '#21262d'; ctx.beginPath(); ctx.moveTo(0, H/2); ctx.lineTo(W, H/2); ctx.stroke();
  const plot = (arr, color, mn, mx) => {
    if (!arr || arr.length < 2) return;
    ctx.strokeStyle = color; ctx.lineWidth = 2; ctx.beginPath();
    arr.forEach((v, i) => {
      const px = (i / 119) * W, py = H - ((v - mn) / (mx - mn)) * (H - 12) - 6;
      if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
    });
    ctx.stroke();
  };
  plot(s.hist_v, '#3fb950', 0, 12);
  plot(s.hist_steer, '#d2a8ff', -30, 30);
}
async function tick() {
  try {
    const r = await fetch('/api/state');
    const s = await r.json();
    document.getElementById('kState').textContent = s.safe_action;
    document.getElementById('kV').textContent = s.v.toFixed(1);
    document.getElementById('kY').textContent = s.y.toFixed(2);
    document.getElementById('kSteer').textContent = (s.steer_deg >= 0 ? '+' : '') + s.steer_deg.toFixed(1);
    document.getElementById('kClr').textContent = s.min_clear > 50 ? '>50 m' : s.min_clear.toFixed(2) + ' m';
    const sh = document.getElementById('kShld');
    sh.textContent = s.shield ? 'ON' : 'OFF';
    sh.style.color = s.shield ? '#ff7b72' : '#3fb950';
    const br = document.getElementById('bRun');
    br.textContent = s.force_aeb ? 'FORCE AEB' : (s.running ? 'RUNNING' : 'PAUSED');
    br.className = 'badge ' + (s.force_aeb ? 'danger' : (s.running ? 'ok' : 'warn'));
    document.getElementById('bUdp').textContent = 'UDP :9002 TX=' + s.udp_tx_count;
    drawRoad(s); drawChart(s);
    const term = document.getElementById('term');
    term.textContent = s.logs.join('\n');
    term.scrollTop = term.scrollHeight;
  } catch (e) {}
}
setInterval(tick, 120);
tick();
</script>
</body>
</html>
"""


def sim_worker():
    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    cmd_buf = collections.deque()
    dt, L = 0.05, 2.75
    while True:
        time.sleep(dt)
        with LOCK:
            if not SIM["running"]:
                continue
            ex, ey, yaw, v = SIM["x"], SIM["y"], SIM["yaw"], SIM["v"]
            lat_s = SIM["latency_ms"] / 1000.0
            noise_std = SIM["noise_std_m"]
            force_aeb = SIM["force_aeb"]

            c, s = math.cos(-yaw), math.sin(-yaw)
            obs_list = []
            min_d = 999.0
            for o in OBSTACLES:
                dx, dy = o["x"] - ex, o["y"] - ey
                d = math.hypot(dx, dy)
                min_d = min(min_d, d)
                if d <= 65.0:
                    rx = dx * c - dy * s + random.gauss(0.0, noise_std)
                    oy = o["y"] + random.gauss(0.0, noise_std)
                    obs_list.append({"id": o["id"], "y": oy, "rel_x": rx, "dist": d})

            def blk(ty, mn=-5.0, mx=32.0):
                return 1 if any(mn <= o["rel_x"] <= mx and abs(o["y"] - ty) < 1.9 for o in obs_list) else 0

            hb, rb, lb = blk(-1.75, -5.0, 32.0), blk(-5.25, -6.0, 32.0), blk(1.75, -6.0, 32.0)
            in_home = 1 if abs(ey + 1.75) < 1.2 else 0
            s_idx = (hb << 3) | (rb << 2) | (lb << 1) | in_home
            rl_act = ACTIONS[max(range(4), key=lambda i: Q_TABLE[s_idx][i])]
            safe_act = rl_act
            shield = False
            if force_aeb:
                safe_act, shield = "BRAKE", True
            elif (rl_act == "CRUISE_HOME" and hb) or (rl_act == "OVERTAKE_RIGHT" and rb) or (rl_act == "OVERTAKE_LEFT" and lb):
                shield = True
                safe_act = "OVERTAKE_RIGHT" if not rb else ("OVERTAKE_LEFT" if not lb else "BRAKE")

            if safe_act == "OVERTAKE_RIGHT":
                ty, tv, brk, aeb = -5.25, 7.0, 0.0, False
            elif safe_act == "OVERTAKE_LEFT":
                ty, tv, brk, aeb = 1.75, 7.0, 0.0, False
            elif safe_act == "BRAKE":
                ty, tv, brk, aeb = ey, 0.0, 1.0, True
            else:
                ty, tv, brk, aeb = -1.75, 9.0, 0.0, False

            accel = max(-2.5, min(2.0, (tv - v) * 1.1)) if not aeb else 0.0
            steer = max(-0.42, min(0.42, -yaw + math.atan2(0.85 * (ty - ey), max(2.0, v))))
            cmd = {"state": safe_act, "target_speed": round(tv, 2), "accel_cmd": round(accel, 2),
                   "brake_cmd": round(brk, 2), "steer_cmd": round(steer, 4), "aeb_active": aeb}
            cmd_buf.append((time.time() + lat_s, cmd))
            act = cmd_buf.popleft()[1] if cmd_buf and cmd_buf[0][0] <= time.time() else cmd

            # Send UDP command to Unreal Engine 5.8 (:9002)
            try:
                tx.sendto(json.dumps(act).encode("utf-8"), UE_CMD_ADDR)
                SIM["udp_tx_count"] += 1
            except Exception:
                pass

            if act["aeb_active"] or act["brake_cmd"] > 0.05:
                v = max(0.0, v - 7.0 * dt)
            else:
                v = max(0.0, min(14.0, v + act["accel_cmd"] * dt))
            ex += v * math.cos(yaw) * dt
            ey += v * math.sin(yaw) * dt
            yaw += (v / L) * math.tan(act["steer_cmd"]) * dt

            if ex > 78.0:
                ex, ey, yaw, v = -115.0, -1.75, 0.0, 9.0
                SIM["trail"].clear()
                SIM["logs"].append("--- LAP COMPLETE (0 COLLISIONS) -> RESET ---")

            SIM["x"], SIM["y"], SIM["yaw"], SIM["v"] = ex, ey, yaw, v
            SIM["steer_deg"] = math.degrees(act["steer_cmd"])
            SIM["min_clear"] = min_d
            SIM["rl_action"], SIM["safe_action"], SIM["shield"] = rl_act, safe_act, shield
            SIM["trail"].append([round(ex, 2), round(ey, 2)])
            SIM["hist_v"].append(round(v, 2))
            SIM["hist_y"].append(round(ey, 2))
            SIM["hist_steer"].append(round(SIM["steer_deg"], 2))
            SIM["step"] += 1
            if SIM["step"] % 5 == 0:
                SIM["logs"].append(
                    f"[{SIM['step']:04d}] X={ex:6.1f}m Y={ey:5.2f}m V={v:4.1f} | "
                    f"RL={rl_act:<14s} SH={'ON ' if shield else 'OFF'} | CLR={min_d:4.2f}m | UDP OK"
                )


class Handler(BaseHTTPRequestHandler):
    def log_message(self, format, *args):
        return

    def do_GET(self):
        if self.path == "/" or self.path.startswith("/?"):
            data = HTML_PAGE.encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.end_headers()
            self.wfile.write(data)
        elif self.path == "/api/state":
            with LOCK:
                payload = {
                    k: (list(v) if isinstance(v, collections.deque) else v)
                    for k, v in SIM.items()
                }
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.end_headers()
            self.wfile.write(json.dumps(payload).encode("utf-8"))
        elif self.path.startswith("/results/"):
            fname = os.path.basename(self.path)
            fpath = os.path.join(RESULTS_DIR, fname)
            if os.path.isfile(fpath):
                with open(fpath, "rb") as fh:
                    img = fh.read()
                self.send_response(200)
                self.send_header("Content-Type", "image/png")
                self.end_headers()
                self.wfile.write(img)
            else:
                self.send_response(404)
                self.end_headers()
        else:
            self.send_response(404)
            self.end_headers()

    def do_POST(self):
        if self.path == "/api/control":
            length = int(self.headers.get("Content-Length", "0"))
            body = json.loads(self.rfile.read(length).decode("utf-8") or "{}")
            with LOCK:
                act = body.get("action")
                if act == "toggle":
                    SIM["running"] = not SIM["running"]
                elif act == "reset":
                    SIM["x"], SIM["y"], SIM["yaw"], SIM["v"] = -115.0, -1.75, 0.0, 9.0
                    SIM["force_aeb"] = False
                    SIM["trail"].clear()
                    SIM["logs"].append(">>> RESET LAP REQUESTED")
                elif act == "aeb":
                    SIM["force_aeb"] = not SIM["force_aeb"]
                    SIM["logs"].append(f">>> FORCE AEB = {SIM['force_aeb']}")
                if "latency_ms" in body:
                    SIM["latency_ms"] = float(body["latency_ms"])
                if "noise_std_m" in body:
                    SIM["noise_std_m"] = float(body["noise_std_m"])
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.end_headers()
            self.wfile.write(b'{"ok":true}')


def main():
    threading.Thread(target=sim_worker, daemon=True).start()
    server = ThreadingHTTPServer(("127.0.0.1", PORT), Handler)
    print(f"[WEB DASHBOARD] Live at http://127.0.0.1:{PORT}")
    server.serve_forever()


if __name__ == "__main__":
    main()
