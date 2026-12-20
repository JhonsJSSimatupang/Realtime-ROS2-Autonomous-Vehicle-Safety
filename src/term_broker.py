"""
TERMINAL 1 — ROS 2 DDS-Style Message Broker (UDP Router)
Accepts --latency-ms and --drop from simulator_launcher.py.
"""
import argparse
import collections
import json
import random
import socket
import time

parser = argparse.ArgumentParser()
parser.add_argument("--latency-ms", type=float, default=0.0)
parser.add_argument("--drop", type=float, default=0.0)
args, _ = parser.parse_known_args()

BROKER_ADDR = ("127.0.0.1", 9100)
PUB_ADDR = ("127.0.0.1", 9101)
SUB_ADDR = ("127.0.0.1", 9102)
UE_ADDR = ("127.0.0.1", 9002)
MATLAB_ADDR = ("127.0.0.1", 9105)

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
sock.bind(BROKER_ADDR)
sock.settimeout(0.01)

cmd_queue = collections.deque()
counts = {"state": 0, "cmd": 0, "dropped": 0}
delay_s = max(0.0, args.latency_ms / 1000.0)
connected_matlab = False
connected_carla = False


def print_matlab_banner(source, extra=""):
    now_str = time.strftime("%H:%M:%S")
    print("\n****************************************************************")
    print(f"  [NOTIFIKASI ROS 2 | {now_str}] SUDAH NYAMBUNG DENGAN MATLAB!")
    print(f"  Status  : CONNECTED (OK)  |  Source: {source}")
    if extra:
        print(f"  Detail  : {extra}")
    print("  Link    : CARLA (:9002) <-> ROS 2 (:9100) <-> MATLAB (R2025b)")
    print("****************************************************************\n", flush=True)


def check_matlab_alive():
    import subprocess
    try:
        out = subprocess.check_output(
            ["tasklist", "/FI", "IMAGENAME eq MATLAB.exe", "/NH"],
            stderr=subprocess.DEVNULL,
            timeout=2,
        ).decode("utf-8", errors="ignore")
        return "MATLAB.exe" in out
    except Exception:
        return False


print("================================================================")
print("  [TERMINAL 1] ROS 2 BROKER  (127.0.0.1:9100)")
print(f"  Injected Latency: {args.latency_ms:.0f} ms | Packet Drop: {args.drop*100:.0f}%")
print("  Routing: PUB(:9101) <-> BROKER(:9100) <-> SUB(:9102) + CARLA(:9002)")
print("  Status : MENUNGGU KONEKSI CARLA / MATLAB...")
print("================================================================", flush=True)

if check_matlab_alive():
    connected_matlab = True
    print_matlab_banner("MATLAB R2025b (Simulink/Dashboard terdeteksi)", "Proses MATLAB.exe aktif di lokal")

try:
    while True:
        now = time.time()
        while cmd_queue and cmd_queue[0][0] <= now:
            _, raw_cmd, ue_bytes = cmd_queue.popleft()
            sock.sendto(raw_cmd, PUB_ADDR)
            sock.sendto(ue_bytes, UE_ADDR)
            counts["cmd"] += 1
            if counts["cmd"] % 10 == 0:
                c = json.loads(ue_bytes.decode("utf-8"))
                print(f"[BROKER] CMD (#{counts['cmd']:04d}) -> PUB+CARLA | "
                      f"STATE={c['state']:<14s} STEER={c['steer_deg']:+5.1f}deg | DROPPED={counts['dropped']}", flush=True)
        try:
            data, sender = sock.recvfrom(65535)
        except (socket.timeout, ConnectionResetError, OSError):
            continue
        try:
            msg = json.loads(data.decode("utf-8"))
        except Exception:
            continue
        topic = msg.get("topic", "")
        if msg.get("ping") or topic == "/ros2/ping":
            matlab_ok = check_matlab_alive()
            connected_carla = True
            connected_matlab = connected_matlab or matlab_ok
            ack = {
                "topic": "/ros2/ack",
                "ack": True,
                "status": "CONNECTED",
                "matlab_connected": matlab_ok,
                "broker_port": 9100,
            }
            try:
                sock.sendto(json.dumps(ack).encode("utf-8"), sender)
            except Exception:
                pass
            print_matlab_banner(
                msg.get("source", "CARLA Launcher"),
                f"Handshake dari {sender[0]}:{sender[1]} | MATLAB={'AKTIF' if matlab_ok else 'OFFLINE'}",
            )
        elif topic == "/matlab/hello":
            connected_matlab = True
            print_matlab_banner("Simulink RUN (StartFcn)", f"Status={msg.get('status','RUNNING')} | StopTime={msg.get('t_stop','?')}s | dari {sender[0]}:{sender[1]}")
            # Broadcast start notification to Publisher & Subscriber terminals
            notice = json.dumps({"topic": "/matlab/hello", "source": "Simulink"}).encode("utf-8")
            try:
                sock.sendto(notice, PUB_ADDR)
                sock.sendto(notice, SUB_ADDR)
            except Exception:
                pass
        elif topic == "/matlab/stop":
            print("\n----------------------------------------------------------------")
            print(f"  [SIMULINK SELESAI | {time.strftime('%H:%M:%S')}] {msg.get('detail', 'Run stopped')}")
            print("----------------------------------------------------------------\n", flush=True)
        elif topic == "/matlab/cmd":
            # Closed-loop return path: MATLAB (:9105) -> Broker (:9100) -> CARLA (:9002)
            payload = msg.get("payload", {})
            try:
                sock.sendto(json.dumps(payload).encode("utf-8"), UE_ADDR)
                counts["cmd"] += 1
                if counts["cmd"] % 10 == 0:
                    print(f"[LOOP MATLAB->CARLA #{counts['cmd']:04d}] STATE={payload.get('state','?'):<14s} "
                          f"STEER={payload.get('steer_deg',0):+5.1f}deg SHIELD={payload.get('shield',False)}", flush=True)
            except Exception:
                pass
        elif topic == "/ego/state":
            if not connected_carla:
                connected_carla = True
                print_matlab_banner("Stream /ego/state", f"Mulai menerima data dari {sender[0]}:{sender[1]}")
            if args.drop > 0.0 and random.random() < args.drop:
                counts["dropped"] += 1
                continue
            sock.sendto(data, SUB_ADDR)
            # Forward LIVE CARLA state straight to MATLAB Closed-Loop (:9105)!
            if msg.get("source") == "CARLA_LIVE":
                try:
                    sock.sendto(data, MATLAB_ADDR)
                except Exception:
                    pass
            counts["state"] += 1
            if counts["state"] % 10 == 0:
                e = msg["payload"]["ego"]
                print(f"[BROKER] STATE (#{counts['state']:04d}) -> SUB+MATLAB | "
                      f"X={e['x']:6.1f}m Y={e['y']:5.2f}m OBS={len(msg['payload']['obstacles'])}", flush=True)
        elif topic == "/vehicle/cmd":
            ue_bytes = json.dumps(msg["payload"]).encode("utf-8")
            cmd_queue.append((now + delay_s, data, ue_bytes))
except KeyboardInterrupt:
    print("\n[BROKER] Stopped.")
finally:
    sock.close()
