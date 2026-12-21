# ROS 2 Interface Specification

**Project:** Real-Time ROS 2 Autonomous Vehicle Safety System (MGSC 2026)  
**Transport (Active Demo):** UDP JSON Pub/Sub/Broker (`127.0.0.1`)  
**Transport (Native Package):** ROS 2 DDS (`std_msgs/String`, `std_msgs/Float32`) via `src/ros2_ws/src/ca_bridge/`  

---

## 1. Port & Node Topology

| Node / Process | File | Bind / Listen Port | Target Port(s) |
|---|---|---|---|
| **CARLA HUD** | `src/carla/carla_mgsc_app.py` | UDP `0.0.0.0:9002` | Broker `:9100` |
| **ROS 2 Broker** | `src/term_broker.py` | UDP `127.0.0.1:9100` | Sub `:9102`, Pub `:9101`, MATLAB `:9105`, CARLA `:9002` |
| **ROS 2 Publisher** | `src/term_publisher.py` | UDP `127.0.0.1:9101` | Broker `:9100` |
| **ROS 2 Subscriber** | `src/term_subscriber.py` | UDP `127.0.0.1:9102` | Broker `:9100` |
| **MATLAB Closed-Loop** | `src/matlab/matlab_ros2_carla_loop.m` | UDP `:9105` | Broker `:9100` |
| **Native `ue_bridge_node`** | `ca_bridge/ue_bridge_node.py` | UDP `0.0.0.0:9001` | UE/CARLA `:9002` |

---

## 2. Coordinate Frame Convention

- **Ego Frame:** `rel_x` = forward (`+m`), `rel_y` = right (`+m` in CARLA), `z` = up (`+m`).
- **Angles:** `yaw` in degrees inside `ego.yaw`; `heading_err` and `steer_cmd` in **radians**; `steer_deg` in **degrees**.
- **Velocities:** meters per second (`m/s`).
- **Timing:** nominal loop rate `10–20 Hz` (`dt = 0.05 s`).

---

## 3. Topic Catalog & JSON Schemas

### 3.1 `/ego/state` (CARLA / Publisher → Broker → Subscriber & MATLAB)
```json
{
  "topic": "/ego/state",
  "seq": 602,
  "source": "CARLA_LIVE",
  "payload": {
    "ego": { "x": -12.4, "y": 5.1, "yaw": 90.0, "speed": 7.6 },
    "heading_err": 0.04,
    "cross_track_err": -0.12,
    "red_light": false,
    "destination": { "name": "Harbor Boulevard", "x": 85.0, "y": 12.0, "dist_m": 109.0 },
    "comvis": {
      "cars": 3,
      "persons": 2,
      "red_light": false,
      "detections": [
        { "kind": "CAR", "u": 160.2, "v": 95.4, "dist": 18.5 }
      ]
    },
    "safety": {
      "lidar_front_block": false,
      "lidar_arc_hits": 0,
      "d_safe_m": 13.02,
      "wrong_way": false,
      "steer_arc_deg": -3.2,
      "shield": false,
      "min_ttc": 99.0,
      "can_left": true,
      "can_right": false
    },
    "obstacles": [
      { "id": "42", "y": 5.0, "rel_x": 14.2, "rel_y": 0.1, "kind": "CAR" }
    ]
  }
}
```

### 3.2 `/matlab/cmd` (MATLAB → Broker → CARLA)
```json
{
  "topic": "/matlab/cmd",
  "source": "MATLAB_CLOSED_LOOP",
  "seq": 602,
  "payload": {
    "source": "MATLAB_CLOSED_LOOP",
    "state": "CRUISE_HOME",
    "rl_action": "CRUISE_HOME",
    "shield": false,
    "throttle": 0.35,
    "brake_cmd": 0.0,
    "steer_cmd": -0.0558,
    "steer_deg": -3.2,
    "min_ttc": 99.0
  }
}
```
Allowed `state` values: `CRUISE_HOME`, `OVERTAKE_RIGHT`, `OVERTAKE_LEFT`, `FOLLOW_ACC`, `BRAKE`, `ARRIVED_B`.

### 3.3 `/vehicle/cmd` (Subscriber → Broker → Publisher & Simulator)
Uses the same actuator payload (`state`, `rl_action`, `shield`, `target_speed`, `accel_cmd`, `brake_cmd`, `steer_cmd`, `steer_deg`, `aeb_active`).

### 3.4 Lifecycle & Handshake Topics
- `/ros2/ping` → Broker replies `/ros2/ack` with `{"topic":"/ros2/ack","ack":true,"status":"CONNECTED","matlab_connected":true,"broker_port":9100}`.
- `/matlab/hello` → Broadcast to Publisher (`:9101`) & Subscriber (`:9102`) when Simulink/MATLAB starts.
- `/matlab/stop` → Logged by Broker when Simulink simulation finishes (includes final `END X/Y/V`).

### 3.5 Native ROS 2 Topics (`ca_bridge`)
- `/ego/state` (`std_msgs/String`, JSON)
- `/perception/obstacles` (`std_msgs/String`, JSON)
- `/metrics/latency_ms` (`std_msgs/Float32`)
- `/vehicle/cmd` (`std_msgs/String`, JSON)
- Dynamic parameters: `noise_std_m` (float), `latency_ms` (float), `drop_prob` (float `[0..1]`).
