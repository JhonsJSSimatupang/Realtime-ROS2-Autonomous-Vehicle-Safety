# Real-Time ROS 2 Autonomous Vehicle Safety (MGSC 2026)

**MathWorks Global Student Challenge 2026 — Robotics Track**

![HD Ego Vehicle Showcase — Third-Person View with 3D AR Corridor, Rear Backup Camera, and 3D Proximity Radar](results/hero_tpp_hd.jpg)
*Hero Showcase (TPP): Obsidian-black Tesla Model 3 operating in CARLA `Town10HD_Opt` with 32-channel 360° rainbow LiDAR, front and rear ComVis cameras (`CAR 3m`), glare-free 3D AR safety corridor, Google-Maps style navigation radar, 3D Proximity Radar (`REAR : 3.9 m | FRONT: CLEAR`), and real-time reverse auto-stop (`REV_STOP!`).*

A real-time, closed-loop autonomous vehicle collision-avoidance platform integrating **CARLA 0.9.15 (UE 4.26)**, **ROS 2 Middleware (Broker / Publisher / Subscriber + native `rclpy` bridge)**, and **MATLAB / Simulink R2025b** with a **Predictive Causal AI Safety Shield (`PC-Shield`)**, **Dual 360° LiDAR (Front + Rear)**, **Dual RGB Computer Vision (Front + Backup Camera)**, **A\* Cross-City Navigation (`>110 m`)**, **Smart Curbside Shoulder Parking**, and **Reverse Braking (`REV_STOP!`)**.

---

## 10-Minute Final Demo Video (Play Inline on GitHub)

https://github.com/ezra1702/Realtime-ROS2-Autonomous-Vehicle-Safety/raw/main/results/MGSC2026_10MIN_FULL_DEMO_EN.mp4

> Direct file link: **[`results/MGSC2026_10MIN_FULL_DEMO_EN.mp4`](results/MGSC2026_10MIN_FULL_DEMO_EN.mp4)** (`1280×720`, `H.264`, `AAC 44.1 kHz` subtle cabin road audio, `600.0 s`, `32.5 MB`).
> **Storyboard:** `0:00` Opening → `0:20` MATLAB/Simulink Architecture → `1:30` CARLA + MATLAB Live Visualizer → `4:30` ROS 2 (3 Live Terminals) + CARLA + Reverse Camera Demo → `8:50` Robustness Results (`9/9, 0 Collisions`) & Conclusion → `9:40` Outro.

---

## Latest Cockpit & Driving Views (FPP, TPP & Live ROS 2 Stack)

| First-Person Dual-LCD Cockpit (`FPP`) | Third-Person Reverse & Proximity Radar (`TPP`) |
|---|---|
| ![Latest FPP Dual LCD Cockpit](results/hero_fpp_hd.jpg) | ![Latest TPP Reverse & Proximity Radar](results/hero_tpp_hd.jpg) |
| *Updated `FPP` cockpit displaying the Cluster LCD (`km/h`, Gear `P/D`, Fuel `42.4 L / 77%`, predicted range `~229 km`, `L/100km`, TTC bar, live rotating steering wheel) and Infotainment LCD (`ROS 2` link, `SHIELD`, destination `B`, `ComVis`, and `PC-AI` causal risk explanation).* | *Updated `TPP` view demonstrating the glare-free projected 3D AR corridor, rear backup camera with dynamic steering guidelines detecting the approaching red vehicle (`CAR 3m`), and active `REV_STOP!` braking.* |

![Latest Upgraded HUD Paired with 3 Live ROS 2 Terminals](results/latest_ros2_live_hd.jpg)
*Figure 1: Live closed-loop operation pairing the latest Dual-LCD CARLA HUD (left, `11 km/h`, Gear `D`, `REAR: CLEAR`, `FRONT: CLEAR`) with the three active scrolling ROS 2 terminals — Broker `:9100` (green), Publisher `:9101` (blue), and Subscriber `:9102` (yellow).*

---

## One-Click Quick Start (Single Launch)

Judges and teammates only need to run **one** launcher matching their hardware:

| Graphics Profile | One-Click Launcher | CARLA Settings | Recommended Hardware |
|---|---|---|---|
| **HIGH Graphics** | [`START_HIGH_GRAPHICS.bat`](START_HIGH_GRAPHICS.bat) | `Epic` · `1280×720` · `Town10HD_Opt` | Dedicated GPU (RTX 2060 / 3060+ / ≥6 GB VRAM) |
| **LOW Graphics** | [`START_LOW_GRAPHICS.bat`](START_LOW_GRAPHICS.bat) | `Low` · `800×600` · `Town10HD_Opt` | Laptop GPU / GTX 1050 Ti–1650 (2–4 GB VRAM) |

Both launchers automatically start: (1) **CARLA 0.9.15 Server** (`TCP :2000`), (2) **3 ROS 2 Terminals** (`:9100`, `:9101`, `:9102`), (3) **MATLAB R2025b** (`CollisionAvoidanceSystem.slx` + `matlab_ros2_carla_loop.m` on `:9105`), and (4) **CARLA Dual-LCD HUD** (`[V]` FPP/TPP · `[M]` A\* Map · `[B]` Reverse Mode · `[F]` Refuel · `[S]` Mute/Unmute).

---

## PC / Laptop & MATLAB Specifications

| Requirement | Minimum (**LOW Graphics**) | Recommended (**HIGH Graphics**) |
|---|---|---|
| **Operating System** | Windows 10/11 64-bit | Windows 10/11 64-bit (or Ubuntu 22.04 for native ROS 2) |
| **Processor (CPU)** | Intel Core i5 (8th Gen+) / AMD Ryzen 5 | Intel Core i7 (11th Gen+) / AMD Ryzen 7 |
| **Memory (RAM)** | **16 GB** | **32 GB** |
| **Graphics (GPU)** | GTX 1050 Ti / GTX 1650 (4 GB VRAM) | RTX 3060 / 3070 / 4060+ (6–8 GB+ VRAM) |
| **Free Disk Space** | **40 GB SSD** | **60 GB NVMe SSD** |
| **MATLAB Release** | **R2025b** (Simulink + Stateflow MATLAB Function; older releases rebuild via `build_simulink_model.m`; forward-compatible with `R2026+`) | **R2025b+** (optional **System Composer** license unlocks native mode in `build_system_composer_model.m`) |
| **Python Environment** | Conda `carla37` (**Python 3.7.12**), `carla==0.9.15`, `numpy==1.21.6`, `pygame==2.6.1`, `pillow` | Same ([`requirements-carla.txt`](requirements-carla.txt)) |

---

## Paper-Grounded Mathematical Control & Safety Formulation (MATLAB / Simulink)

Every algorithm implemented in [`src/matlab/`](src/matlab/) and [`src/carla/`](src/carla/) is directly grounded in peer-reviewed autonomous-driving and real-time systems literature.

### 1. Kinematic Bicycle Vehicle Model (`Vehicle_Bicycle_Model`)
Matching the Ego Tesla Model 3 wheelbase $L = 2.85\text{ m}$ at discrete control step $\Delta t = 0.05\text{ s}$ ($20\text{ Hz}$):
$$x_{k+1} = x_k + v_{k+1}\cos(\psi_k)\Delta t, \qquad y_{k+1} = y_k + v_{k+1}\sin(\psi_k)\Delta t$$
$$\psi_{k+1} = \psi_k + \frac{v_{k+1}}{L}\tan(\delta_k)\Delta t, \qquad v_{k+1} = \operatorname{clip}\!\left(v_k + a_k \Delta t,\, 0,\, 14.0\right)$$
where emergency braking enforces $a_k = -8.0 \cdot b_k$ whenever brake command $b_k > 0.4$.

### 2. Stanley Lateral Path-Tracking Controller (Hoffmann et al., IEEE ACC 2007)
Given heading error $\psi_e = \operatorname{wrap}(\psi_{\text{target}} - \psi)$ and signed cross-track error $e_{ct} = (\mathbf{p}_{\text{wp}} - \mathbf{p}_{\text{ego}}) \cdot \mathbf{r}_{\text{ego}}$:
$$\delta = \operatorname{clip}\!\left(\psi_e + \arctan\!\left(\frac{k_{\text{stanley}}\,(e_{ct} + y_{\text{offset}})}{\max(v_{\min},\, v)}\right),\, -0.38,\, +0.38\right)$$
with $k_{\text{stanley}} = 1.65$ in live CARLA (`0.85` in Simulink). An anti-double-yellow bias ($+0.38\text{ m}$) keeps Ego strictly centered in legal right-hand lanes away from `SolidSolid` markings.

### 3. Curved Direction-of-Travel Corridor & Latency-Aware Stopping Envelope
*(Vogel, 2003; DTTCNet, IEEE 2024; Casini et al., ECRTS 2019; Macenski et al., Science Robotics 2022)*

Instead of checking only a naive straight line ahead, the corridor follows the instantaneous turning curvature $\kappa = \tan(\delta) / L$:
$$y_{\text{arc}}(x) = \frac{1}{2}\,\kappa\,x^2, \qquad d_{\text{safe}}(v, \Delta t_{\text{ROS2}}) = \max\!\left(5.5,\; 2.5 + v(0.8 + \Delta t_{\text{ROS2}}) + \frac{v^2}{2 a_{\max}}\right)$$
with $a_{\max} = 6.5\text{ m/s}^2$. Time-to-Collision along the swept corridor is:
$$\text{TTC} = \min_{i \in \mathcal{O}_{\text{arc}}} \frac{\max(0.05,\, x_i - 3.2)}{\max(0.3,\, v)}$$
Mandatory AEB braking triggers immediately when $\text{TTC} < 1.8\text{ s}$, a red traffic light is detected by ComVis, the vehicle enters a wrong-way heading ($|\psi_e| > 1.35\text{ rad}$), or the 3D LiDAR detects $\ge 12$ obstacle returns inside the curved stopping envelope.

### 4. Safe Q-Learning Policy + Mandatory CBF/TTC Safety Shield
A discrete $16 \times 4$ Q-table trained over 350 episodes maps a 4-bit occupancy state $s = [b_{\text{home}},\, b_{\text{right}},\, b_{\text{left}},\, b_{\text{lane}}]$ to actions $\{\texttt{CRUISE\_HOME},\, \texttt{OVERTAKE\_RIGHT},\, \texttt{OVERTAKE\_LEFT},\, \texttt{BRAKE}\}$ via:
$$Q(s,a) \leftarrow Q(s,a) + \alpha\left[r + \gamma \max_{a'} Q(s',a') - Q(s,a)\right]$$
Before any action reaches the actuator, the mandatory safety shield verifies lane legality (`wp.get_left_lane()` / `get_right_lane()`, blocking `Solid` / `SolidSolid` crossings) and substitutes `FOLLOW_ACC` when both adjacent lanes are occupied but headway exceeds $d_{\text{safe}}$.

### 5. Predictive Causal AI Safety Shield (`PC-Shield`)
Implemented in [`src/carla/predictive_ai_safety.py`](src/carla/predictive_ai_safety.py), `PC-Shield` runs **multi-horizon counterfactual rollouts** at $t \in \{0.5,\, 1.2,\, 2.0\}\text{ s}$ across 5 candidate maneuvers (`CRUISE`, `GENTLE_SLOW`, `FOLLOW_ACC`, `EVADE_RIGHT`, `HARD_BRAKE`):
- **Pedestrian Behavioral Uncertainty Cones:** $\sigma_{\text{lat}}^{\text{ped}}(t) = 0.45t + 0.85\text{ m}$ (wider than vehicles: $\sigma_{\text{lat}}^{\text{car}}(t) = 0.14t + 1.15\text{ m}$).
- **Composite Causal Risk Score** $R \in [0, 100]$ with live human-readable reason string on the Infotainment LCD (`CLEAR`, `PED_CONE_11M`, `CAR_PATH_9M`, `HOLD_CURB_EDGE`, `CLAMP_DBL_YELLOW`, `WRONG_WAY_GUARD`, `REAR_LIDAR_STOP`).
- **Non-Stalling Preemptive Slowdown (`AI_PRE_SLOW`):** for $42 \le R < 72$, applies gentle braking only while $v > 3.5\text{ m/s}$ and releases brakes below $3.5\text{ m/s}$ so the vehicle never freezes mid-maneuver.

### 6. Rear 3D LiDAR Reverse Braking (`REV_STOP!`) & Smart Shoulder Auto-Park
- **Rear LiDAR Filter:** excludes Ego's own trunk/bumper and flat asphalt (`x < -2.65 m`, `x > -7.0 m`, `|y| < 1.20 m`, `z > -1.15 m`, `≥ 10` returns), eliminating false self-hits and stopping automatically on static props (bins, bollards, walls) and approaching cars within `4.2 m` during reverse (`[B]`).
- **Curbside Shoulder Auto-Park:** when within `32 m` of destination `B`, Ego exits junctions (`EXIT_JUNC`), merges into the rightmost same-direction driving lane (`MERGE_CURB`), and tucks into the right road shoulder (`curb_tuck = clamp(w_lane / 2 + 0.25, 1.25, 2.05) m`) before straightening wheels (`steer = 0.0`) in `PARKED_CURB`.

---

## Formal Architecture Diagrams (Monochrome IEEE/ISO)

![Formal Black and White System Architecture](results/system_architecture_bw_ieee.png)
*Figure 2: Formal monochrome IEEE/ISO closed-loop system architecture separating Layer 1 (CARLA 0.9.15 plant, dual sensors, Dual LCD HMI, ADAS audio), Layer 2 (ROS 2 Publisher `:9101`, Broker `:9100`, Subscriber `:9102`, native `rclpy` bridge), and Layer 3 (Dual Perception, Sensor Fusion, PC-AI Safety Shield, Braking/Auto-Park, Stanley + Safe RL controller, and verification outputs).*

![Formal Black and White Control Pipeline](results/control_pipeline_bw_ieee.png)
*Figure 3: Rigid orthogonal control pipeline from dual sensors through fusion, counterfactual risk scoring, planning, braking/parking arbitration, and Stanley actuation with closed-loop `z⁻¹` feedback.*

---

## Simulink Model-Based Design & Subfunctions

![Upgraded Simulink Block Diagram](results/simulink_block_diagram.png)
*Figure 4: Direct export of [`src/matlab/CollisionAvoidanceSystem.slx`](src/matlab/CollisionAvoidanceSystem.slx) from MATLAB R2025b (`print -sCollisionAvoidanceSystem -dpng -r200`). Includes front/rear LiDAR, dual cameras, `Sensor_Fusion`, `PC_AI_Safety_Shield`, `Behavior_Planner_TTC_AEB`, `Braking_AEB_AutoPark`, `ROS2_Latency_Delay z⁻¹`, `Vehicle_Bicycle_Model`, 5 Scopes, and 2 Displays. Full simulation verified: **521 discrete samples, zero errors, live `/matlab/hello` ROS 2 handshake OK**.*

![All 5 Simulink Subfunctions](results/subfunctions_all_collage.png)
*Figure 5: Zoomed monochrome black-and-white overview of the five core `MATLAB Function` subfunctions inside `CollisionAvoidanceSystem.slx`.*

![MBD Architecture Model](results/system_composer_architecture.png)
*Figure 6: 9-subsystem MBD architecture generated by [`src/matlab/build_system_composer_model.m`](src/matlab/build_system_composer_model.m). Automatically uses **native System Composer** when licensed and falls back cleanly to an equivalent Simulink Subsystem architecture otherwise.*

---

## Quantitative Verification & Robustness Results

### Automated Unit Tests (**10 / 10 PASSED**)
- [`tests/test_safety_and_navigation.py`](tests/test_safety_and_navigation.py) — **5 / 5 PASSED** *(curved hazard brake, `FOLLOW_ACC` fallback, wrong-way override, illegal sidewalk overtake block, A\* junction branching)*.
- [`tests/test_predictive_ai_safety.py`](tests/test_predictive_ai_safety.py) — **5 / 5 PASSED** *(clear road zero override, pedestrian uncertainty cone, obstacle ahead override, double-yellow clamp, latency-inflated stopping envelope)*.

### 9-Scenario ROS 2 Robustness Suite (**0 Collisions, 100.0% Safe Rate**)
![ROS 2 Robustness Suite Results](results/robustness_latency_dropout_chart.png)
*Figure 7: Performance across 9 adverse communication scenarios logged in [`results/robustness_logs.csv`](results/robustness_logs.csv) (`4,320` rows) and [`results/robustness_summary.csv`](results/robustness_summary.csv): Baseline (`0 ms`), Noise (`0.25 m`), Latency (`50–250 ms`), Dropout (`10–20%`), Irregular Jitter (`80 ± 60 ms`), and `1.0 s` ROS 2 Burst Interruption. Every scenario achieved **0 collisions**, **100.0% safe rate**, and **`2.96–3.11 m` minimum obstacle clearance**.*

![MATLAB Live Dashboard](results/matlab_live_dashboard_snapshot.png)
*Figure 8: Live 5-panel MATLAB control dashboard showing obstacle-avoidance trajectory, longitudinal speed tracking, Stanley steering angle, obstacle clearance margin above `1.5 m`, and Safe RL decision states.*

![Safe RL Safety Shield Results](results/rl_safety_shield_results.png)
*Figure 9: 350-episode Q-Learning training convergence, mandatory shield overrides, `100%` safe pass rate across `0–300 ms` latency, overtaking trajectory comparison, learned `16×4` Q-table heatmap, and clearance margin.*

---

## Complete Project Deliverables Checklist

1. **Engineering Documentation:** [SRS & Component Requirements](docs/SRS_AND_COMPONENT_REQUIREMENTS.md) · [ROS 2 Interface Spec](docs/ROS2_INTERFACE_SPEC.md) · [Test Plan & Verification Report](docs/TEST_PLAN_AND_VERIFICATION_REPORT.md) · [Final Report](docs/FINAL_REPORT.md) · [Monochrome IEEE Diagrams](results/system_architecture_bw_ieee.png)
2. **System Implementation:** ROS 2 nodes ([`term_broker.py`](src/term_broker.py), [`term_publisher.py`](src/term_publisher.py), [`term_subscriber.py`](src/term_subscriber.py), native [`ca_bridge`](src/ros2_ws/src/ca_bridge)) · MATLAB scripts ([`src/matlab/`](src/matlab/)) · Simulink models ([`CollisionAvoidanceSystem.slx`](src/matlab/CollisionAvoidanceSystem.slx), [`MGSC2026_Architecture.slx`](src/matlab/MGSC2026_Architecture.slx)) · CARLA simulator ([`carla_mgsc_app.py`](src/carla/carla_mgsc_app.py), [`predictive_ai_safety.py`](src/carla/predictive_ai_safety.py)) · One-click launchers ([`START_HIGH_GRAPHICS.bat`](START_HIGH_GRAPHICS.bat), [`START_LOW_GRAPHICS.bat`](START_LOW_GRAPHICS.bat))
3. **System Testing & Results:** [`src/run_robustness_suite.py`](src/run_robustness_suite.py) · [`results/robustness_logs.csv`](results/robustness_logs.csv) (`4,320` rows) · [`results/robustness_summary.csv`](results/robustness_summary.csv) · Charts & screenshots in [`results/`](results/)
4. **Final Submission:** `README.md` · [`LICENSE`](LICENSE) (MIT/BSD-2-Clause) · [10-Minute Final Demo Video](results/MGSC2026_10MIN_FULL_DEMO_EN.mp4) · [Final Report](docs/FINAL_REPORT.md) · Public GitHub ([`ezra1702`](https://github.com/ezra1702/Realtime-ROS2-Autonomous-Vehicle-Safety) & [`JhonsJSSimatupang`](https://github.com/JhonsJSSimatupang/Realtime-ROS2-Autonomous-Vehicle-Safety))

---

## References
1. Hoffmann, G. M., Tomlin, C. J., Montemerlo, M., & Thrun, S. (2007). *Autonomous Automobile Trajectory Tracking for Off-Road Driving: Controller Design, Experimental Validation and Racing.* IEEE ACC.
2. Vogel, K. (2003). *A Comparison of Headway and Time to Collision as Safety Indicators.* Accident Analysis & Prevention.
3. DTTCNet (2024). *Dynamic Time-to-Collision Network for Autonomous Driving Safety.* IEEE.
4. Macenski, S., Foote, T., Gerkey, B., Lalancette, C., & Woodall, W. (2022). *Robot Operating System 2: Design, Architecture, and Uses in the Wild.* Science Robotics.
5. Casini, D., Blass, T., Lütkeziehmann, I., & Brandenburg, B. B. (2019). *Response-Time Analysis of ROS 2 Processing Chains Under Reservation-Based Scheduling.* ECRTS.
6. Dosovitskiy, A., Ros, G., Codevilla, F., Lopez, A., & Koltun, V. (2017). *CARLA: An Open Urban Driving Simulator.* CoRL.
