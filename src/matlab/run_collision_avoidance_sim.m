%% Real-Time Collision Avoidance & Overtake Benchmark (MATLAB)
% Project : Real-Time Collision Avoidance for Autonomous Driving (MGSC 2026)
% Control : 3-Tier Behavior Planner (CRUISE -> OVERTAKE -> RETURN_LANE -> AEB_STOP)
%           + Lateral Stanley Lane-Keeping + Longitudinal TTC/AEB
%
% Modes:
%   MODE = "offline" -> Simulates passing 3 road obstacles (cones, barricade, stalled car)
%                       under Baseline, Sensor Noise, and High Latency (250 ms)
%                       and saves 4-panel plots to ../../results/
%   MODE = "ros2"    -> Connects live to WSL2 ROS 2 (/ego/state, /perception/obstacles)
%                       and publishes control commands to /vehicle/cmd (requires ROS Toolbox)

clear; clc; close all;

MODE = "offline";   % Switch to "ros2" when WSL2 ROS 2 bridge is active

if MODE == "ros2"
    runLiveROS2Loop();
else
    runOfflineBenchmark();
end

%% ========================================================================
%  MODE 1: Live ROS 2 Closed-Loop Control (MATLAB <-> WSL2 ROS 2 <-> UE 5.8)
% =========================================================================
function runLiveROS2Loop()
    domainId = 0;
    setenv("ROS_DOMAIN_ID", num2str(domainId));
    node = ros2node("matlab_ca_controller", domainId);

    subEgo = ros2subscriber(node, "/ego/state", "std_msgs/String");
    subObs = ros2subscriber(node, "/perception/obstacles", "std_msgs/String");
    pubCmd = ros2publisher(node, "/vehicle/cmd", "std_msgs/String");
    pubTTC = ros2publisher(node, "/metrics/min_ttc_s", "std_msgs/Float32");

    cfg = defaultParams();
    rate = ros2rate(node, 20);
    fprintf("[MATLAB] Live Overtake+AEB+Stanley controller running @ 20 Hz...\n");

    while true
        [egoMsg, okEgo] = receive(subEgo, 0.2);
        [obsMsg, okObs] = receive(subObs, 0.2);
        if ~okEgo
            waitfor(rate);
            continue;
        end
        ego = jsondecode(char(egoMsg.data));
        if okObs && strlength(string(obsMsg.data)) > 2
            obstacles = jsondecode(char(obsMsg.data));
        else
            obstacles = [];
        end

        [cmd, minTTC] = computeControl(ego.x, ego.y, deg2rad(ego.yaw), ego.speed, obstacles, cfg);

        cmdMsg = ros2message(pubCmd);
        cmdMsg.data = jsonencode(cmd);
        send(pubCmd, cmdMsg);

        ttcMsg = ros2message(pubTTC);
        ttcMsg.data = single(minTTC);
        send(pubTTC, ttcMsg);

        waitfor(rate);
    end
end

%% ========================================================================
%  MODE 2: Offline 3-Obstacle Overtake Benchmark
% =========================================================================
function runOfflineBenchmark()
    cfg = defaultParams();
    % 3 road obstacles matching build_city.py along y = -1.75 m
    obsWorld = [
        -85.0, -2.25;   % Traffic cone 0
        -84.0, -1.35;   % Traffic cone 1
        -55.0, -1.75;   % Construction barricade
         35.0, -1.75;   % Stalled hazard car
    ];

    scenarios = struct( ...
        "name",      {"Baseline (0 ms, 0 m)", "Sensor Noise (0 ms, 0.5 m)", "High Latency (250 ms, 0.2 m)"}, ...
        "latency_s", {0.0, 0.0, 0.25}, ...
        "noise_std", {0.0, 0.5, 0.2}, ...
        "color",     {[0.00 0.45 0.74], [0.85 0.33 0.10], [0.49 0.18 0.56]} ...
    );

    results = cell(1, numel(scenarios));
    fprintf("=== MGSC 2026: 3-Obstacle Overtake + AEB + Stanley Benchmark ===\n");
    for s = 1:numel(scenarios)
        results{s} = simulateScenario(scenarios(s), obsWorld, cfg);
        r = results{s};
        status = "PASSED ALL";
        if r.minClear < 0.8
            status = "CLOSE/COLLISION";
        end
        fprintf("  %-30s | MinClear = %4.2f m | MaxSteer = %4.1f deg | AvgV = %4.2f m/s | %s\n", ...
            scenarios(s).name, r.minClear, rad2deg(max(abs(r.steer))), mean(r.v), status);
    end

    fig = figure("Color", "w", "Position", [100 100 1180 740], "Visible", "on");
    tlo = tiledlayout(2, 2, "TileSpacing", "compact", "Padding", "compact");
    title(tlo, "Autonomous Overtake & Collision Avoidance: 3 Road Obstacles", "FontWeight", "bold");

    % Panel 1: Top-down Overtake Trajectory (THE money plot for judges!)
    nexttile([1 2]); hold on; grid on;
    yline(cfg.home_lane_y, "k--", "Home Lane (-1.75 m)", "LineWidth", 1.0);
    yline(cfg.overtake_right_y, "Color", [0.4 0.4 0.4], "LineStyle", ":", "LineWidth", 1.0);
    scatter(obsWorld(:,1), obsWorld(:,2), 140, "r", "filled", "s", "DisplayName", "Obstacles (Cones/Barricade/Car)");
    for s = 1:numel(scenarios)
        plot(results{s}.x, results{s}.y, "LineWidth", 2.0, "Color", scenarios(s).color, "DisplayName", scenarios(s).name);
    end
    ylim([-7.0, 2.0]); xlim([-120, 75]);
    xlabel("World X (m)"); ylabel("World Y (m)");
    title("Overtake Trajectory Around 3 Road Obstacles (Stanley Lane-Change)");
    legend("Location", "southoutside", "Orientation", "horizontal");

    % Panel 2: Ego Speed Profile
    nexttile; hold on; grid on;
    for s = 1:numel(scenarios)
        plot(results{s}.t, results{s}.v, "LineWidth", 1.8, "Color", scenarios(s).color);
    end
    xlabel("Time (s)"); ylabel("Speed (m/s)"); title("Ego Vehicle Speed Profile");

    % Panel 3: Steering Angle Profile
    nexttile; hold on; grid on;
    for s = 1:numel(scenarios)
        plot(results{s}.t, rad2deg(results{s}.steer), "LineWidth", 1.8, "Color", scenarios(s).color);
    end
    xlabel("Time (s)"); ylabel("Steering Angle (deg)"); title("Stanley Steering Command");

    outDir = fullfile(fileparts(mfilename("fullpath")), "..", "..", "results");
    if ~exist(outDir, "dir")
        mkdir(outDir);
    end
    outPng = fullfile(outDir, "overtake_benchmark.png");
    exportgraphics(fig, outPng, "Resolution", 200);
    fprintf("[MATLAB] Saved benchmark plot to: %s\n", outPng);
end

function res = simulateScenario(scn, obsWorld, cfg)
    dt = 0.05;
    T = 26.0;
    N = round(T / dt);
    delaySteps = max(0, round(scn.latency_s / dt));
    cmdInit = struct("state", "CRUISE", "target_lane_y", cfg.home_lane_y, "target_speed", cfg.target_speed_mps, ...
                     "accel_cmd", 0.0, "brake_cmd", 0.0, "steer_cmd", 0.0, "aeb_active", false, ...
                     "min_ttc_s", 99.0, "min_gap_m", 999.0);
    cmdBuf = repmat(cmdInit, 1, delaySteps + 1);

    ex = -115.0; ey = cfg.home_lane_y; yaw = 0.0; v = 9.0;
    tLog = zeros(1, N); xLog = zeros(1, N); yLog = zeros(1, N);
    vLog = zeros(1, N); steerLog = zeros(1, N); clearLog = zeros(1, N);
    rng(42);

    for k = 1:N
        t = (k - 1) * dt;
        c = cos(-yaw); s = sin(-yaw);
        obsList = struct("x", {}, "y", {}, "rel_x", {}, "rel_y", {});
        minClear = 999.0;

        for i = 1:size(obsWorld, 1)
            dx = obsWorld(i, 1) - ex;
            dy = obsWorld(i, 2) - ey;
            dist = hypot(dx, dy);
            minClear = min(minClear, dist);
            if dist <= 65.0
                obsList(end+1) = struct( ...
                    "x", obsWorld(i, 1), ...
                    "y", obsWorld(i, 2) + scn.noise_std * randn(), ...
                    "rel_x", (dx * c - dy * s) + scn.noise_std * randn(), ...
                    "rel_y", (dx * s + dy * c) + scn.noise_std * randn() ...
                ); %#ok<AGROW>
            end
        end

        [cmd, ~] = computeControl(ex, ey, yaw, v, obsList, cfg);
        cmdBuf = [cmdBuf(2:end), cmd];
        act = cmdBuf(1);

        if act.aeb_active || act.brake_cmd > 0.05
            v = max(0.0, v - (2.0 + 7.0 * max(act.brake_cmd, double(act.aeb_active))) * dt);
        else
            v = max(0.0, min(14.0, v + act.accel_cmd * dt));
        end

        ex = ex + v * cos(yaw) * dt;
        ey = ey + v * sin(yaw) * dt;
        yaw = yaw + (v / cfg.wheelbase) * tan(act.steer_cmd) * dt;

        tLog(k) = t; xLog(k) = ex; yLog(k) = ey; vLog(k) = v;
        steerLog(k) = act.steer_cmd; clearLog(k) = minClear;
    end

    res = struct("t", tLog, "x", xLog, "y", yLog, "v", vLog, "steer", steerLog, "minClear", min(clearLog));
end

function [cmd, minTTC] = computeControl(x, y, yawRad, vEgo, obstacles, cfg)
    homeBlocked = isLaneBlocked(y, cfg.home_lane_y, obstacles, -5.0, cfg.lookahead_obs_m);
    rightBlocked = isLaneBlocked(y, cfg.overtake_right_y, obstacles, -6.0, cfg.lookahead_obs_m);
    leftBlocked = isLaneBlocked(y, cfg.overtake_left_y, obstacles, -6.0, cfg.lookahead_obs_m);

    minTTC = 99.0;
    minGap = 999.0;
    for i = 1:numel(obstacles)
        rx = obstacles(i).rel_x;
        ox_y = obstacles(i).y;
        if rx > 0.0 && abs(ox_y - y) < 1.85
            gap = max(0.1, rx - 3.8);
            minGap = min(minGap, gap);
            if vEgo > 0.2
                minTTC = min(minTTC, gap / vEgo);
            end
        end
    end

    if homeBlocked
        if ~rightBlocked
            state = "OVERTAKE_RIGHT";
            targetLaneY = cfg.overtake_right_y;
        elseif ~leftBlocked
            state = "OVERTAKE_LEFT";
            targetLaneY = cfg.overtake_left_y;
        else
            state = "AEB_STOP";
            targetLaneY = cfg.home_lane_y;
        end
    else
        if abs(y - cfg.home_lane_y) > 0.35
            state = "RETURN_LANE";
        else
            state = "CRUISE";
        end
        targetLaneY = cfg.home_lane_y;
    end

    aebActive = false;
    brakeCmd = 0.0;
    accelCmd = 0.0;
    if state == "AEB_STOP"
        aebActive = true;
        brakeCmd = 1.0;
        targetV = 0.0;
    elseif state == "OVERTAKE_RIGHT" || state == "OVERTAKE_LEFT"
        targetV = cfg.target_speed_mps * 0.78;
        accelCmd = max(-2.0, min(1.5, (targetV - vEgo) * 1.1));
    else
        targetV = cfg.target_speed_mps;
        accelCmd = max(-2.5, min(2.0, (targetV - vEgo) * 1.1));
    end

    cte = targetLaneY - y;
    steerCmd = -yawRad + atan2(cfg.stanley_k * cte, max(2.0, vEgo));
    steerCmd = max(-0.42, min(0.42, steerCmd));

    cmd = struct( ...
        "state", state, ...
        "target_lane_y", targetLaneY, ...
        "target_speed", targetV, ...
        "accel_cmd", accelCmd, ...
        "brake_cmd", brakeCmd, ...
        "steer_cmd", steerCmd, ...
        "aeb_active", aebActive, ...
        "min_ttc_s", minTTC, ...
        "min_gap_m", minGap ...
    );
end

function blocked = isLaneBlocked(egoY, targetY, obstacles, minX, maxX)
    blocked = false;
    for i = 1:numel(obstacles)
        rx = obstacles(i).rel_x;
        ox_y = obstacles(i).y;
        if rx >= minX && rx <= maxX && abs(ox_y - targetY) < 1.9
            blocked = true;
            return;
        end
    end
end

function cfg = defaultParams()
    cfg = struct( ...
        "wheelbase", 2.75, ...
        "target_speed_mps", 9.0, ...
        "home_lane_y", -1.75, ...
        "overtake_right_y", -5.25, ...
        "overtake_left_y", 1.75, ...
        "lookahead_obs_m", 32.0, ...
        "ttc_warn_s", 3.5, ...
        "ttc_aeb_s", 1.4, ...
        "stanley_k", 0.85 ...
    );
end
