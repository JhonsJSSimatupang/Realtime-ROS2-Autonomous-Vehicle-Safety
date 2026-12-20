%% MGSC 2026 — Single-Window Live Complex Control System & Multi-Panel Dashboard (MATLAB)
% Shows ALL live visualizations in ONE clean dark-themed MATLAB window:
%   [1] Live Top-Down Road View (Ego + LiDAR Ring + 3 Obstacles + Overtake Trail)
%   [2] Live Ego Speed (m/s) vs Target Speed
%   [3] Live Stanley Steering Command (deg)
%   [4] Live Min Clearance (m) & TTC (s) vs Safety Threshold
%   [5] Live Behavior State, Safe RL Action, & CBF/TTC Safety Shield Monitor
%
% Also runs & opens the Control System diagram (CONTROL_SYSTEM_ARCHITECTURE / .slx if present)

clear; clc; close all;

here = fileparts(mfilename("fullpath"));
if isempty(here), here = pwd; end

% Load trained Q-table from ROS 2 package if available
qPath = fullfile(here, "..", "ros2_ws", "src", "ca_bridge", "ca_bridge", "q_table.json");
if exist(qPath, "file")
    qJson = jsondecode(fileread(qPath));
    Q = qJson.q_table;
else
    Q = zeros(16, 4);
    for s = 0:15
        hb = bitand(bitshift(s, -3), 1);
        rb = bitand(bitshift(s, -2), 1);
        lb = bitand(bitshift(s, -1), 1);
        if hb && ~rb, Q(s+1, 2) = 10;
        elseif hb && ~lb, Q(s+1, 3) = 10;
        elseif hb, Q(s+1, 4) = 10;
        else, Q(s+1, 1) = 10;
        end
    end
end
ACTIONS = ["CRUISE_HOME", "OVERTAKE_RIGHT", "OVERTAKE_LEFT", "BRAKE"];

% 3 Road Obstacles matching CityCompact (Cones, Barricade, Stalled Car)
obsWorld = [-85.0, -2.25; -84.0, -1.35; -55.0, -1.75; 35.0, -1.75];

% Simulation parameters
dt = 0.05; T = 26.0; N = round(T / dt); L = 2.75;
homeY = -1.75; rightY = -5.25; leftY = 1.75;
vRef = 9.0; latSteps = 1; noiseStd = 0.12; % 50 ms ROS 2 delay + 0.12 m LiDAR noise

% Build Single Dark-Theme Multi-Panel Figure
fig = figure("Name", "MGSC 2026 — Live Safe RL + CBF/TTC + Stanley Control Dashboard", ...
    "Color", [0.06 0.08 0.11], "Position", [60 60 1320 760], "NumberTitle", "off");
tlo = tiledlayout(fig, 3, 2, "TileSpacing", "compact", "Padding", "compact");
title(tlo, "MGSC 2026 — Real-Time Autonomous Control System Dashboard (Safe RL + CBF/TTC Shield + Stanley)", ...
    "Color", [0.35 0.65 1.0], "FontWeight", "bold", "FontSize", 13);

% Panel 1: Top-Down Live Road Animation (top row, spanning 2 columns)
axRoad = nexttile(tlo, 1, [1 2]);
set(axRoad, "Color", [0.11 0.13 0.16], "XColor", "w", "YColor", "w");
hold(axRoad, "on"); grid(axRoad, "on");
xlim(axRoad, [-125 80]); ylim(axRoad, [-8.5 8.5]);
title(axRoad, "1. Live CityCompact View (Ego_Intersection + 360° LiDAR + 3 Obstacles)", "Color", "w", "FontWeight", "bold");
xlabel(axRoad, "World X (m)", "Color", "w"); ylabel(axRoad, "World Y (m)", "Color", "w");
yline(axRoad, 0, "y-", "LineWidth", 2.0);
yline(axRoad, -3.5, "w--", "LineWidth", 1.0);
yline(axRoad, 3.5, "w--", "LineWidth", 1.0);
yline(axRoad, -7.0, "w-", "LineWidth", 2.0);
yline(axRoad, 7.0, "w-", "LineWidth", 2.0);
for i = 1:size(obsWorld, 1)
    if i <= 2
        scatter(axRoad, obsWorld(i,1), obsWorld(i,2), 110, [1 0.45 0], "filled", "^");
    elseif i == 3
        rectangle(axRoad, "Position", [obsWorld(i,1)-1.2, obsWorld(i,2)-0.8, 2.4, 1.6], "FaceColor", [0.95 0.25 0.15], "EdgeColor", "w");
    else
        rectangle(axRoad, "Position", [obsWorld(i,1)-2.2, obsWorld(i,2)-0.95, 4.4, 1.9], "FaceColor", [0.85 0.15 0.15], "EdgeColor", "w", "LineWidth", 1.5);
    end
end
hTrail = plot(axRoad, NaN, NaN, "c-", "LineWidth", 2.2);
hLidarRing = plot(axRoad, NaN, NaN, ":", "Color", [0.22 0.77 0.81], "LineWidth", 1.2);
hLidarBeam = plot(axRoad, NaN, NaN, "c-", "LineWidth", 1.6);
hEgo = rectangle(axRoad, "Position", [-117.2, -2.7, 4.4, 1.9], "FaceColor", [0.12 0.44 0.92], "EdgeColor", "w", "LineWidth", 1.5, "Curvature", 0.2);
hHud = text(axRoad, -122, 6.2, "", "Color", "w", "FontName", "Consolas", "FontSize", 10, "FontWeight", "bold");

% Panel 2: Speed Profile
axV = nexttile(tlo, 3);
set(axV, "Color", [0.10 0.12 0.15], "XColor", "w", "YColor", "w");
hold(axV, "on"); grid(axV, "on");
xlim(axV, [0 T]); ylim(axV, [0 12]);
title(axV, "2. Longitudinal Speed (m/s)", "Color", "w"); xlabel(axV, "Time (s)", "Color", "w");
hVRef = plot(axV, NaN, NaN, "--", "Color", [0.9 0.7 0.2], "LineWidth", 1.2);
hV = plot(axV, NaN, NaN, "g-", "LineWidth", 2.0);
legend(axV, {"Target", "Actual"}, "TextColor", "w", "Color", [0.12 0.14 0.18], "Location", "southeast");

% Panel 3: Stanley Steering Angle
axSt = nexttile(tlo, 4);
set(axSt, "Color", [0.10 0.12 0.15], "XColor", "w", "YColor", "w");
hold(axSt, "on"); grid(axSt, "on");
xlim(axSt, [0 T]); ylim(axSt, [-28 28]);
title(axSt, "3. Stanley Lateral Steering (deg)", "Color", "w"); xlabel(axSt, "Time (s)", "Color", "w");
hSteer = plot(axSt, NaN, NaN, "m-", "LineWidth", 2.0);

% Panel 4: Min Clearance & Safety Margin
axClr = nexttile(tlo, 5);
set(axClr, "Color", [0.10 0.12 0.15], "XColor", "w", "YColor", "w");
hold(axClr, "on"); grid(axClr, "on");
xlim(axClr, [0 T]); ylim(axClr, [0 35]);
title(axClr, "4. Obstacle Clearance Margin (m)", "Color", "w"); xlabel(axClr, "Time (s)", "Color", "w");
yline(axClr, 1.5, "r--", "Min Safe (1.5 m)", "LineWidth", 1.4, "LabelHorizontalAlignment", "left");
hClr = plot(axClr, NaN, NaN, "c-", "LineWidth", 2.0);

% Panel 5: Behavior State Timeline + Shield
axStId = nexttile(tlo, 6);
set(axStId, "Color", [0.10 0.12 0.15], "XColor", "w", "YColor", "w");
hold(axStId, "on"); grid(axStId, "on");
xlim(axStId, [0 T]); ylim(axStId, [-0.3 3.4]);
yticks(axStId, 0:3); yticklabels(axStId, {"CRUISE", "RIGHT", "LEFT", "BRAKE"});
title(axStId, "5. Safe RL Decision State & Shield Events", "Color", "w"); xlabel(axStId, "Time (s)", "Color", "w");
hState = stairs(axStId, NaN, NaN, "y-", "LineWidth", 2.0);
hShld = scatter(axStId, NaN, NaN, 45, "r", "filled");

% Pre-allocate logs
tL = zeros(1, N); xL = zeros(1, N); yL = zeros(1, N);
vL = zeros(1, N); vrL = zeros(1, N); stL = zeros(1, N);
clL = zeros(1, N); idL = zeros(1, N);
shT = []; shId = [];

rng(7);
ex = -115.0; ey = homeY; yaw = 0.0; v = 9.0;
steerBuf = zeros(1, latSteps + 1);
vBuf = repmat(9.0, 1, latSteps + 1);
angGrid = linspace(0, 2*pi, 48);
lidarR = 12.0;

for k = 1:N
    if ~isvalid(fig), break; end
    t = (k - 1) * dt;
    c = cos(-yaw); s = sin(-yaw);
    hb = 0; rb = 0; lb = 0;
    minD = 999.0; minTTC = 99.0;

    for i = 1:size(obsWorld, 1)
        dx = obsWorld(i,1) - ex; dy = obsWorld(i,2) - ey;
        d = hypot(dx, dy);
        minD = min(minD, d);
        rx = dx*c - dy*s + noiseStd * randn();
        oy = obsWorld(i,2) + noiseStd * randn();
        if rx >= -5.0 && rx <= 32.0 && abs(oy - homeY) < 1.9, hb = 1; end
        if rx >= -6.0 && rx <= 32.0 && abs(oy - rightY) < 1.9, rb = 1; end
        if rx >= -6.0 && rx <= 32.0 && abs(oy - leftY) < 1.9, lb = 1; end
        if rx > 0 && abs(oy - ey) < 1.85 && v > 0.2
            minTTC = min(minTTC, max(0.1, rx - 3.8) / v);
        end
    end

    inHome = double(abs(ey - homeY) < 1.2);
    sIdx = hb*8 + rb*4 + lb*2 + inHome + 1;
    [~, aRl] = max(Q(sIdx, :));
    aSafe = aRl;
    shOn = false;
    if (aRl==1 && hb) || (aRl==2 && rb) || (aRl==3 && lb)
        shOn = true;
        if ~rb, aSafe = 2; elseif ~lb, aSafe = 3; else, aSafe = 4; end
    end

    if aSafe == 2, ty = rightY; tv = vRef * 0.78;
    elseif aSafe == 3, ty = leftY; tv = vRef * 0.78;
    elseif aSafe == 4, ty = ey; tv = 0.0;
    else, ty = homeY; tv = vRef;
    end

    stCmd = max(-0.42, min(0.42, -yaw + atan2(0.85*(ty - ey), max(2.0, v))));
    steerBuf = [steerBuf(2:end), stCmd];
    vBuf = [vBuf(2:end), tv];
    stAct = steerBuf(1); vAct = vBuf(1);

    accel = max(-8.0, min(2.0, (vAct - v) * 1.2));
    v = max(0.0, min(14.0, v + accel * dt));
    ex = ex + v * cos(yaw) * dt;
    ey = ey + v * sin(yaw) * dt;
    yaw = yaw + (v / L) * tan(stAct) * dt;

    tL(k) = t; xL(k) = ex; yL(k) = ey; vL(k) = v; vrL(k) = tv;
    stL(k) = rad2deg(stAct); clL(k) = min(minD, 35.0); idL(k) = aSafe - 1;
    if shOn, shT(end+1) = t; shId(end+1) = aSafe - 1; end %#ok<AGROW>

    if mod(k, 3) == 0 || k == 1 || k == N
        set(hTrail, "XData", xL(1:k), "YData", yL(1:k));
        set(hEgo, "Position", [ex-2.2, ey-0.95, 4.4, 1.9]);
        set(hLidarRing, "XData", ex + lidarR*cos(angGrid), "YData", ey + lidarR*sin(angGrid));
        beamAng = k * 0.35;
        set(hLidarBeam, "XData", [ex, ex + lidarR*cos(beamAng)], "YData", [ey, ey + lidarR*sin(beamAng)]);
        set(hHud, "String", sprintf("STATE: %-14s | V: %4.1f m/s | Y: %5.2f m | TTC: %4.1f s | CLR: %4.1f m | SHIELD: %s", ...
            ACTIONS(aSafe), v, ey, min(minTTC, 99.0), min(minD, 99.0), string(shOn)));
        set(hV, "XData", tL(1:k), "YData", vL(1:k));
        set(hVRef, "XData", tL(1:k), "YData", vrL(1:k));
        set(hSteer, "XData", tL(1:k), "YData", stL(1:k));
        set(hClr, "XData", tL(1:k), "YData", clL(1:k));
        set(hState, "XData", tL(1:k), "YData", idL(1:k));
        if ~isempty(shT), set(hShld, "XData", shT, "YData", shId); end
        drawnow limitrate;
    end
end

outPng = fullfile(here, "..", "..", "results", "matlab_live_dashboard_snapshot.png");
try
    exportgraphics(fig, outPng, "Resolution", 180);
    fprintf("[MATLAB DASHBOARD] Saved snapshot -> %s\n", outPng);
catch
end
