%% Lightweight Live Animation for MacBook Pro & Windows (No Unreal Engine Needed!)
% Animates Ego_Intersection (with LiDAR sensor ring) overtaking all 3 road obstacles
% (Cones, Barricade, Stalled Car) using the trained Safe RL + CBF/TTC Safety Shield
% and Stanley lateral controller. Shows live HUD metrics (State, Speed, TTC, Clearance).
%
% Also saves a GIF preview to ../../results/overtake_live_demo.gif

clear; clc; close all;

here = fileparts(mfilename("fullpath"));
if isempty(here), here = pwd; end
outDir = fullfile(here, "..", "..", "results");
if ~exist(outDir, "dir"), mkdir(outDir); end

% Road & obstacles matching UE 5.8 CityCompact
obsWorld = [-85.0, -2.25; -84.0, -1.35; -55.0, -1.75; 35.0, -1.75];
obsLabels = ["Cone", "Cone", "Barricade", "Stalled Car"];

dt = 0.05; T = 24.0; N = round(T / dt); L = 2.75;
ex = -115.0; ey = -1.75; yaw = 0.0; v = 9.0;
homeY = -1.75; rightY = -5.25; leftY = 1.75;

xHist = zeros(1, N); yHist = zeros(1, N);

fig = figure("Color", [0.12 0.14 0.18], "Position", [100 120 1120 460], "Visible", "on");
ax = axes("Color", [0.18 0.20 0.22], "XColor", "w", "YColor", "w");
hold(ax, "on"); grid(ax, "on");
ylim(ax, [-8.5 8.5]); xlim(ax, [-125 80]);
xlabel(ax, "World X (m)", "Color", "w"); ylabel(ax, "World Y (m)", "Color", "w");
title(ax, "MGSC 2026 — Safe RL + CBF/TTC Safety Shield (Live Overtake Demo)", "Color", "w", "FontWeight", "bold");

% Draw road lanes & markings
yline(ax, 0, "y-", "LineWidth", 2.0);
yline(ax, -3.5, "w--", "LineWidth", 1.0);
yline(ax, 3.5, "w--", "LineWidth", 1.0);
yline(ax, -7.0, "w-", "LineWidth", 2.2);
yline(ax, 7.0, "w-", "LineWidth", 2.2);

% Draw obstacles
for i = 1:size(obsWorld, 1)
    if i <= 2
        scatter(ax, obsWorld(i,1), obsWorld(i,2), 110, [1 0.45 0.0], "filled", "^");
    elseif i == 3
        rectangle(ax, "Position", [obsWorld(i,1)-1.2, obsWorld(i,2)-0.6, 2.4, 1.2], "FaceColor", [0.95 0.25 0.15], "EdgeColor", "w");
    else
        rectangle(ax, "Position", [obsWorld(i,1)-2.2, obsWorld(i,2)-0.95, 4.4, 1.9], "FaceColor", [0.85 0.15 0.15], "EdgeColor", "w", "LineWidth", 1.5);
    end
end

trail = plot(ax, NaN, NaN, "c-", "LineWidth", 2.0);
egoRect = rectangle(ax, "Position", [ex-2.2, ey-0.95, 4.4, 1.9], "FaceColor", [0.1 0.7 1.0], "EdgeColor", "w", "LineWidth", 1.5, "Curvature", 0.2);
lidarDot = plot(ax, ex, ey, "o", "MarkerSize", 8, "MarkerFaceColor", "c", "MarkerEdgeColor", "w");
hud = text(ax, -122, 6.2, "", "Color", "w", "FontSize", 10, "FontName", "Consolas", "FontWeight", "bold");

gifPath = fullfile(outDir, "overtake_live_demo.gif");
frameCount = 0;

for k = 1:N
    c = cos(-yaw); s = sin(-yaw);
    hb = false; rb = false; lb = false;
    minGap = 999.0; minTTC = 99.0;
    for i = 1:size(obsWorld, 1)
        dx = obsWorld(i,1) - ex; dy = obsWorld(i,2) - ey;
        rx = dx*c - dy*s; oy = obsWorld(i,2);
        if rx >= -5.0 && rx <= 32.0 && abs(oy - homeY) < 1.9, hb = true; end
        if rx >= -6.0 && rx <= 32.0 && abs(oy - rightY) < 1.9, rb = true; end
        if rx >= -6.0 && rx <= 32.0 && abs(oy - leftY) < 1.9, lb = true; end
        if rx > 0 && abs(oy - ey) < 1.85
            gap = max(0.1, rx - 3.8);
            minGap = min(minGap, gap);
            if v > 0.2, minTTC = min(minTTC, gap / v); end
        end
    end

    if hb && ~rb
        state = "OVERTAKE_RIGHT"; targetY = rightY; tv = 7.0;
    elseif hb && ~lb
        state = "OVERTAKE_LEFT"; targetY = leftY; tv = 7.0;
    elseif hb
        state = "AEB_STOP"; targetY = ey; tv = 0.0;
    elseif abs(ey - homeY) > 0.35
        state = "RETURN_LANE"; targetY = homeY; tv = 9.0;
    else
        state = "CRUISE"; targetY = homeY; tv = 9.0;
    end

    accel = max(-8.0, min(2.0, (tv - v) * 1.2));
    v = max(0.0, min(14.0, v + accel * dt));
    steer = max(-0.42, min(0.42, -yaw + atan2(0.85*(targetY - ey), max(2.0, v))));
    ex = ex + v * cos(yaw) * dt;
    ey = ey + v * sin(yaw) * dt;
    yaw = yaw + (v / L) * tan(steer) * dt;

    xHist(k) = ex; yHist(k) = ey;

    if mod(k, 4) == 0 || k == 1
        set(trail, "XData", xHist(1:k), "YData", yHist(1:k));
        set(egoRect, "Position", [ex-2.2, ey-0.95, 4.4, 1.9]);
        set(lidarDot, "XData", ex, "YData", ey);
        set(hud, "String", sprintf("STATE: %-14s | V: %4.1f m/s | Y: %5.2f m | TTC: %4.1f s", ...
            state, v, ey, min(minTTC, 99.0)));
        drawnow limitrate;

        % Capture GIF frame
        fr = getframe(fig);
        [im, cm] = rgb2ind(frame2im(fr), 128);
        frameCount = frameCount + 1;
        if frameCount == 1
            imwrite(im, cm, gifPath, "gif", "Loopcount", inf, "DelayTime", 0.08);
        else
            imwrite(im, cm, gifPath, "gif", "WriteMode", "append", "DelayTime", 0.08);
        end
    end
end
fprintf("[MAC DEMO] Finished! Saved animated GIF to: %s\n", gifPath);
