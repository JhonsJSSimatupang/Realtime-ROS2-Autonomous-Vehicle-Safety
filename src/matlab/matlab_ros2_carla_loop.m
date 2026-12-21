function matlab_ros2_carla_loop()
% MATLAB_ROS2_CARLA_LOOP
% Real-time closed-loop controller connecting CARLA <-> ROS 2 Broker <-> MATLAB:
%   1) Receives live /ego/state from ROS 2 Broker (:9100 -> MATLAB :9105)
%   2) Runs Safe RL (Q-Table) + CBF/TTC Safety Shield + Stanley Controller
%   3) Sends /matlab/cmd back to ROS 2 Broker (:9100 -> CARLA :9002)
%   4) Updates live dark-theme MATLAB telemetry dashboard in real time
%
% Run in MATLAB:
%   cd('C:/Users/USER/Desktop/Realtime-ROS2-Autonomous-Vehicle-Safety/src/matlab');
%   matlab_ros2_carla_loop

import java.net.DatagramSocket
import java.net.DatagramPacket
import java.net.InetAddress

BROKER_HOST = '127.0.0.1';
BROKER_PORT = 9100;
MATLAB_PORT = 9105;

here = fileparts(mfilename('fullpath'));
qPath = fullfile(here, '..', 'ros2_ws', 'src', 'ca_bridge', 'ca_bridge', 'q_table.json');
if exist(qPath, 'file')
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
ACTIONS = {'CRUISE_HOME', 'OVERTAKE_RIGHT', 'OVERTAKE_LEFT', 'BRAKE'};

% Create UDP socket on :9105
sock = DatagramSocket(MATLAB_PORT);
sock.setSoTimeout(150);
brokerAddr = InetAddress.getByName(BROKER_HOST);

% Handshake /matlab/hello -> ROS 2 Broker
hello = sprintf('{"topic":"/matlab/hello","source":"MATLAB Closed-Loop Controller (:9105)","status":"CONNECTED","t_stop":0}');
hb = uint8(hello);
sock.send(DatagramPacket(hb, length(hb), brokerAddr, BROKER_PORT));
fprintf('[MATLAB CLOSED-LOOP] Terhubung ke ROS 2 Broker %s:%d (RX :%d)\n', BROKER_HOST, BROKER_PORT, MATLAB_PORT);
fprintf('[MATLAB CLOSED-LOOP] Alur: CARLA -> ROS2(:9100) -> MATLAB(:9105) -> ROS2(:9100) -> CARLA(:9002)\n');

% Live Dashboard Figure
fig = figure('Name', 'MGSC 2026 — LIVE Closed-Loop: CARLA <-> ROS 2 <-> MATLAB', ...
    'Color', [0.06 0.08 0.11], 'Position', [50 60 980 560], 'NumberTitle', 'off');
tlo = tiledlayout(fig, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tlo, 'LIVE CLOSED-LOOP: CARLA -> ROS 2 (:9100) -> MATLAB (:9105) -> ROS 2 -> CARLA (:9002)', ...
    'Color', [0.25 0.85 0.45], 'FontWeight', 'bold', 'FontSize', 11);

axXY = nexttile(tlo, 1); set(axXY, 'Color', [0.10 0.12 0.16], 'XColor', 'w', 'YColor', 'w');
hold(axXY, 'on'); grid(axXY, 'on'); title(axXY, 'CARLA Ego Trajectory (X, Y)', 'Color', 'w');
hTrail = plot(axXY, NaN, NaN, 'c-', 'LineWidth', 2);
hEgo   = plot(axXY, NaN, NaN, 'go', 'MarkerSize', 9, 'MarkerFaceColor', 'g');

axV = nexttile(tlo, 2); set(axV, 'Color', [0.10 0.12 0.16], 'XColor', 'w', 'YColor', 'w');
hold(axV, 'on'); grid(axV, 'on'); title(axV, 'Ego Speed (m/s)', 'Color', 'w');
ylim(axV, [0 14]);
hV = plot(axV, NaN, NaN, 'y-', 'LineWidth', 2);

axS = nexttile(tlo, 3); set(axS, 'Color', [0.10 0.12 0.16], 'XColor', 'w', 'YColor', 'w');
hold(axS, 'on'); grid(axS, 'on'); title(axS, 'MATLAB Stanley Steer (deg)', 'Color', 'w');
ylim(axS, [-35 35]);
hS = plot(axS, NaN, NaN, 'm-', 'LineWidth', 2);

axInfo = nexttile(tlo, 4); set(axInfo, 'Color', [0.08 0.11 0.15], 'XColor', 'none', 'YColor', 'none');
hTxt = text(axInfo, 0.05, 0.5, 'Menunggu paket /ego/state dari CARLA...', ...
    'Color', [0.85 0.92 1.0], 'FontName', 'Consolas', 'FontSize', 12, 'FontWeight', 'bold');

buf = zeros(1, 65535, 'uint8');
dp = DatagramPacket(buf, length(buf));
histX = []; histY = []; histV = []; histS = []; histT = [];
t0 = tic; seq = 0;
vRef = 9.0; kStanley = 0.95; ttcAeb = 1.8;

cleanupObj = onCleanup(@() close_safely(sock, brokerAddr, BROKER_PORT));

while ishandle(fig)
    try
        sock.receive(dp);
    catch
        drawnow limitrate;
        continue;
    end

    n = dp.getLength();
    dBytes = dp.getData();
    raw = char(typecast(dBytes(1:n), 'uint8'))';
    try
        msg = jsondecode(raw);
    catch
        continue;
    end

    if ~isfield(msg, 'topic') || ~strcmp(msg.topic, '/ego/state')
        continue;
    end

    p = msg.payload;
    if ~isfield(p, 'ego'), continue; end
    ex = double(p.ego.x);
    ey = double(p.ego.y);
    spd = double(p.ego.speed);
    hErr = 0.0; cte = 0.0; redLight = false;
    if isfield(p, 'heading_err'), hErr = double(p.heading_err); end
    if isfield(p, 'cross_track_err'), cte = double(p.cross_track_err); end
    if isfield(p, 'red_light'), redLight = logical(p.red_light); end

    % Read ComVis detections, Safety Shield & A->B Destination from CARLA -> ROS 2
    cvCars = 0; cvPers = 0; lidarBlk = false; destName = 'Auto'; destDist = 0;
    canL = false; canR = false;
    if isfield(p, 'comvis')
        if isfield(p.comvis, 'cars'), cvCars = double(p.comvis.cars); end
        if isfield(p.comvis, 'persons'), cvPers = double(p.comvis.persons); end
    end
    if isfield(p, 'safety')
        if isfield(p.safety, 'lidar_front_block'), lidarBlk = logical(p.safety.lidar_front_block); end
        if isfield(p.safety, 'can_left'), canL = logical(p.safety.can_left); end
        if isfield(p.safety, 'can_right'), canR = logical(p.safety.can_right); end
    end
    lidarRearBlk = false; rearDistM = 99.0; revMode = false;
    if isfield(p, 'safety')
        if isfield(p.safety, 'lidar_rear_block'), lidarRearBlk = logical(p.safety.lidar_rear_block); end
        if isfield(p.safety, 'lidar_rear_dist_m'), rearDistM = double(p.safety.lidar_rear_dist_m); end
        if isfield(p.safety, 'reverse_mode'), revMode = logical(p.safety.reverse_mode); end
    end
    dSafeM = max(5.5, 2.5 + spd * 0.8 + (spd * spd) / (2.0 * 6.5));
    wrongWay = abs(hErr) > 1.35;
    curvArc = 0.0;
    if isfield(p, 'safety')
        if isfield(p.safety, 'd_safe_m'), dSafeM = double(p.safety.d_safe_m); end
        if isfield(p.safety, 'wrong_way'), wrongWay = logical(p.safety.wrong_way); end
        if isfield(p.safety, 'steer_arc_deg'), curvArc = tan(max(-0.45, min(0.45, double(p.safety.steer_arc_deg) * pi / 180.0))) / 2.85; end
    end
    if isfield(p, 'destination')
        if isfield(p.destination, 'name'), destName = char(p.destination.name); end
        if isfield(p.destination, 'dist_m'), destDist = double(p.destination.dist_m); end
    end

    % Analyze obstacles strictly along the curved direction-of-travel corridor!
    lookFront = max(14.0, min(28.0, dSafeM + 8.0));
    hb = double(lidarBlk || wrongWay); rb = double(~canR); lb = double(~canL); minTTC = 99.0; minFront = 99.0;
    if isfield(p, 'obstacles') && ~isempty(p.obstacles)
        obs = p.obstacles;
        for k = 1:length(obs)
            rx = double(obs(k).rel_x);
            ry = double(obs(k).rel_y);
            yArc = 0.5 * curvArc * rx * rx;
            dyArc = ry - yArc;
            if rx >= 0.8 && rx <= lookFront && abs(dyArc) < 1.65
                hb = 1;
                minFront = min(minFront, rx);
            end
            if rx >= -4.0 && rx <= lookFront && dyArc >= 1.65 && dyArc <= 5.1, rb = 1; end
            if rx >= -4.0 && rx <= lookFront && dyArc <= -1.65 && dyArc >= -5.1, lb = 1; end
            if rx > 0.8 && abs(dyArc) < 1.7 && spd > 0.3
                minTTC = min(minTTC, max(0.05, rx - 3.2) / spd);
            end
        end
    end

    % Safe RL (Q-Table) + CBF/TTC + Direction-of-Travel Safety Shield (with Adaptive Cruise Follow!)
    sIdx = hb*8 + rb*4 + lb*2 + 1;
    [~, bestA] = max(Q(sIdx+1, :));
    rlAct = ACTIONS{bestA};
    safeAct = rlAct;
    shield = false;
    if (strcmp(rlAct, 'CRUISE_HOME') && hb) || (strcmp(rlAct, 'OVERTAKE_RIGHT') && rb) || (strcmp(rlAct, 'OVERTAKE_LEFT') && lb)
        shield = true;
        if ~rb, safeAct = 'OVERTAKE_RIGHT';
        elseif ~lb, safeAct = 'OVERTAKE_LEFT';
        elseif minFront > dSafeM && ~lidarBlk && ~redLight && ~wrongWay
            safeAct = 'FOLLOW_ACC';
        else
            safeAct = 'BRAKE';
        end
    end
    if redLight || lidarBlk || wrongWay || (minTTC < ttcAeb && ~strcmp(safeAct, 'OVERTAKE_RIGHT') && ~strcmp(safeAct, 'OVERTAKE_LEFT'))
        if ~strcmp(safeAct, 'BRAKE'), shield = true; end
        safeAct = 'BRAKE';
    end

    % Lateral offset ONLY when adjacent driving lane exists
    if revMode
        % Dedicated Reverse Braking Safety Supervisor inside MATLAB!
        if lidarRearBlk || rearDistM < 4.0
            safeAct = 'REV_STOP!'; shield = true; brk = 0.90; thr = 0.0;
        else
            safeAct = 'REVERSE_AI'; brk = 0.0; thr = min(0.28, max(0.0, (3.0 - spd) * 0.25));
        end
    elseif strcmp(safeAct, 'OVERTAKE_RIGHT') && canR
        latOff = 2.8; vTgt = vRef * 0.72; brk = 0.0;
    elseif strcmp(safeAct, 'OVERTAKE_LEFT') && canL
        latOff = -2.8; vTgt = vRef * 0.72; brk = 0.0;
    elseif strcmp(safeAct, 'FOLLOW_ACC')
        latOff = 0.0; vTgt = vRef * 0.55; brk = 0.0;
    elseif strcmp(safeAct, 'BRAKE')
        latOff = 0.0; vTgt = 0.0; brk = 0.85;
    else
        safeAct = 'CRUISE_HOME';
        latOff = 0.0; vTgt = vRef; brk = 0.0;
    end

    % Stanley Lateral Controller (Hoffmann et al., IEEE ACC 2007)
    steer = hErr + atan2(kStanley * (cte + latOff), max(3.5, spd));
    steer = max(-0.38, min(0.38, steer));
    if brk > 0
        thr = 0.0;
    else
        thr = max(0.0, min(0.68, (vTgt - spd) * 0.25));
    end
    steerDeg = steer * 180.0 / pi;

    % Send /matlab/cmd BACK to ROS 2 Broker (:9100) -> CARLA (:9002)
    seq = seq + 1;
    outJson = sprintf(['{"topic":"/matlab/cmd","source":"MATLAB_CLOSED_LOOP","seq":%d,' ...
        '"payload":{"source":"MATLAB_CLOSED_LOOP","state":"%s","rl_action":"%s","shield":%s,' ...
        '"throttle":%.3f,"brake_cmd":%.3f,"steer_cmd":%.4f,"steer_deg":%.2f,"min_ttc":%.2f}}'], ...
        seq, safeAct, rlAct, lower(string(shield)), thr, brk, steer, steerDeg, minTTC);
    ob = uint8(outJson);
    sock.send(DatagramPacket(ob, length(ob), brokerAddr, BROKER_PORT));

    % Update Live Graphs
    tNow = toc(t0);
    histX(end+1) = ex; histY(end+1) = ey;
    histV(end+1) = spd; histS(end+1) = steerDeg; histT(end+1) = tNow;
    if length(histT) > 150
        histX = histX(end-149:end); histY = histY(end-149:end);
        histV = histV(end-149:end); histS = histS(end-149:end); histT = histT(end-149:end);
    end
    if mod(seq, 2) == 0
        set(hTrail, 'XData', histX, 'YData', histY);
        set(hEgo,   'XData', ex, 'YData', ey);
        set(hV,     'XData', histT, 'YData', histV);
        set(hS,     'XData', histT, 'YData', histS);
        xlim(axV, [max(0, tNow-15) max(15, tNow+0.5)]);
        xlim(axS, [max(0, tNow-15) max(15, tNow+0.5)]);
        set(hTxt, 'String', sprintf([ ...
            'STATUS  : CLOSED-LOOP AKTIF (#%d)\n' ...
            'DEST B  : %s (%.0f m)\n' ...
            'COMVIS  : CAR=%d | PERSON=%d | RED=%d\n' ...
            'SAFETY  : LIDAR_BLK=%d | REAR_BLK=%d (%.1fm) | SHIELD=%d\n' ...
            'STATE   : %s  (RL=%s)\n' ...
            'SPEED   : %.1f m/s | STEER=%+.1f deg\n' ...
            'MIN TTC : %.1f s'], ...
            seq, destName, destDist, cvCars, cvPers, redLight, lidarBlk, lidarRearBlk, rearDistM, shield, safeAct, rlAct, spd, steerDeg, minTTC));
        drawnow limitrate;
    end
end
end

function close_safely(sock, brokerAddr, brokerPort)
    try
        pkt = uint8('{"topic":"/matlab/stop","detail":"MATLAB closed-loop ditutup"}');
        sock.send(java.net.DatagramPacket(pkt, length(pkt), brokerAddr, brokerPort));
    catch
    end
    try
        sock.close();
    catch
    end
end
