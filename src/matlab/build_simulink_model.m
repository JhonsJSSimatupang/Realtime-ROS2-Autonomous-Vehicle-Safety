%% Build & Verify Full Competition Simulink Block Diagram: CollisionAvoidanceSystem.slx
% Project: Real-Time Collision Avoidance for Autonomous Driving (MGSC 2026)
% Complete architecture:
%   State_Feedback (1/z)
%     -> Perception_LiDAR_Noise (cyan)   \
%     -> ComVis_Camera_Detector (teal)    -> Sensor_Fusion -> Behavior_Planner_TTC_AEB (orange, + Direction-of-Travel Safety Shield + Stanley)
%                                                           -> ROS2_Latency_Delay (z^-1, magenta)
%                                                           -> Vehicle_Bicycle_Model (green)
%                                                           -> Scopes + Log_State_XYV

clear; clc;

here = fileparts(mfilename("fullpath"));
if isempty(here)
    here = pwd;
end
outDir = fullfile(here, "..", "..", "results");
if ~exist(outDir, "dir")
    mkdir(outDir);
end

mdl = "CollisionAvoidanceSystem";
slxPath = fullfile(here, mdl + ".slx");

if bdIsLoaded(mdl)
    close_system(mdl, 0);
end
if exist(slxPath, "file")
    delete(slxPath);
end

new_system(mdl);
if usejava("desktop")
    open_system(mdl);
end

% Fixed-step 20 Hz solver matching ROS 2 & CARLA bridge
set_param(mdl, "SolverType", "Fixed-step", "Solver", "FixedStepDiscrete", ...
    "FixedStep", "0.05", "StopTime", "26.0");

%% 1. Add Blocks (Left -> Right Flow)
add_block("simulink/Sources/Constant", mdl + "/Target_Speed_mps", ...
    "Value", "9.0", "Position", [30 85 110 115], "BackgroundColor", "lightBlue");
add_block("simulink/Sources/Constant", mdl + "/Home_Lane_Y_m", ...
    "Value", "-1.75", "Position", [30 140 110 170], "BackgroundColor", "lightBlue");
add_block("simulink/Sources/Constant", mdl + "/Overtake_Lane_Y_m", ...
    "Value", "-5.25", "Position", [30 195 110 225], "BackgroundColor", "lightBlue");

% Parallel Perception: LiDAR + ComVis
add_block("simulink/User-Defined Functions/MATLAB Function", mdl + "/Perception_LiDAR_Noise", ...
    "Position", [190 120 345 225], "BackgroundColor", "cyan");
add_block("simulink/User-Defined Functions/MATLAB Function", mdl + "/ComVis_Camera_Detector", ...
    "Position", [190 255 345 355], "BackgroundColor", "[0.55 0.95 0.85]");

% Sensor Fusion (LiDAR + ComVis)
add_block("simulink/User-Defined Functions/MATLAB Function", mdl + "/Sensor_Fusion", ...
    "Position", [400 170 535 310], "BackgroundColor", "[0.65 0.95 0.65]");

% Behavior Planner + Direction-of-Travel Safety Shield + Stanley
add_block("simulink/User-Defined Functions/MATLAB Function", mdl + "/Behavior_Planner_TTC_AEB", ...
    "Position", [595 110 785 310], "BackgroundColor", "orange");

% ROS 2 Communication Latency Block (z^-1 = 50 ms)
add_block("simulink/Discrete/Delay", mdl + "/ROS2_Latency_Delay", ...
    "DelayLength", "1", "InitialCondition", "0", ...
    "Position", [845 120 915 170], "BackgroundColor", "magenta");

% Vehicle Kinematic Bicycle Model
add_block("simulink/User-Defined Functions/MATLAB Function", mdl + "/Vehicle_Bicycle_Model", ...
    "Position", [975 110 1150 280], "BackgroundColor", "green");

% State Feedback Unit Delay
add_block("simulink/Discrete/Unit Delay", mdl + "/State_Feedback", ...
    "InitialCondition", "[-115; -1.75; 0; 9.0]", "SampleTime", "0.05", ...
    "Position", [420 400 500 455], "Orientation", "left", "BackgroundColor", "yellow");

% Scopes & Displays
add_block("simulink/Sinks/Scope", mdl + "/Scope_Ego_Y_Lane", ...
    "Position", [1225 100 1275 140]);
add_block("simulink/Sinks/Scope", mdl + "/Scope_Speed_mps", ...
    "Position", [1225 165 1275 205]);
add_block("simulink/Sinks/Scope", mdl + "/Scope_Steering_rad", ...
    "Position", [1225 230 1275 270]);
add_block("simulink/Sinks/Scope", mdl + "/Scope_Min_TTC_s", ...
    "Position", [845 330 895 370]);
add_block("simulink/Sinks/Display", mdl + "/Display_Behavior_State", ...
    "Position", [845 255 935 285]);
add_block("simulink/Sinks/To Workspace", mdl + "/Log_State_XYV", ...
    "VariableName", "sim_ego_state", "SaveFormat", "StructureWithTime", ...
    "Position", [1225 295 1305 325]);

%% 2. Inject MATLAB Function Code (char for R2025b stability)
rt = sfroot;

setMfCode(rt, char(mdl + "/Perception_LiDAR_Noise"), strjoin({
    'function [home_blk, right_blk, min_ttc] = fcn(state)'
    '% 3D LiDAR swept-path obstacle & TTC detector along travel direction'
    'ex = state(1); ey = state(2); yaw = state(3); v = state(4);'
    'obs = [-85.0, -2.25; -84.0, -1.35; -55.0, -1.75; 35.0, -1.75];'
    'c = cos(-yaw); s = sin(-yaw);'
    'd_safe = max(5.5, 2.5 + v * 0.8 + (v * v) / 13.0);'
    'look_x = max(18.0, d_safe + 10.0);'
    'home_blk = 0; right_blk = 0; min_ttc = 99.0;'
    'for i = 1:4'
    '    dx = obs(i,1) - ex; dy = obs(i,2) - ey;'
    '    rx = dx*c - dy*s;'
    '    oy = obs(i,2);'
    '    if rx >= -5.0 && rx <= look_x && abs(oy - (-1.75)) < 1.9'
    '        home_blk = 1;'
    '    end'
    '    if rx >= -6.0 && rx <= look_x && abs(oy - (-5.25)) < 1.9'
    '        right_blk = 1;'
    '    end'
    '    if rx > 0 && abs(oy - ey) < 1.85 && v > 0.2'
    '        gap = max(0.1, rx - 3.8);'
    '        min_ttc = min(min_ttc, gap / v);'
    '    end'
    'end'
    'end'
}, newline));

setMfCode(rt, char(mdl + "/ComVis_Camera_Detector"), strjoin({
    'function [cv_obj, cv_person, cv_red_light] = fcn(state)'
    '% Front RGB ComVis detector (CAR / PERSON / RED_LIGHT) synced with CARLA schema'
    'ex = state(1); ey = state(2);'
    'obs = [-85.0, -2.25; -55.0, -1.75; 35.0, -1.75];'
    'cv_obj = 0; cv_person = 0; cv_red_light = 0;'
    'for i = 1:3'
    '    dx = obs(i,1) - ex; dy = obs(i,2) - ey;'
    '    if dx > 1.0 && dx < 38.0 && abs(dy) < 3.5'
    '        cv_obj = 1;'
    '    end'
    'end'
    'end'
}, newline));

setMfCode(rt, char(mdl + "/Sensor_Fusion"), strjoin({
    'function [fused_home, fused_right, fused_ttc, fused_red] = fcn(lidar_home, lidar_right, lidar_ttc, cv_obj, cv_person, cv_red)'
    '% Multi-modal Sensor Fusion: LiDAR (3D distance/TTC) + ComVis (semantic class/light)'
    'fused_home = double((lidar_home > 0.5) || (cv_obj > 0.5) || (cv_person > 0.5));'
    'fused_right = double(lidar_right > 0.5);'
    'fused_ttc = lidar_ttc;'
    'fused_red = double(cv_red > 0.5);'
    'end'
}, newline));

setMfCode(rt, char(mdl + "/Behavior_Planner_TTC_AEB"), strjoin({
    'function [steer_cmd, v_cmd, state_id] = fcn(v_ref, home_y, overtake_y, home_blk, right_blk, fused_red, state)'
    '% Safe RL-compatible Decision Planner + Direction-of-Travel Safety Shield + Stanley'
    '% state_id: 0=CRUISE, 1=OVERTAKE_RIGHT, 2=RETURN_LANE, 3=AEB_BRAKE'
    'ey = state(2); yaw = state(3); v = state(4);'
    'wrong_way = abs(yaw) > 1.35;'
    'if fused_red > 0.5 || wrong_way'
    '    state_id = 3; target_y = home_y; v_cmd = 0.0;'
    'elseif home_blk > 0.5 && right_blk < 0.5'
    '    state_id = 1; target_y = overtake_y; v_cmd = v_ref * 0.78;'
    'elseif home_blk > 0.5 && right_blk >= 0.5'
    '    state_id = 3; target_y = home_y; v_cmd = 0.0;'
    'elseif abs(ey - home_y) > 0.35'
    '    state_id = 2; target_y = home_y; v_cmd = v_ref;'
    'else'
    '    state_id = 0; target_y = home_y; v_cmd = v_ref;'
    'end'
    'k_stanley = 0.85;'
    'steer_cmd = -yaw + atan2(k_stanley * (target_y - ey), max(2.0, v));'
    'steer_cmd = max(-0.42, min(0.42, steer_cmd));'
    'end'
}, newline));

setMfCode(rt, char(mdl + "/Vehicle_Bicycle_Model"), strjoin({
    'function [next_state, ego_y, ego_v] = fcn(steer_cmd, v_cmd, state)'
    '% Kinematic bicycle model matching Ego Tesla Model 3 / CityCompact'
    'dt = 0.05; L = 2.85;'
    'ex = state(1); ey = state(2); yaw = state(3); v = state(4);'
    'accel = max(-8.0, min(2.0, (v_cmd - v) * 1.3));'
    'v_new = max(0.0, min(14.0, v + accel * dt));'
    'ex_new = ex + v_new * cos(yaw) * dt;'
    'ey_new = ey + v_new * sin(yaw) * dt;'
    'yaw_new = yaw + (v_new / L) * tan(steer_cmd) * dt;'
    'next_state = [ex_new; ey_new; yaw_new; v_new];'
    'ego_y = ey_new;'
    'ego_v = v_new;'
    'end'
}, newline));

drawnow;

%% 3. Connect Signal Wires
m = char(mdl);
add_line(m, 'State_Feedback/1', 'Perception_LiDAR_Noise/1', 'autorouting', 'smart');
add_line(m, 'State_Feedback/1', 'ComVis_Camera_Detector/1', 'autorouting', 'smart');
add_line(m, 'State_Feedback/1', 'Behavior_Planner_TTC_AEB/7', 'autorouting', 'smart');
add_line(m, 'State_Feedback/1', 'Vehicle_Bicycle_Model/3', 'autorouting', 'smart');

add_line(m, 'Perception_LiDAR_Noise/1', 'Sensor_Fusion/1', 'autorouting', 'smart');
add_line(m, 'Perception_LiDAR_Noise/2', 'Sensor_Fusion/2', 'autorouting', 'smart');
add_line(m, 'Perception_LiDAR_Noise/3', 'Sensor_Fusion/3', 'autorouting', 'smart');
add_line(m, 'ComVis_Camera_Detector/1', 'Sensor_Fusion/4', 'autorouting', 'smart');
add_line(m, 'ComVis_Camera_Detector/2', 'Sensor_Fusion/5', 'autorouting', 'smart');
add_line(m, 'ComVis_Camera_Detector/3', 'Sensor_Fusion/6', 'autorouting', 'smart');

add_line(m, 'Target_Speed_mps/1', 'Behavior_Planner_TTC_AEB/1', 'autorouting', 'smart');
add_line(m, 'Home_Lane_Y_m/1', 'Behavior_Planner_TTC_AEB/2', 'autorouting', 'smart');
add_line(m, 'Overtake_Lane_Y_m/1', 'Behavior_Planner_TTC_AEB/3', 'autorouting', 'smart');
add_line(m, 'Sensor_Fusion/1', 'Behavior_Planner_TTC_AEB/4', 'autorouting', 'smart');
add_line(m, 'Sensor_Fusion/2', 'Behavior_Planner_TTC_AEB/5', 'autorouting', 'smart');
add_line(m, 'Sensor_Fusion/3', 'Scope_Min_TTC_s/1', 'autorouting', 'smart');
add_line(m, 'Sensor_Fusion/4', 'Behavior_Planner_TTC_AEB/6', 'autorouting', 'smart');

add_line(m, 'Behavior_Planner_TTC_AEB/1', 'ROS2_Latency_Delay/1', 'autorouting', 'smart');
add_line(m, 'ROS2_Latency_Delay/1', 'Vehicle_Bicycle_Model/1', 'autorouting', 'smart');
add_line(m, 'ROS2_Latency_Delay/1', 'Scope_Steering_rad/1', 'autorouting', 'smart');
add_line(m, 'Behavior_Planner_TTC_AEB/2', 'Vehicle_Bicycle_Model/2', 'autorouting', 'smart');
add_line(m, 'Behavior_Planner_TTC_AEB/3', 'Display_Behavior_State/1', 'autorouting', 'smart');

add_line(m, 'Vehicle_Bicycle_Model/1', 'State_Feedback/1', 'autorouting', 'smart');
add_line(m, 'Vehicle_Bicycle_Model/1', 'Log_State_XYV/1', 'autorouting', 'smart');
add_line(m, 'Vehicle_Bicycle_Model/2', 'Scope_Ego_Y_Lane/1', 'autorouting', 'smart');
add_line(m, 'Vehicle_Bicycle_Model/3', 'Scope_Speed_mps/1', 'autorouting', 'smart');

% Attach ROS 2 CMD hook callbacks
set_param(m, 'StartFcn', 'simulink_ros2_hook(''start'');', 'StopFcn', 'simulink_ros2_hook(''stop'');');
set_param(m, 'ZoomFactor', 'FitSystem');

add_block("built-in/Note", mdl + "/TitleNote", ...
    "Text", "MGSC 2026: LiDAR + ComVis Sensor Fusion + Direction-of-Travel Safety Shield + Stanley + ROS 2 Delay", ...
    "Position", [200 25 1120 60]);

save_system(mdl, slxPath);
fprintf("[SIMULINK] Saved upgraded model: %s\n", slxPath);

if usejava("desktop")
    try
        open_system(mdl);
        diagPng = fullfile(outDir, "simulink_block_diagram.png");
        print("-s" + mdl, "-dpng", "-r200", diagPng);
        fprintf("[SIMULINK] Exported PNG: %s\n", diagPng);
    catch ME
        fprintf("[SIMULINK] PNG export warning: %s\n", ME.message);
    end
end

simOut = sim(mdl);
fprintf("[SIMULINK] Simulation OK! Samples = %d\n", numel(simOut.sim_ego_state.time));
save_system(mdl, slxPath);
close_system(mdl, 0);

function setMfCode(rt, blockPath, codeStr)
    chart = rt.find("-isa", "Stateflow.EMChart", "Path", blockPath);
    if isempty(chart)
        error("Could not find MATLAB Function chart: %s", blockPath);
    end
    chart.Script = codeStr;
end
