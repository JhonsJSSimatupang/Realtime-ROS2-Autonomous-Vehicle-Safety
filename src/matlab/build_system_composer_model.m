%% MGSC 2026 — Architecture Model Builder (System Composer + Simulink Fallback)
% Builds src/matlab/MGSC2026_Architecture.slx containing the complete
% closed-loop autonomous vehicle architecture:
%   CARLA 0.9.15 <-> ROS 2 DDS Bridge <-> Perception (LiDAR 360 + Dual ComVis)
%   -> Sensor Fusion -> PC-AI Safety Shield -> Braking/AEB/Curb Auto-Park
%   -> Stanley + Safe RL Controller -> Cockpit Dual LCD HUD & ADAS Audio
%
% Uses native System Composer when licensed; automatically falls back to
% an equivalent Simulink Subsystem Architecture diagram otherwise so every
% judge / teammate (R2025b, R2026+, or older releases) can run & inspect it!
function build_system_composer_model()
    thisDir   = fileparts(mfilename('fullpath'));
    outSlx    = fullfile(thisDir, 'MGSC2026_Architecture.slx');
    outImg    = fullfile(fileparts(fileparts(thisDir)), 'results', 'system_composer_architecture.png');
    modelName = 'MGSC2026_Architecture';

    if bdIsLoaded(modelName)
        close_system(modelName, 0);
    end
    if exist(outSlx, 'file')
        delete(outSlx);
    end

    useSC = false;
    try
        if license('test', 'System_Composer')
            arch = systemcomposer.createModel(modelName);
            useSC = true;
        end
    catch
        useSC = false;
    end

    if useSC
        fprintf('[MODE] Native System Composer license detected — building native architecture...\n');
        arch.Description = 'MGSC 2026 — CARLA + ROS 2 + MATLAB + PC-AI Safety + Braking/AEB + Dual ComVis';
        cCarla  = addComponent(arch, 'CARLA_Vehicle_Plant');
        cRos2   = addComponent(arch, 'ROS2_DDS_Bridge');
        cLidar  = addComponent(arch, 'Perception_LiDAR_360');
        cComVis = addComponent(arch, 'Perception_ComVis_DualCam');
        cFusion = addComponent(arch, 'Sensor_Fusion');
        cAiSafe = addComponent(arch, 'PC_AI_Safety_Shield');
        cBrake  = addComponent(arch, 'Braking_AEB_AutoPark');
        cCtrl   = addComponent(arch, 'Stanley_RL_Controller');
        cHud    = addComponent(arch, 'Cockpit_LCD_HUD_Audio');

        connect(arch, addPort(cCarla,'sensors_out','out'), addPort(cRos2,'carla_rx','in'));
        connect(arch, addPort(cRos2,'lidar_tx','out'),     addPort(cLidar,'pointcloud_in','in'));
        connect(arch, addPort(cRos2,'comvis_tx','out'),    addPort(cComVis,'dual_rgb_in','in'));
        connect(arch, addPort(cLidar,'hazard_out','out'),  addPort(cFusion,'lidar_in','in'));
        connect(arch, addPort(cComVis,'det_out','out'),    addPort(cFusion,'comvis_in','in'));
        pFusOut = addPort(cFusion,'fused_out','out');
        connect(arch, pFusOut, addPort(cAiSafe,'fused_in','in'));
        connect(arch, pFusOut, addPort(cBrake,'fused_in','in'));
        connect(arch, pFusOut, addPort(cCtrl,'fused_in','in'));
        connect(arch, addPort(cAiSafe,'risk_out','out'),   addPort(cBrake,'ai_risk_in','in'));
        connect(arch, addPort(cAiSafe,'explain_out','out'),addPort(cHud,'ai_explain_in','in'));
        connect(arch, addPort(cBrake,'brk_cmd_out','out'), addPort(cCtrl,'brake_park_in','in'));
        connect(arch, addPort(cCtrl,'veh_cmd_out','out'),  addPort(cRos2,'ctrl_cmd_rx','in'));
        connect(arch, addPort(cRos2,'carla_tx','out'),     addPort(cCarla,'actuators_in','in'));
        connect(arch, addPort(cRos2,'hud_tel_out','out'),  addPort(cHud,'ros2_tel_in','in'));
        try; arch.layout; catch; end
        saveSystem(arch, outSlx);
    else
        fprintf('[MODE] System Composer license unavailable — building equivalent Simulink MBD Architecture...\n');
        new_system(modelName);
        set_param(modelName, 'Description', ...
            'MGSC 2026 — MBD Architecture (CARLA + ROS 2 + LiDAR 360 + Dual ComVis + PC-AI Safety + Braking/AEB/Auto-Park + Cockpit HUD)');

        mkSub(modelName, 'CARLA_Vehicle_Plant',      [40,  150, 210, 250], '[0.85,0.92,1.00]', {'actuators_in'}, {'sensors_out'});
        mkSub(modelName, 'ROS2_DDS_Bridge',          [280, 140, 450, 280], '[0.85,1.00,0.88]', {'carla_rx','ctrl_cmd_rx'}, {'lidar_tx','comvis_tx','carla_tx','hud_tel_out'});
        mkSub(modelName, 'Perception_LiDAR_360',     [520,  60, 700, 140], '[0.82,0.96,1.00]', {'pointcloud_in'}, {'hazard_out'});
        mkSub(modelName, 'Perception_ComVis_DualCam',[520, 180, 700, 260], '[1.00,0.94,0.80]', {'dual_rgb_in'}, {'det_redlight_out'});
        mkSub(modelName, 'Sensor_Fusion',            [760, 120, 920, 220], '[0.93,0.88,1.00]', {'lidar_in','comvis_in'}, {'fused_world_out'});
        mkSub(modelName, 'PC_AI_Safety_Shield',      [980,  60, 1170,150], '[1.00,0.86,0.86]', {'fused_in'}, {'risk_out','lcd_explain_out'});
        mkSub(modelName, 'Braking_AEB_AutoPark',     [980, 185, 1170,275], '[1.00,0.90,0.75]', {'fused_in','ai_risk_in'}, {'brake_park_cmd_out'});
        mkSub(modelName, 'Stanley_RL_Controller',    [1230,130, 1410,230], '[0.84,0.98,0.86]', {'fused_in','brake_park_in'}, {'vehicle_cmd_out'});
        mkSub(modelName, 'Cockpit_LCD_HUD_Audio',    [1230,270, 1410,360], '[0.90,0.92,0.95]', {'ros2_tel_in','ai_explain_in'}, {});

        % Connect closed-loop architecture
        add_line(modelName, 'CARLA_Vehicle_Plant/1',       'ROS2_DDS_Bridge/1',           'autorouting','on');
        add_line(modelName, 'ROS2_DDS_Bridge/1',           'Perception_LiDAR_360/1',      'autorouting','on');
        add_line(modelName, 'ROS2_DDS_Bridge/2',           'Perception_ComVis_DualCam/1', 'autorouting','on');
        add_line(modelName, 'Perception_LiDAR_360/1',      'Sensor_Fusion/1',             'autorouting','on');
        add_line(modelName, 'Perception_ComVis_DualCam/1', 'Sensor_Fusion/2',             'autorouting','on');
        add_line(modelName, 'Sensor_Fusion/1',             'PC_AI_Safety_Shield/1',       'autorouting','on');
        add_line(modelName, 'Sensor_Fusion/1',             'Braking_AEB_AutoPark/1',      'autorouting','on');
        add_line(modelName, 'Sensor_Fusion/1',             'Stanley_RL_Controller/1',     'autorouting','on');
        add_line(modelName, 'PC_AI_Safety_Shield/1',       'Braking_AEB_AutoPark/2',      'autorouting','on');
        add_line(modelName, 'PC_AI_Safety_Shield/2',       'Cockpit_LCD_HUD_Audio/2',     'autorouting','on');
        add_line(modelName, 'Braking_AEB_AutoPark/1',      'Stanley_RL_Controller/2',     'autorouting','on');
        add_line(modelName, 'Stanley_RL_Controller/1',     'ROS2_DDS_Bridge/2',           'autorouting','on');
        add_line(modelName, 'ROS2_DDS_Bridge/3',           'CARLA_Vehicle_Plant/1',       'autorouting','on');
        add_line(modelName, 'ROS2_DDS_Bridge/4',           'Cockpit_LCD_HUD_Audio/1',     'autorouting','on');

        Simulink.BlockDiagram.arrangeSystem(modelName);
        save_system(modelName, outSlx);
    end

    fprintf('[OK] Saved MBD Architecture model: %s\n', outSlx);

    try
        if ~exist(fileparts(outImg), 'dir')
            mkdir(fileparts(outImg));
        end
        print(['-s' modelName], '-dpng', '-r180', outImg);
        fprintf('[OK] Exported HD Architecture PNG: %s\n', outImg);
    catch ME
        fprintf('[WARN] PNG export skipped: %s\n', ME.message);
    end

    close_system(modelName, 0);
end

function mkSub(modelName, name, pos, col, ins, outs)
    p = [modelName '/' name];
    add_block('built-in/Subsystem', p, 'Position', pos, 'BackgroundColor', col);
    for k = 1:numel(ins)
        add_block('built-in/Inport', [p '/' ins{k}], 'Port', num2str(k), ...
            'Position', [30, 30+k*55, 60, 44+k*55]);
    end
    for k = 1:numel(outs)
        add_block('built-in/Outport', [p '/' outs{k}], 'Port', num2str(k), ...
            'Position', [260, 30+k*55, 290, 44+k*55]);
    end
    if ~isempty(outs) && ~isempty(ins)
        try
            add_line(p, [ins{1} '/1'], [outs{1} '/1'], 'autorouting', 'on');
        catch
        end
    end
end
