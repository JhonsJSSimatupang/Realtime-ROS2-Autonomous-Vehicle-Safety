function simulink_ros2_hook(phase)
% SIMULINK_ROS2_HOOK  Connects Simulink Run/Stop button to the 3 ROS 2 CMD windows.
%   phase = 'start' -> ensures Broker/Publisher/Subscriber CMDs are open & sends /matlab/hello
%   phase = 'stop'  -> sends /matlab/stop summary packet to Broker (:9100)

if nargin < 1, phase = 'start'; end

here = fileparts(mfilename('fullpath'));
srcDir = fullfile(here, '..');
pyExe = 'C:\Users\USER\miniconda3\python.exe';

brokerPy = fullfile(srcDir, 'term_broker.py');
pubPy    = fullfile(srcDir, 'term_publisher.py');
subPy    = fullfile(srcDir, 'term_subscriber.py');

if strcmpi(phase, 'start')
    fprintf('\n[SIMULINK -> ROS 2] Menekan Run: menghubungkan ke 3 terminal ROS 2 CMD...\n');

    % Launch 3 color-coded ROS 2 CMD windows (Broker, Publisher, Subscriber) if not already listening
    if ~is_udp_port_in_use(9100)
        cmd = sprintf('start "ROS2 Broker [CONNECTED TO MATLAB]" cmd /k "color 0A && "%s" "%s" --latency-ms 50 --drop 0.0"', pyExe, brokerPy);
        system(cmd);
    end
    if ~is_udp_port_in_use(9101)
        cmd = sprintf('start "ROS2 Publisher [LiDAR/Ego]" cmd /k "color 0B && "%s" "%s" --noise 0.15"', pyExe, pubPy);
        system(cmd);
    end
    if ~is_udp_port_in_use(9102)
        cmd = sprintf('start "ROS2 Subscriber [Control/Shield]" cmd /k "color 0E && "%s" "%s" --mode rl_shield --speed 9.0"', pyExe, subPy);
        system(cmd);
    end

    pause(0.8);

    % Send UDP /matlab/hello handshake to Broker (:9100)
    pkt = sprintf('{"topic":"/matlab/hello","source":"Simulink CollisionAvoidanceSystem","status":"RUNNING","t_stop":%.1f}', ...
        str2double(get_param('CollisionAvoidanceSystem', 'StopTime')));
    send_udp('127.0.0.1', 9100, pkt);
    fprintf('[SIMULINK -> ROS 2] Handshake /matlab/hello terkirim ke 127.0.0.1:9100 (OK)\n');

elseif strcmpi(phase, 'stop')
    detail = 'Simulink run selesai';
    try
        if evalin('base', 'exist(''sim_ego_state'', ''var'')')
            st = evalin('base', 'sim_ego_state');
            if isstruct(st) && isfield(st, 'Data') && ~isempty(st.Data)
                last = st.Data(end, :);
                detail = sprintf('END X=%.1fm Y=%.2fm V=%.1fm/s', last(1), last(2), last(3));
            end
        end
    catch
    end
    pkt = sprintf('{"topic":"/matlab/stop","source":"Simulink CollisionAvoidanceSystem","detail":"%s"}', detail);
    send_udp('127.0.0.1', 9100, pkt);
    fprintf('[SIMULINK -> ROS 2] Selesai: %s -> terkirim ke Broker :9100\n', detail);
end
end

function used = is_udp_port_in_use(port)
    used = false;
    try
        [status, out] = system(sprintf('netstat -ano -p udp | findstr ":%d "', port));
        used = (status == 0) && ~isempty(strtrim(out));
    catch
    end
end

function send_udp(host, port, msgStr)
    try
        import java.net.DatagramSocket
        import java.net.DatagramPacket
        import java.net.InetAddress
        sock = DatagramSocket();
        addr = InetAddress.getByName(host);
        bytes = uint8(msgStr);
        pkt = DatagramPacket(bytes, length(bytes), addr, port);
        sock.send(pkt);
        sock.close();
    catch err
        fprintf('[SIMULINK -> ROS 2] UDP warning: %s\n', err.message);
    end
end
