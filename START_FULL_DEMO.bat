@echo off
title MGSC 2026 - FULL CLOSED-LOOP LAUNCHER (CARLA + ROS 2 + MATLAB)
set ROOT=%~dp0
if "%ROOT:~-1%"=="\" set ROOT=%ROOT:~0,-1%

REM --- Auto-detect Python / Conda carla37 (sesuaikan jika path berbeda) ---
set PY=python
if exist "%USERPROFILE%\miniconda3\python.exe" set PY=%USERPROFILE%\miniconda3\python.exe
set PY37=%PY%
if exist "%USERPROFILE%\miniconda3\envs\carla37\python.exe" set PY37=%USERPROFILE%\miniconda3\envs\carla37\python.exe

REM --- Auto-detect MATLAB & CARLA (override lewat env var MATLAB_EXE / CARLA_EXE bila perlu) ---
if not defined MATLAB_EXE set MATLAB_EXE=C:\Program Files\MATLAB\R2025b\bin\matlab.exe
if not defined CARLA_EXE set CARLA_EXE=G:\CARLA_0.9.15\WindowsNoEditor\CarlaUE4.exe

set MATLAB_DIR=%ROOT%\src\matlab
set MATLAB_DIR_SLASH=%MATLAB_DIR:\=/%

if not defined CARLA_QUALITY set CARLA_QUALITY=Epic
echo [1/4] Menjalankan CARLA 0.9.15 Server (%CARLA_QUALITY% quality, 1280x720, Town10HD_Opt)...
if exist "%CARLA_EXE%" (
    tasklist /FI "IMAGENAME eq CarlaUE4-Win64-Shipping.exe" 2>NUL | find /I "CarlaUE4-Win64-Shipping.exe" >NUL
    if errorlevel 1 (
        start "" "%CARLA_EXE%" -windowed -ResX=1280 -ResY=720 -quality-level=%CARLA_QUALITY%
    )
) else (
    echo [WARN] CARLA tidak ditemukan di %CARLA_EXE% - set env var CARLA_EXE atau buka manual.
)

echo [2/4] Menjalankan 3 Terminal ROS 2 (Broker :9100, Publisher :9101, Subscriber :9102)...
start "ROS2 Broker [CARLA-MATLAB LOOP]" cmd /k "color 0A && "%PY%" "%ROOT%\src\term_broker.py" --latency-ms 50 --drop 0.0"
start "ROS2 Publisher [LiDAR/Ego]" cmd /k "color 0B && "%PY%" "%ROOT%\src\term_publisher.py" --noise 0.15"
start "ROS2 Subscriber [Control/Shield]" cmd /k "color 0E && "%PY%" "%ROOT%\src\term_subscriber.py" --mode rl_shield --speed 9.0"

echo [3/4] Menjalankan MATLAB R2025b (Simulink + Live Closed-Loop :9105)...
if exist "%MATLAB_EXE%" (
    start "" "%MATLAB_EXE%" -nosplash -r "cd('%MATLAB_DIR_SLASH%'); open_system('CollisionAvoidanceSystem.slx'); matlab_ros2_carla_loop;"
) else (
    echo [WARN] MATLAB tidak ditemukan di %MATLAB_EXE% - set env var MATLAB_EXE atau jalankan manual.
)

echo Menunggu CARLA server siap di port 2000...
timeout /t 18 /nobreak >nul

echo [4/4] Menjalankan CARLA HUD (LiDAR 360 + ComVis + Navigation Map [M] + FPP [V] + Dual LCD + A* Route)...
start "CARLA HUD" "%PY37%" "%ROOT%\src\carla\carla_mgsc_app.py" --autostart --town Town10HD_Opt --weather ClearSunset --vehicle vehicle.tesla.model3 --color 18,18,22
echo [OK] Seluruh sistem sudah diluncurkan!
