@echo off
title MGSC 2026 - ONE-CLICK LAUNCHER (LOW GRAPHICS - LAPTOP FRIENDLY)
set CARLA_QUALITY=Low
set CARLA_RESX=800
set CARLA_RESY=600
echo [LOW GRAPHICS] Running CARLA 0.9.15 (Low 800x600) + ROS 2 + MATLAB + HUD...
set ROOT=%~dp0
if "%ROOT:~-1%"=="\" set ROOT=%ROOT:~0,-1%
set PY=python
if exist "%USERPROFILE%\miniconda3\python.exe" set PY=%USERPROFILE%\miniconda3\python.exe
set PY37=%PY%
if exist "%USERPROFILE%\miniconda3\envs\carla37\python.exe" set PY37=%USERPROFILE%\miniconda3\envs\carla37\python.exe
if not defined MATLAB_EXE set MATLAB_EXE=C:\Program Files\MATLAB\R2025b\bin\matlab.exe
if not defined CARLA_EXE set CARLA_EXE=G:\CARLA_0.9.15\WindowsNoEditor\CarlaUE4.exe
set MATLAB_DIR=%ROOT%\src\matlab
set MATLAB_DIR_SLASH=%MATLAB_DIR:\=/%

if exist "%CARLA_EXE%" (
    tasklist /FI "IMAGENAME eq CarlaUE4-Win64-Shipping.exe" 2>NUL | find /I "CarlaUE4-Win64-Shipping.exe" >NUL
    if errorlevel 1 (
        start "" "%CARLA_EXE%" -windowed -ResX=800 -ResY=600 -quality-level=Low
    )
)
start "ROS2 Broker [CARLA-MATLAB LOOP]" cmd /k "color 0A && "%PY%" "%ROOT%\src\term_broker.py" --latency-ms 50 --drop 0.0"
start "ROS2 Publisher [LiDAR/Ego]" cmd /k "color 0B && "%PY%" "%ROOT%\src\term_publisher.py" --noise 0.15"
start "ROS2 Subscriber [Control/Shield]" cmd /k "color 0E && "%PY%" "%ROOT%\src\term_subscriber.py" --mode rl_shield --speed 9.0"
if exist "%MATLAB_EXE%" (
    start "" "%MATLAB_EXE%" -nosplash -r "cd('%MATLAB_DIR_SLASH%'); open_system('CollisionAvoidanceSystem.slx'); matlab_ros2_carla_loop;"
)
timeout /t 15 /nobreak >nul
start "CARLA HUD" "%PY37%" "%ROOT%\src\carla\carla_mgsc_app.py" --autostart --town Town10HD_Opt --weather ClearNoon --vehicle vehicle.tesla.model3 --color 18,18,22
echo [OK] Low-Graphics Full Stack Running!
