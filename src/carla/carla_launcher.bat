@echo off
title MGSC 2026 - CARLA + ROS 2 + MATLAB Launcher
tasklist /FI "IMAGENAME eq CarlaUE4-Win64-Shipping.exe" 2>NUL | find /I "CarlaUE4-Win64-Shipping.exe" >NUL
if errorlevel 1 (
    if exist "G:\CARLA_0.9.15\WindowsNoEditor\CarlaUE4.exe" (
        echo Starting CARLA 0.9.15 Server...
        start "" "G:\CARLA_0.9.15\WindowsNoEditor\CarlaUE4.exe" -windowed -ResX=960 -ResY=540
        timeout /t 8 >nul
    ) else (
        echo [INFO] CarlaUE4.exe belum diekstrak di G:\CARLA_0.9.15\WindowsNoEditor
    )
) else (
    echo [OK] CARLA 0.9.15 Server sudah berjalan.
)
"C:\Users\USER\miniconda3\envs\carla37\python.exe" "C:\Users\USER\Desktop\Realtime-ROS2-Autonomous-Vehicle-Safety\src\carla\carla_mgsc_app.py"
