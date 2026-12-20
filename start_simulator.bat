@echo off
title MGSC 2026 - Simulator Launcher
set PY="F:\Unreall\UE_5.8\Engine\Binaries\ThirdParty\Python3\Win64\python.exe"
if not exist %PY% set PY=python
start "" %PY% "C:\Users\USER\Desktop\Realtime-ROS2-Autonomous-Vehicle-Safety\src\simulator_launcher.py"
