@echo off
title MGSC 2026 - FULL SCREEN 5-MIN RECORDER (CARLA FPP + ROS 2 + MATLAB)
set ROOT=%~dp0
if "%ROOT:~-1%"=="\" set ROOT=%ROOT:~0,-1%
set OUT=%ROOT%\results\MGSC2026_FullStack_5Min_Demo.mp4
set FFMPEG=C:\msys64\ucrt64\bin\ffmpeg.exe

echo [1/2] Pastikan posisi jendela sudah rapi di layar:
echo       - CARLA HUD (mode FPP - tekan V jika belum di kursi setir)
echo       - 3 Terminal ROS 2 CMD (Broker, Publisher, Subscriber)
echo       - MATLAB R2025b (Simulink CollisionAvoidanceSystem.slx + Live Closed-Loop)
echo.
echo Menjalankan full stack lewat START_FULL_DEMO.bat...
call "%ROOT%\START_FULL_DEMO.bat"
echo.
echo Menunggu 10 detik agar kamu sempat merapikan tata letak jendela...
timeout /t 10 /nobreak >nul

echo [2/2] Merekam SELURUH LAYAR selama 5 menit (300 detik) ke:
echo       %OUT%
"%FFMPEG%" -y -f gdigrab -framerate 15 -t 300 -i desktop -vf "scale=1280:-2" -c:v libx264 -pix_fmt yuv420p -preset veryfast -crf 24 -movflags +faststart "%OUT%"
echo.
echo [SELESAI] Video full-stack 5 menit tersimpan di: %OUT%
pause
