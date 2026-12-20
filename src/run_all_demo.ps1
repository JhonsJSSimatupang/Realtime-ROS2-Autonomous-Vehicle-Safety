# 1-Click Demo Launcher (Windows): Unreal Engine 5.8 + Live Control Bridge
Write-Host "=== MGSC 2026: Launching Unreal Engine 5.8 (CityCompact) ===" -ForegroundColor Cyan
$ue = "F:\Unreall\UE_5.8\Engine\Binaries\Win64\UnrealEditor.exe"
$proj = "C:\Users\USER\Documents\Unreal Projects\ROS2CollisionSim\ROS2CollisionSim.uproject"
if (Test-Path $ue) {
    Start-Process -FilePath $ue -ArgumentList "`"$proj`"", "/Game/Maps/CityCompact"
    Write-Host "Opened CityCompact. In Output Log (Python mode), run:" -ForegroundColor Green
    Write-Host '  py "C:/Users/USER/Desktop/Realtime-ROS2-Autonomous-Vehicle-Safety/simulation/unreal/ue_ros_bridge.py"' -ForegroundColor Yellow
}
Write-Host "`nIn WSL2 Ubuntu, run:" -ForegroundColor Cyan
Write-Host "  ros2 launch ca_bridge ca_system.launch.py noise_std_m:=0.2 latency_ms:=100.0" -ForegroundColor Yellow
Write-Host "  # or Safe RL + Safety Shield node:" -ForegroundColor DarkGray
Write-Host "  ros2 run ca_bridge rl_safety_node" -ForegroundColor Yellow
