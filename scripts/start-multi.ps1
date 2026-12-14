# Start experimental multi PX4. Stable single mode remains available via start-gui.cmd.
$ErrorActionPreference = 'Stop'
Set-Location (Split-Path -Parent $PSScriptRoot)
$files = @('-f','compose.yaml','-f','compose.override.yaml','-f','compose.ros2.yaml','-f','compose.multi.yaml','-f','compose.gpu.yaml')
Write-Host 'Experimental PX4 fleet mode: existing single instance will be recreated.' -ForegroundColor Yellow
& docker compose @files up -d --no-build --force-recreate --no-deps gazebo
if ($LASTEXITCODE -ne 0) { throw 'Gazebo fleet launch failed' }
& docker compose @files up -d --no-build --force-recreate --no-deps ros2
if ($LASTEXITCODE -ne 0) { throw 'ROS2 recreation failed' }
Write-Host 'Check: docker compose logs --tail=80 gazebo' -ForegroundColor Cyan
Write-Host 'In ROS 2: ros2 topic list | grep /drone_' -ForegroundColor Cyan
Write-Host 'The current single-drone mission runner is NOT fleet-aware. Do not run flight scenarios in this mode.' -ForegroundColor Yellow
