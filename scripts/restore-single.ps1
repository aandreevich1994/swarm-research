$ErrorActionPreference = 'Stop'
Set-Location (Split-Path -Parent $PSScriptRoot)
$files = @('-f','compose.yaml','-f','compose.override.yaml','-f','compose.ros2.yaml','-f','compose.gpu.yaml')
Write-Host 'Restoring proven single-X500 mode...' -ForegroundColor Cyan
& docker compose @files up -d --no-build --force-recreate --no-deps gazebo
if ($LASTEXITCODE -ne 0) { throw 'Failed to restore Gazebo service' }
& docker compose @files up -d --no-build --force-recreate --no-deps ros2
if ($LASTEXITCODE -ne 0) { throw 'Failed to restore ROS2 service' }
Write-Host 'Single mode restored; verify DDS and telemetry in Swarm Lab.' -ForegroundColor Green
