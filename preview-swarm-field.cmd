@echo off
setlocal
cd /d "%~dp0"
docker compose -f compose.yaml -f compose.override.yaml -f compose.ros2.yaml -f compose.gpu.yaml -f compose.field-preview.yaml run --rm --no-deps --name swarm-field-preview -e GZ_PARTITION=swarm_field_preview --entrypoint gz gazebo sim -r -v 3 /workspace/swarm_field/world.sdf
if errorlevel 1 pause
