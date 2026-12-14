@echo off
setlocal
cd /d "%~dp0"
docker image inspect swarm-gazebo-px4:step2 >nul 2>&1
if errorlevel 1 goto fail
docker build --pull=false -t swarm-gazebo-px4:step2 - < docker\Dockerfile.svg
if errorlevel 1 goto fail
echo SVG support installed. Recreate the stand from the GUI.
pause
exit /b 0
:fail
echo SVG fix failed. Check Docker Desktop and build output.
pause
exit /b 1
