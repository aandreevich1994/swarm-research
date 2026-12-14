@echo off
setlocal EnableExtensions
cd /d "%~dp0"

rem Compose stack: existing PX4/Gazebo + override + ROS 2.
set "DC=docker compose -f compose.yaml -f compose.override.yaml -f compose.ros2.yaml"

:menu
cls
echo =========================================
echo       SWARM RESEARCH - Control Panel
 echo =========================================
echo 1. Start Gazebo, PX4 and ROS 2
 echo 2. Restart world and reconnect ROS 2
 echo 3. Stop everything
 echo 4. Show logs
 echo 5. Show status
 echo 6. Run smoke test
 echo 0. Exit
 echo.
set /p "choice=Choose action: "
if "%choice%"=="1" goto start
if "%choice%"=="2" goto restart
if "%choice%"=="3" goto stop
if "%choice%"=="4" goto logs
if "%choice%"=="5" goto status
if "%choice%"=="6" goto test
if "%choice%"=="0" goto end
goto menu

:start
call :start_gazebo
if errorlevel 1 goto error
call :reconnect_ros2
if errorlevel 1 goto error
call :ready
if errorlevel 1 goto error
goto done

:restart
echo Restarting Gazebo / PX4 (reload world SDF)...
%DC% restart gazebo
if errorlevel 1 goto error
call :reconnect_ros2
if errorlevel 1 goto error
call :ready
if errorlevel 1 goto error
goto done

:stop
echo Stopping the complete Compose stack...
%DC% down
if errorlevel 1 goto error
echo All services stopped.
goto done

:logs
echo Showing the last 80 log lines of both services.
echo Press Ctrl+C to return, then choose N if asked to terminate batch.
%DC% logs --tail=80 -f gazebo ros2
goto done

:status
%DC% ps
echo.
echo Network namespaces:
docker exec swarm-gazebo readlink /proc/self/ns/net 2>nul
docker exec swarm-ros2 readlink /proc/self/ns/net 2>nul
goto done

:test
if not exist "%~dp0check-stand.ps1" (
  echo Missing check-stand.ps1 in project folder.
  goto done
)
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0check-stand.ps1"
goto done

:start_gazebo
echo Starting Gazebo + PX4...
%DC% up -d --no-build --no-deps gazebo
exit /b %errorlevel%

:reconnect_ros2
rem ROS 2 uses network_mode: service:gazebo.
rem A Gazebo container restart/recreation may leave ROS 2 in an old netns.
rem --force-recreate attaches the ROS 2 container to the CURRENT Gazebo netns.
echo Recreating ROS 2 in the current Gazebo network namespace...
%DC% up -d --no-build --no-deps --force-recreate ros2
exit /b %errorlevel%

:ready
echo.
echo Waiting for PX4 to connect to the DDS Agent...
set /a tries=0
:ready_loop
set /a tries+=1
docker exec swarm-gazebo sh -lc "cd /opt/PX4-Autopilot && ./build/px4_sitl_default/bin/px4-uxrce_dds_client status" 2>nul | findstr /C:"Running, connected" >nul
if not errorlevel 1 goto ready_ok
if %tries% GEQ 45 goto ready_warn
timeout /t 2 /nobreak >nul
goto ready_loop
:ready_ok
echo PX4 DDS: connected.
echo.
echo Gazebo and ROS 2 network namespaces (should match):
docker exec swarm-gazebo readlink /proc/self/ns/net
docker exec swarm-ros2 readlink /proc/self/ns/net
exit /b 0
:ready_warn
echo WARNING: DDS not confirmed yet. Check option 4 (logs) or option 6 (smoke test).
exit /b 0

:error
echo.
echo ERROR: A Docker command failed. Check Docker Desktop and logs.
:done
echo.
pause
goto menu
:end
endlocal
