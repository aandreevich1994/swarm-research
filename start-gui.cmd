@echo off
setlocal
cd /d "%~dp0"
if not exist ".venv\Scripts\python.exe" (
  echo Creating Python virtual environment...
  py -3 -m venv .venv
  if errorlevel 1 (echo Python 3 not found. Install Python 3.11+ and try again.& pause & exit /b 1)
)
echo Installing / checking NiceGUI...
".venv\Scripts\python.exe" -m pip install -r requirements.txt
if errorlevel 1 (echo Failed to install dependencies.& pause & exit /b 1)
echo Opening Swarm Lab at http://127.0.0.1:8088
echo Keep this console open to run the GUI. Press Ctrl+C to close.
".venv\Scripts\python.exe" app\main.py
if errorlevel 1 pause
