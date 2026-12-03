@echo off
rem Opens the Teensy sensor dashboard (tools\dashboard.py).
cd /d "%~dp0.."
set "PY=.venv\Scripts\python.exe"
if not exist "%PY%" set "PY=python"
"%PY%" -c "import serial" 2>nul || "%PY%" -m pip install pyserial
"%PY%" tools\dashboard.py %*
if errorlevel 1 pause
