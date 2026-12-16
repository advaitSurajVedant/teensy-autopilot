@echo off
rem Opens the dashboard: every sensor, the radio and the SD card in one window.
rem Close other serial monitors first: only one program can use the Teensy at a time.
cd /d "%~dp0.."
set "PY=.venv\Scripts\python.exe"
if not exist "%PY%" set "PY=python"
"%PY%" tools\test_bench.py %*
if errorlevel 1 pause
