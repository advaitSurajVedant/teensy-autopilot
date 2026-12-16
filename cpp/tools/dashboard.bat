@echo off
rem Opens the C++ sensor dashboard.
rem Close other serial monitors first: only one program can use the Teensy at a time.
cd /d "%~dp0.."
set "PY=.venv\Scripts\python.exe"
if not exist "%PY%" set "PY=python"
"%PY%" tools\dashboard.py %*
if errorlevel 1 pause
