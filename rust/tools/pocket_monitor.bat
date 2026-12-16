@echo off
rem Shows what the RadioMaster Pocket sends through the receiver, in a terminal. Ctrl+C quits.
rem Needs the C++ test bench firmware on the Teensy ("Upload firmware" in the dashboard).
rem Close the dashboard first: only one program can use the Teensy at a time.
cd /d "%~dp0.."
set "PY=.venv\Scripts\python.exe"
if not exist "%PY%" set "PY=python"
"%PY%" tools\pocket_monitor.py %*
pause
