@echo off
rem Terminal view of what the RadioMaster Pocket sends through the XR1 Nano (B, pins 0/1).
rem Needs the test bench firmware on the Teensy. Close the test bench window first:
rem only one program can use the Teensy at a time. Ctrl+C to quit.
cd /d "%~dp0.."
if exist ".venv\Scripts\python.exe" (
  ".venv\Scripts\python.exe" tools\pocket_monitor.py %*
) else (
  python tools\pocket_monitor.py %*
)
pause
