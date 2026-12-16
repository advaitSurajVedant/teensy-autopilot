@echo off
rem Teensy test bench: every sensor, both XR1s (keyboard Pocket + messages) and the SD card
rem in one window. "Upload firmware" = the C++ test bench firmware, "Upload Rust flight" =
rem the Rust flight firmware; the window works with both (see README.md, Quick start).
rem Close the dashboard / other serial monitors first: only one program can use the Teensy.
cd /d "%~dp0.."
set "PATH=%USERPROFILE%\.platformio\penv\Scripts;%PATH%"
if exist ".venv\Scripts\python.exe" (
  ".venv\Scripts\python.exe" tools\test_bench.py %*
) else (
  python tools\test_bench.py %*
)
if errorlevel 1 pause
