@echo off
rem Builds and uploads the radio loopback test, then opens the serial monitor (Ctrl+C quits).
rem Close the dashboard first: only one program can use the Teensy at a time.
cd /d "%~dp0"
set "PATH=%~dp0..\..\..\.venv\Scripts;%USERPROFILE%\.platformio\penv\Scripts;%PATH%"
pio run -t upload
if errorlevel 1 (
  echo.
  echo Build or upload failed, see above. If it kept waiting for the board, press the Teensy's button and run this again.
  pause
  exit /b 1
)
pio device monitor
