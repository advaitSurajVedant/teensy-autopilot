@echo off
title SD card check
rem Uploads the SD card check, then shows its result. It doesn't use the Rust firmware, so a
rem pass means the card and the slot are fine.
rem Close the dashboard first: only one program can use the Teensy at a time.
cd /d "%~dp0"
set "ROOT=%~dp0..\..\.."
set "PATH=%ROOT%\.venv\Scripts;%USERPROFILE%\.platformio\penv\Scripts;%PATH%"
pio run -t upload
if errorlevel 1 (
  echo.
  echo Build or upload failed, see above. If it kept waiting for the board, press the Teensy's button and run this again.
  pause
  exit /b 1
)
echo Uploaded. Reading the result, up to 60 s...
python "%ROOT%\tools\serial_session.py" --until "#sdcheck,result" --seconds 60 --out "%ROOT%\bench_results\sd_check\last.log"
pause
