@echo off
title SD card check (Teensy built-in slot)
rem Builds + uploads the SD card check (3 tries, soft reboot), then shows its result.
rem Close the dashboard / other serial monitors first: only one program can use the Teensy.
cd /d "%~dp0"
set "PATH=%USERPROFILE%\.platformio\penv\Scripts;%PATH%"
set "ROOT=%~dp0..\..\.."
set "PY=%ROOT%\.venv\Scripts\python.exe"
if not exist "%PY%" set PY=python
for /f %%t in ('powershell -NoProfile -Command "Get-Date -Format yyyyMMdd-HHmmss"') do set STAMP=%%t
set "LOG=%ROOT%\bench_results\setup\sd-check-%STAMP%.log"
pio run -t upload > "%ROOT%\bench_results\setup\sd-check-build.log" 2>&1
if errorlevel 1 (
  type "%ROOT%\bench_results\setup\sd-check-build.log"
  echo.
  echo Build/upload failed - see above. If it kept waiting for the board, press the Teensy's button and run this again.
  pause
  exit /b 1
)
echo Uploaded. Reading the result (up to 60 s)...
"%PY%" "%ROOT%\tools\serial_session.py" --until "#sdcheck,result" --seconds 60 --out "%LOG%"
echo.
echo Saved to %LOG%
pause
