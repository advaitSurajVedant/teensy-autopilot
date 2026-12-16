@echo off
rem Builds and uploads the ELRS loopback test (retries: Teensy uploads fail about half the time),
rem then opens the serial monitor. Stop Codex/Gemini board runs first: only one program can use the Teensy.
cd /d "%~dp0"
set PIO=pio
where pio >nul 2>nul || set "PIO=%USERPROFILE%\.platformio\penv\Scripts\pio.exe"
for /l %%i in (1,1,3) do (
  echo.
  echo === Upload attempt %%i of 3 ===
  "%PIO%" run -t upload && goto monitor
  timeout /t 3 >nul
)
echo.
echo Upload failed 3 times. Press the white button on the Teensy, then run this again.
pause
exit /b 1
:monitor
echo.
echo === Uploaded. Serial monitor (Ctrl+C to quit) ===
"%PIO%" device monitor
