@echo off
title SD card test (Rust)
rem Uploads the Rust SD bench firmware, then writes, reads back and checks 1 MiB and logs at
rem 200 and 2000 lines/s. The report goes to bench_results\sd\<date-time>\.
rem Close the dashboard first: only one program can use the Teensy at a time.
cd /d "%~dp0..\.."
set "PATH=%USERPROFILE%\.cargo\bin;%PATH%"
set "PY=.venv\Scripts\python.exe"
if not exist "%PY%" set "PY=python"
"%PY%" tools\bench.py run sd --auto --no-plot
pause
