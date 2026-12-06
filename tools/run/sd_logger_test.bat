@echo off
title Rust SD logger bench test
rem Builds + uploads the Rust bench_sd firmware and runs the SD bench plan
rem (1 MiB write/read/verify, then logging at 200 and 2000 lines/s), with a report in
rem bench_results\sd\<date-time>\. Close other serial monitors first.
cd /d "%~dp0..\.."
set "PATH=%USERPROFILE%\.platformio\penv\Scripts;%USERPROFILE%\.cargo\bin;%PATH%"
set "PY=.venv\Scripts\python.exe"
if not exist "%PY%" set PY=python
echo Building, uploading and testing - about 1-2 minutes, output appears at the end...
"%PY%" tools\bench.py run sd --auto --no-plot > bench_results\setup\sd-logger-test.log 2>&1
type bench_results\setup\sd-logger-test.log
echo.
echo Full console output saved to bench_results\setup\sd-logger-test.log
pause
