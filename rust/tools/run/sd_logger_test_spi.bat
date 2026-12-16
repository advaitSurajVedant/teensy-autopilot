@echo off
title Rust SD logger bench test (old SPI driver, for comparison)
rem Same as sd_logger_test.bat but builds the Rust firmware with the old
rem bit-banged SPI SD driver (--features sd-spi). Report in bench_results\sd_spi\<date-time>\.
rem After this one, unplug the Teensy once before running the SDIO test again
rem (the card stays in SPI mode until it loses power).
cd /d "%~dp0..\.."
set "PATH=%USERPROFILE%\.platformio\penv\Scripts;%USERPROFILE%\.cargo\bin;%PATH%"
set "PY=.venv\Scripts\python.exe"
if not exist "%PY%" set PY=python
echo Building, uploading and testing - about 1-2 minutes, output appears at the end...
"%PY%" tools\bench.py run sd_spi --auto --no-plot > bench_results\setup\sd-logger-test-spi.log 2>&1
type bench_results\setup\sd-logger-test-spi.log
echo.
echo Full console output saved to bench_results\setup\sd-logger-test-spi.log
pause
