@echo off
title SD card test (Rust, old SPI driver)
rem The same test as sd_logger_test.bat on the old bit-banged SPI driver, to compare speeds.
rem The report goes to bench_results\sd_spi\<date-time>\.
rem Unplug the Teensy afterwards: the card stays in SPI mode until it loses power.
cd /d "%~dp0..\.."
set "PATH=%USERPROFILE%\.cargo\bin;%PATH%"
set "PY=.venv\Scripts\python.exe"
if not exist "%PY%" set "PY=python"
"%PY%" tools\bench.py run sd_spi --auto --no-plot
pause
