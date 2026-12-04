@echo off
rem UDP link test - double click to run.
rem Connect the PC to the car's WiFi hotspot "FIRE-CAR" (pass 12345678) first.

chcp 65001 >nul
set PYTHONUTF8=1
set PYTHONIOENCODING=utf-8

set PY=C:\Espressif\tools\python\v5.3.5\venv\Scripts\python.exe
if not exist "%PY%" set PY=python

echo ==============================================
echo   UDP link test  (target 192.168.4.1:3333)
echo ==============================================
echo.

if "%~1"=="" (
    "%PY%" "%~dp0udp_test.py"
) else (
    "%PY%" "%~dp0udp_test.py" %*
)

echo.
pause
