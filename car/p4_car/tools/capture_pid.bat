@echo off
setlocal

REM ============================================================
REM  One-click: capture serial data + analyze PID step response
REM
REM  Double-click  -> COM15, 30 seconds
REM  With args     -> capture_pid.bat COM5 20
REM ============================================================

cd /d "%~dp0.."

set "PORT=%~1"
if "%PORT%"=="" set "PORT=COM15"
set "DURATION=%~2"
if "%DURATION%"=="" set "DURATION=30"

echo ============================================================
echo   Port: %PORT%    Duration: %DURATION% s
echo   WHEELS WILL SPIN - make sure the car is lifted!
echo ============================================================
echo.
echo   If you see "Access denied", another program is holding
echo   the port (idf.py monitor / VOFA+ / serial assistant).
echo   Close it first.
echo.
pause

echo.
echo Capturing... please wait.
echo.

python tools\capture_serial.py -p %PORT% -d %DURATION% -o "logs\latest.csv"
if errorlevel 1 goto failed

echo.
echo ============================================================
echo   Analyzing
echo ============================================================
echo.
python -X utf8 tools\analyze_pid.py "logs\latest.csv"

echo.
echo Raw data saved to logs\latest.csv
echo.
pause
exit /b 0

:failed
echo.
echo [FAILED] capture error - see message above.
echo.
pause
exit /b 1
