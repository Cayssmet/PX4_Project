@echo off
setlocal

REM ============================================================
REM  MPU6050 gyro zero-drift test (auto reset + capture + analyze)
REM
REM  Double-click        -> COM15
REM  With args           -> capture_gyro.bat COM5
REM ============================================================

cd /d "%~dp0.."

set "PORT=%~1"
if "%PORT%"=="" set "PORT=COM15"
set "DURATION=%~2"
if "%DURATION%"=="" set "DURATION=70"

echo ============================================================
echo   Port: %PORT%    Capture: %DURATION% s
echo.
echo   The board will be RESET automatically, then it runs:
echo     3s countdown  +  gyro bias calibration  +  60s drift test
echo.
echo   ^!^! DO NOT TOUCH THE CAR during the whole test ^!^!
echo ============================================================
echo.
echo   Close idf.py monitor / VOFA+ first, they hold the port.
echo.
pause

echo Capturing...
python tools\capture_serial.py -p %PORT% --reset -d %DURATION% -o "logs\gyro.csv"
if errorlevel 1 goto failed

echo.
echo ============================================================
echo   Analyzing
echo ============================================================
echo.
python -X utf8 tools\analyze_gyro.py "logs\gyro.csv"

echo.
echo Raw data      : logs\gyro.csv
echo Full raw log  : logs\gyro.csv.raw.log
echo.
echo After analysis, the board prints a SCALE CHECK prompt:
echo   rotate the car by hand ONE FULL TURN (360 deg)
echo   and watch the reported heading (should be approx 360).
echo   To watch it: python tools\capture_serial.py -p %PORT% -d 30 -o logs\scale.csv
echo.
pause
exit /b 0

:failed
echo.
echo [FAILED] capture error, see message above.
pause
exit /b 1
