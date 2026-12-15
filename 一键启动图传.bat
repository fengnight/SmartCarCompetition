@echo off
cd /d "%~dp0"
title VisionTrack Bluetooth image monitor
echo ==========================================
echo   VisionTrack  Bluetooth image monitor
echo   (car power on, bluetooth paired)
echo ==========================================
echo.
where py >nul 2>nul
if %errorlevel%==0 goto use_py
where python >nul 2>nul
if %errorlevel%==0 goto use_python
echo Python not found.
echo Install Python 3, or run manually:  py tools\bt_monitor.py --auto
pause
exit /b 1

:use_py
py tools\bt_monitor.py --auto
goto done

:use_python
python tools\bt_monitor.py --auto

:done
echo.
echo Exited. Press any key to close...
pause >nul
