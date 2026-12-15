@echo off
chcp 65001 >nul
cd /d "%~dp0"
if not exist sim.exe (
    echo sim.exe not found. Please run build.bat first.
    pause
    exit /b 1
)
sim.exe --mode all
echo.
echo CSV files: track.csv / vision.csv
echo Plot: python ..\tools\plot_csv.py track.csv track.svg
pause
