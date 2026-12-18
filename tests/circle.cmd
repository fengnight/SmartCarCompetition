@echo off
setlocal
cd /d "%~dp0.."
if not defined VCVARS if exist "C:\visual studio\community\VC\Auxiliary\Build\vcvars64.bat" set "VCVARS=C:\visual studio\community\VC\Auxiliary\Build\vcvars64.bat"
if not defined VCVARS set "VCVARS=C:\Program Files\Microsoft Visual Studio\18\Community\VC\Auxiliary\Build\vcvars64.bat"
call "%VCVARS%" >nul
if not "%errorlevel%"=="0" exit /b 1
set "OUT=%TEMP%\vt_circle"
if not exist "%OUT%" mkdir "%OUT%"
set "FW=firmware\E04_pwm_demo\code"
cl /nologo /utf-8 /I%FW% tests\circle.c %FW%\ring_ctrl.c %FW%\fork_ctrl.c %FW%\control.c %FW%\common_var.c /Fo:%OUT%\ /Fe:%OUT%\circle.exe
if not "%errorlevel%"=="0" exit /b 1
"%OUT%\circle.exe"
if not "%errorlevel%"=="0" exit /b 1
cl /nologo /utf-8 /I%FW% tests\fork.c %FW%\ring_ctrl.c %FW%\fork_ctrl.c %FW%\control.c %FW%\common_var.c /Fo:%OUT%\ /Fe:%OUT%\fork.exe
if not "%errorlevel%"=="0" exit /b 1
"%OUT%\fork.exe"
if not "%errorlevel%"=="0" exit /b 1
cl /nologo /utf-8 /O2 /I simulation\vision simulation\src\*.c simulation\vision\*.c /Fo:%OUT%\ /Fe:%OUT%\sim.exe
if not "%errorlevel%"=="0" exit /b 1
"%OUT%\sim.exe" --mode vision --lut --frames-dir simulation/data/frames --csv "%OUT%\vision.csv" > "%OUT%\vision.log"
exit /b %errorlevel%
