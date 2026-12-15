@echo off
setlocal
if not defined VCVARS set "VCVARS=C:\Program Files\Microsoft Visual Studio\18\Community\VC\Auxiliary\Build\vcvars64.bat"
call "%VCVARS%" >nul
if errorlevel 1 exit /b 1
cd /d "%~dp0.."
if not exist tests\build mkdir tests\build
cl /nologo /utf-8 /W3 /O2 /MT /I simulation\vision /Fo:tests\build\ /Fe:tests\build\sim.exe simulation\src\*.c simulation\vision\*.c
if errorlevel 1 exit /b 1
tests\build\sim.exe --mode track --csv tests\build\track.csv > tests\build\track.log
if errorlevel 1 exit /b 1
tests\build\sim.exe --mode vision --lut --frames-dir simulation/data/frames --csv tests\build\vision.csv > tests\build\vision.log
exit /b %errorlevel%
