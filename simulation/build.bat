@echo off
setlocal
set "VCVARS=C:\visual studio\community\VC\Auxiliary\Build\vcvars64.bat"
if not exist "%VCVARS%" set "VCVARS=C:\Program Files\Microsoft Visual Studio\18\Community\VC\Auxiliary\Build\vcvars64.bat"
if not exist "%VCVARS%" (
    echo [ERROR] Visual Studio build tools not found.
    echo Please install Visual Studio with Desktop development with C++
    exit /b 1
)
call "%VCVARS%" >nul
cd /d "%~dp0"
if not exist build mkdir build
echo Building simulation...
cl /nologo /utf-8 /W3 /O2 /MT /I vision /Fo:build\ /Fe:sim.exe src\*.c vision\*.c
if errorlevel 1 (
    echo BUILD FAILED
    exit /b 1
)
echo.
echo Build OK: %~dp0sim.exe
