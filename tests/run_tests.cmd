@echo off
setlocal enabledelayedexpansion
if not defined VCVARS set "VCVARS=C:\Program Files\Microsoft Visual Studio\18\Community\VC\Auxiliary\Build\vcvars64.bat"
call "%VCVARS%" >nul
if errorlevel 1 exit /b 1
cd /d "%~dp0.."
if not exist tests\build mkdir tests\build
set failed=0
for %%f in (app bt) do (
 cl /nologo /utf-8 /W3 /I tests\stubs /I firmware\E04_pwm_demo\code tests\test_%%f.c firmware\E04_pwm_demo\code\control.c firmware\E04_pwm_demo\code\common_var.c /Fe:tests\build\test_%%f.exe /Fo:tests\build\
 if errorlevel 1 exit /b 1
)
for %%t in (lost startup rollover camera restart latch motor) do (
 echo TEST app %%t
 tests\build\test_app.exe %%t
 if errorlevel 1 set failed=1
)
for %%t in (source overflow half overlay) do (
 echo TEST bt %%t
 tests\build\test_bt.exe %%t
 if errorlevel 1 set failed=1
)
exit /b !failed!
