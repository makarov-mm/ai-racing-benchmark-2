@echo off
setlocal EnableExtensions

set "ROOT=%~dp0"
if "%ROOT:~-1%"=="\" set "ROOT=%ROOT:~0,-1%"
set "TEST_EXE=%ROOT%\bin\x64\Release\SolarisCorsaTests.exe"

if not exist "%TEST_EXE%" (
    echo [INFO] Test executable not found, building Release first...
    call "%ROOT%\build.bat" Release
    if errorlevel 1 exit /b %ERRORLEVEL%
)

echo ========================================================================
echo  Solaris Corsa - Headless Physics ^& Game Logic Tests
echo ========================================================================
"%TEST_EXE%" %*
set "RC=%ERRORLEVEL%"
if not "%RC%"=="0" (
    echo [FAIL] Tests failed with exit code %RC%.
    exit /b %RC%
)
echo [PASS] All automated tests passed.
exit /b 0
