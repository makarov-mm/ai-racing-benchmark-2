@echo off
setlocal EnableExtensions

set "ROOT=%~dp0"
if "%ROOT:~-1%"=="\" set "ROOT=%ROOT:~0,-1%"
set "EXE=%ROOT%\bin\x64\Release\SolarisCorsa.exe"

if not exist "%EXE%" (
    echo [ERROR] Release executable not found at "%EXE%".
    echo Run "build.bat Release" first.
    exit /b 1
)

"%EXE%" %*
exit /b %ERRORLEVEL%
