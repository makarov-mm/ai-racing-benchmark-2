@echo off
setlocal EnableExtensions

set "ROOT_DIR=%~dp0"
if "%ROOT_DIR:~-1%"=="\" set "ROOT_DIR=%ROOT_DIR:~0,-1%"
set "EXE_PATH=%ROOT_DIR%\bin\x64\Release\CostaVeloce.exe"

if not exist "%EXE_PATH%" (
    echo [RUN] Release executable not found at "%EXE_PATH%". Building Release first...
    call "%ROOT_DIR%\build.bat" Release
    if errorlevel 1 (
        echo [RUN ERROR] Could not build Release configuration.
        exit /b 1
    )
)

"%EXE_PATH%" %*
set "EXIT_CODE=%ERRORLEVEL%"
if not "%EXIT_CODE%"=="0" (
    echo [RUN ERROR] CostaVeloce.exe exited with code %EXIT_CODE%.
    exit /b %EXIT_CODE%
)
exit /b 0
