@echo off
rem Halcyon Ridge - automatic checks of the physics and the race rules (no window, no GPU).
rem Exit code 0 = all checks passed.
setlocal EnableExtensions
set "ROOT=%~dp0"
set "EXE=%ROOT%bin\x64\Release\HalcyonRidgeTests.exe"
if not exist "%EXE%" (
    echo [tests] "%EXE%" not found - building Release first.
    call "%ROOT%build.bat" Release
    if errorlevel 1 (
        echo [tests] ERROR: the build failed, the checks were not run.
        exit /b 3
    )
)
"%EXE%" "%TEMP%\halcyon_ridge_tests_record.tmp"
set "RC=%errorlevel%"
if not "%RC%"=="0" echo [tests] FAILED with exit code %RC%
exit /b %RC%
