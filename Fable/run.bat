@echo off
rem Halcyon Ridge - starts the Release build. Extra arguments are passed on, e.g.  run.bat --benchmark
setlocal EnableExtensions
set "EXE=%~dp0bin\x64\Release\HalcyonRidge.exe"
if not exist "%EXE%" (
    echo [run] "%EXE%" not found. Run "build.bat Release" first.
    exit /b 1
)
"%EXE%" %*
exit /b %errorlevel%
