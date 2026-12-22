@echo off
rem Clean build, headless tests, window self-test and benchmark in one go; summary goes to build\logs\check.txt
rem Usage: scripts\check.bat "build,tests,racetest,modes,captures,raster,raytraced"  (any subset of the steps in check.ps1, quotes required)
setlocal EnableExtensions DisableDelayedExpansion
powershell -NoLogo -NoProfile -ExecutionPolicy Bypass -File "%~dp0check.ps1" %*
set "CODE=%ERRORLEVEL%"
timeout /t 3 >nul
exit /b %CODE%
