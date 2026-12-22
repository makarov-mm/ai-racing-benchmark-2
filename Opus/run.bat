@echo off
rem Starts the Release build, arguments are passed to the game
setlocal EnableExtensions DisableDelayedExpansion
powershell -NoLogo -NoProfile -ExecutionPolicy Bypass -File "%~dp0scripts\run.ps1" %*
set "CODE=%ERRORLEVEL%"
rem Explorer starts batch files as: cmd /c ""path" ". Only then keep the window open.
set "LINE=%CMDCMDLINE:"=#%"
if not "%LINE:##=%"=="%LINE%" if not defined KROMKA_NOPAUSE pause
exit /b %CODE%
