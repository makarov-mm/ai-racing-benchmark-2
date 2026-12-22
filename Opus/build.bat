@echo off
rem Usage: build.bat Release  or  build.bat Debug  (add "clean" to rebuild from scratch)
setlocal EnableExtensions DisableDelayedExpansion
powershell -NoLogo -NoProfile -ExecutionPolicy Bypass -File "%~dp0scripts\build.ps1" %*
set "CODE=%ERRORLEVEL%"
rem Explorer starts batch files as: cmd /c ""path" ". Only then keep the window open.
set "LINE=%CMDCMDLINE:"=#%"
if not "%LINE:##=%"=="%LINE%" if not defined KROMKA_NOPAUSE pause
exit /b %CODE%
