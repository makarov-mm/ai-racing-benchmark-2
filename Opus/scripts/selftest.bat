@echo off
rem Drives the real window through start, pause, resize, restart and exit; report goes to bin\x64\Release\selftest
call "%~dp0..\run.bat" --selftest
exit /b %ERRORLEVEL%
