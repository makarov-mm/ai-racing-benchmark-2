@echo off
rem Measures the graphics load for 60 seconds, results go to bin\x64\Release\benchmark
call "%~dp0run.bat" --benchmark
exit /b %ERRORLEVEL%
