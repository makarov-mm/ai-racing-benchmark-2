@echo off
if not exist "%~dp0bin\x64\Release\Astra.exe" (
  echo Run build.bat Release first
  exit /b 1
)
start "" "%~dp0bin\x64\Release\Astra.exe" %*
