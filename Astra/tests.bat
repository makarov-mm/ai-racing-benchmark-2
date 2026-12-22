@echo off
setlocal
if not exist "%~dp0bin\x64\Release\Astra.exe" (
  call "%~dp0build.bat" Release
  if errorlevel 1 exit /b 1
)
pushd "%~dp0"
"%~dp0bin\x64\Release\Astra.exe" --tests
set "rc=%errorlevel%"
if exist tests.log type tests.log
popd
exit /b %rc%

