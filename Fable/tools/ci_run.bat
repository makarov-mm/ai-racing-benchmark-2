@echo off
rem Unattended helper for verification runs: executes the job script build\ci_job.bat from the
rem project root, writes its output to build\logs\job.log and its exit code to build\logs\job.done.
setlocal EnableExtensions
set "ROOT=%~dp0..\"
set "LOGS=%ROOT%build\logs"
if not exist "%LOGS%" mkdir "%LOGS%"
if exist "%LOGS%\job.done" del "%LOGS%\job.done"
if not exist "%ROOT%build\ci_job.bat" (
    > "%LOGS%\job.done" echo no-job
    exit /b 1
)
pushd "%ROOT%"
call "%ROOT%build\ci_job.bat" > "%LOGS%\job.log" 2>&1
set "RC=%errorlevel%"
popd
> "%LOGS%\job.done" echo exit=%RC%
exit /b %RC%
