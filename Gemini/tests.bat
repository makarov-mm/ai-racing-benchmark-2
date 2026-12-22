@echo off
setlocal EnableExtensions

set "ROOT_DIR=%~dp0"
if "%ROOT_DIR:~-1%"=="\" set "ROOT_DIR=%ROOT_DIR:~0,-1%"
set "TEST_EXE=%ROOT_DIR%\bin\x64\Release\CostaVeloceTests.exe"

if not exist "%TEST_EXE%" (
    echo [TESTS] Test binary not found at "%TEST_EXE%". Building Release first...
    call "%ROOT_DIR%\build.bat" Release
    if errorlevel 1 (
        echo [TESTS ERROR] Build failed prior to running tests.
        exit /b 1
    )
)

echo [TESTS] Running headless physics and game logic verification...
"%TEST_EXE%" %*
set "TEST_ERR=%ERRORLEVEL%"
if not "%TEST_ERR%"=="0" (
    echo [TESTS FAILED] Verification exited with code %TEST_ERR%.
    exit /b %TEST_ERR%
)
echo [TESTS PASSED] All automated checks succeeded.
exit /b 0
