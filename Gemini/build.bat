@echo off
setlocal EnableExtensions EnableDelayedExpansion

set "ROOT_DIR=%~dp0"
if "%ROOT_DIR:~-1%"=="\" set "ROOT_DIR=%ROOT_DIR:~0,-1%"

set "CONFIG=%~1"
if "%CONFIG%"=="" set "CONFIG=Release"

if /I not "%CONFIG%"=="Release" if /I not "%CONFIG%"=="Debug" (
    echo [BUILD ERROR] Invalid configuration "%CONFIG%". Expected "Release" or "Debug".
    exit /b 2
)

if /I "%CONFIG%"=="release" set "CONFIG=Release"
if /I "%CONFIG%"=="debug" set "CONFIG=Debug"

echo ============================================================
echo  Costa Veloce Build System - Configuration: %CONFIG% (x64)
echo ============================================================

REM 1. Locate Visual Studio (prefer VS 2026 [18.0,19.0), fallback to latest with MSBuild)
set "VSWHERE=%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe"
if not exist "%VSWHERE%" (
    echo [BUILD ERROR] vswhere.exe not found at "%VSWHERE%". Install Visual Studio 2026 with C++ workload.
    exit /b 3
)

set "VS_PATH="
for /f "usebackq delims=" %%I in (`"%VSWHERE%" -version [18.0^,19.0^) -requires Microsoft.Component.MSBuild -property installationPath`) do (
    set "VS_PATH=%%I"
)
if "%VS_PATH%"=="" (
    for /f "usebackq delims=" %%I in (`"%VSWHERE%" -latest -requires Microsoft.Component.MSBuild -property installationPath`) do (
        set "VS_PATH=%%I"
    )
)
if "%VS_PATH%"=="" (
    echo [BUILD ERROR] No Visual Studio installation with MSBuild and C++ tools was found.
    exit /b 4
)

set "MSBUILD_EXE=%VS_PATH%\MSBuild\Current\Bin\amd64\MSBuild.exe"
if not exist "%MSBUILD_EXE%" (
    set "MSBUILD_EXE=%VS_PATH%\MSBuild\Current\Bin\MSBuild.exe"
)
if not exist "%MSBUILD_EXE%" (
    echo [BUILD ERROR] MSBuild.exe not found inside "%VS_PATH%".
    exit /b 5
)

REM 2. Locate VULKAN_SDK
if not "%VULKAN_SDK%"=="" (
    if not exist "%VULKAN_SDK%\Include\vulkan\vulkan.h" (
        set "VULKAN_SDK="
    )
)
if "%VULKAN_SDK%"=="" (
    if exist "C:\VulkanSDK" (
        for /f "delims=" %%D in ('dir /b /ad /o-n "C:\VulkanSDK"') do (
            if "%VULKAN_SDK%"=="" (
                if exist "C:\VulkanSDK\%%D\Include\vulkan\vulkan.h" (
                    set "VULKAN_SDK=C:\VulkanSDK\%%D"
                )
            )
        )
    )
)
if "%VULKAN_SDK%"=="" (
    echo [BUILD ERROR] VULKAN_SDK is not set and no valid Vulkan SDK was found under C:\VulkanSDK.
    exit /b 6
)
if not exist "%VULKAN_SDK%\Include\vulkan\vulkan.h" (
    echo [BUILD ERROR] Vulkan header missing: "%VULKAN_SDK%\Include\vulkan\vulkan.h".
    exit /b 7
)
if not exist "%VULKAN_SDK%\Lib\vulkan-1.lib" (
    echo [BUILD ERROR] Vulkan import library missing: "%VULKAN_SDK%\Lib\vulkan-1.lib".
    exit /b 8
)

set "GLSLC_EXE=%VULKAN_SDK%\Bin\glslc.exe"
set "GLSLANG_EXE=%VULKAN_SDK%\Bin\glslangValidator.exe"
set "USE_GLSLC=1"
if not exist "%GLSLC_EXE%" (
    set "USE_GLSLC=0"
    if not exist "%GLSLANG_EXE%" (
        echo [BUILD ERROR] Neither glslc.exe nor glslangValidator.exe found in "%VULKAN_SDK%\Bin".
        exit /b 9
    )
)

echo [INFO] Visual Studio : "%VS_PATH%"
echo [INFO] MSBuild       : "%MSBUILD_EXE%"
echo [INFO] VULKAN_SDK    : "%VULKAN_SDK%"

REM 3. Compile GLSL Shaders to SPIR-V
set "SHADER_SRC_DIR=%ROOT_DIR%\shaders"
set "OUT_BIN_DIR=%ROOT_DIR%\bin\x64\%CONFIG%"
set "SHADER_OUT_DIR=%OUT_BIN_DIR%\shaders"

if not exist "%SHADER_SRC_DIR%" (
    echo [BUILD ERROR] Shader source directory "%SHADER_SRC_DIR%" does not exist.
    exit /b 10
)

if not exist "%SHADER_OUT_DIR%" mkdir "%SHADER_OUT_DIR%"
if errorlevel 1 (
    echo [BUILD ERROR] Failed to create shader output directory "%SHADER_OUT_DIR%".
    exit /b 11
)

del /q "%SHADER_OUT_DIR%\*.spv" >nul 2>&1

set /a SHADER_COUNT=0
for %%E in (vert frag comp) do (
    for %%F in ("%SHADER_SRC_DIR%\*.%%E") do (
        if exist "%%~fF" (
            set /a SHADER_COUNT+=1
            echo [SHADER] Compiling %%~nxF ...
            if "!USE_GLSLC!"=="1" (
                "%GLSLC_EXE%" --target-env=vulkan1.3 -O -I"%SHADER_SRC_DIR%" "%%~fF" -o "%SHADER_OUT_DIR%\%%~nxF.spv"
            ) else (
                "%GLSLANG_EXE%" --target-env vulkan1.3 -V -I"%SHADER_SRC_DIR%" "%%~fF" -o "%SHADER_OUT_DIR%\%%~nxF.spv"
            )
            if errorlevel 1 (
                echo [BUILD ERROR] Failed compiling shader "%%~fF".
                exit /b 12
            )
        )
    )
)

if !SHADER_COUNT! EQU 0 (
    echo [BUILD ERROR] No GLSL shaders found in "%SHADER_SRC_DIR%".
    exit /b 13
)
echo [INFO] Compiled !SHADER_COUNT! SPIR-V shaders to "%SHADER_OUT_DIR%".

REM 4. Build C++ Solution via MSBuild
echo [CXX] Building CostaVeloce.sln (%CONFIG%^|x64) ...
"%MSBUILD_EXE%" "%ROOT_DIR%\CostaVeloce.sln" /t:Rebuild /p:Configuration=%CONFIG% /p:Platform=x64 /m /nologo /v:minimal
set "MSB_ERR=%ERRORLEVEL%"
if not "%MSB_ERR%"=="0" (
    echo [BUILD ERROR] MSBuild failed for configuration %CONFIG%^|x64 with exit code %MSB_ERR%.
    exit /b %MSB_ERR%
)

if not exist "%OUT_BIN_DIR%\CostaVeloce.exe" (
    echo [BUILD ERROR] Expected game binary "%OUT_BIN_DIR%\CostaVeloce.exe" was not produced.
    exit /b 14
)
if not exist "%OUT_BIN_DIR%\CostaVeloceTests.exe" (
    echo [BUILD ERROR] Expected test binary "%OUT_BIN_DIR%\CostaVeloceTests.exe" was not produced.
    exit /b 15
)

echo ============================================================
echo  BUILD SUCCEEDED: "%OUT_BIN_DIR%\CostaVeloce.exe"
echo ============================================================
exit /b 0
