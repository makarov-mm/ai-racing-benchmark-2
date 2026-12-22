@echo off
setlocal EnableExtensions EnableDelayedExpansion

set "CONFIG=%~1"
if "%CONFIG%"=="" set "CONFIG=Release"

if /I not "%CONFIG%"=="Release" if /I not "%CONFIG%"=="Debug" (
    echo [ERROR] Invalid configuration "%CONFIG%". Use Release or Debug.
    exit /b 1
)

set "ROOT=%~dp0"
if "%ROOT:~-1%"=="\" set "ROOT=%ROOT:~0,-1%"

echo ========================================================================
echo  Solaris Corsa - Build [%CONFIG% ^| x64]
echo ========================================================================

:: 1. Locate Vulkan SDK
if defined VULKAN_SDK (
    if not exist "%VULKAN_SDK%\Include\vulkan\vulkan.h" (
        echo [WARN] VULKAN_SDK="%VULKAN_SDK%" missing vulkan.h, searching C:\VulkanSDK...
        set "VULKAN_SDK="
    )
)
if not defined VULKAN_SDK (
    for /f "delims=" %%D in ('dir /b /ad /o-n "C:\VulkanSDK" 2^>nul') do (
        if not defined VULKAN_SDK (
            if exist "C:\VulkanSDK\%%D\Include\vulkan\vulkan.h" (
                set "VULKAN_SDK=C:\VulkanSDK\%%D"
            )
        )
    )
)
if not defined VULKAN_SDK (
    echo [ERROR] Vulkan SDK not found. Set VULKAN_SDK or install Vulkan SDK to C:\VulkanSDK.
    exit /b 2
)
echo [INFO] Vulkan SDK : "%VULKAN_SDK%"

set "GLSLC=%VULKAN_SDK%\Bin\glslc.exe"
set "GLSLANG=%VULKAN_SDK%\Bin\glslangValidator.exe"
if exist "%GLSLC%" (
    set "SHADER_COMPILER=glslc"
    echo [INFO] Shader Tool: "%GLSLC%"
) else if exist "%GLSLANG%" (
    set "SHADER_COMPILER=glslang"
    echo [INFO] Shader Tool: "%GLSLANG%"
) else (
    echo [ERROR] Neither glslc.exe nor glslangValidator.exe found in "%VULKAN_SDK%\Bin".
    exit /b 3
)

:: 2. Locate Visual Studio 2026 (v18 / Toolset v145) via vswhere
set "VSWHERE=%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe"
if not exist "%VSWHERE%" (
    echo [ERROR] vswhere.exe not found at "%VSWHERE%". Install Visual Studio 2026 with Desktop C++ workload.
    exit /b 4
)

set "VS_PATH="
for /f "usebackq delims=" %%I in (`"%VSWHERE%" -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath`) do (
    set "VS_PATH=%%I"
)
if not defined VS_PATH (
    echo [ERROR] Visual Studio with C++ x64 build tools not found.
    exit /b 5
)

set "MSBUILD=%VS_PATH%\MSBuild\Current\Bin\amd64\MSBuild.exe"
if not exist "%MSBUILD%" set "MSBUILD=%VS_PATH%\MSBuild\Current\Bin\MSBuild.exe"
if not exist "%MSBUILD%" (
    echo [ERROR] MSBuild.exe not found under "%VS_PATH%".
    exit /b 6
)
echo [INFO] VS Path    : "%VS_PATH%"
echo [INFO] MSBuild    : "%MSBUILD%"

:: 3. Compile GLSL shaders to SPIR-V into bin\x64\%CONFIG%\shaders
set "SHADER_SRC=%ROOT%\shaders"
set "SHADER_OUT=%ROOT%\bin\x64\%CONFIG%\shaders"
if not exist "%SHADER_OUT%" mkdir "%SHADER_OUT%"

if exist "%SHADER_SRC%" (
    echo [INFO] Compiling GLSL shaders...
    set "SHADER_COUNT=0"
    for %%F in ("%SHADER_SRC%\*.vert" "%SHADER_SRC%\*.frag" "%SHADER_SRC%\*.comp") do (
        if exist "%%~fF" (
            set /a SHADER_COUNT+=1
            set "OUT_SPV=%SHADER_OUT%\%%~nxF.spv"
            if /I "%SHADER_COMPILER%"=="glslc" (
                if /I "%CONFIG%"=="Debug" (
                    "%GLSLC%" --target-env=vulkan1.3 -g -O0 "%%~fF" -o "!OUT_SPV!"
                ) else (
                    "%GLSLC%" --target-env=vulkan1.3 -O "%%~fF" -o "!OUT_SPV!"
                )
            ) else (
                "%GLSLANG%" --target-env vulkan1.3 -V "%%~fF" -o "!OUT_SPV!"
            )
            if errorlevel 1 (
                echo [ERROR] Failed to compile shader: "%%~fF"
                exit /b 7
            )
        )
    )
    echo [INFO] Compiled !SHADER_COUNT! shaders into "%SHADER_OUT%".
)

:: 4. Build Visual Studio solution with MSBuild
echo [INFO] Running MSBuild on SolarisCorsa.sln...
"%MSBUILD%" "%ROOT%\SolarisCorsa.sln" /m /nologo /v:minimal /p:Configuration=%CONFIG% /p:Platform=x64 /p:VulkanSdkDir="%VULKAN_SDK%"
if errorlevel 1 (
    echo [ERROR] MSBuild failed for configuration %CONFIG% x64.
    exit /b 8
)

echo ========================================================================
echo  BUILD SUCCEEDED [%CONFIG% ^| x64]
echo  Executable: "%ROOT%\bin\x64\%CONFIG%\SolarisCorsa.exe"
echo ========================================================================
exit /b 0
