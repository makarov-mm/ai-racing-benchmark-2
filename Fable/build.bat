@echo off
rem Halcyon Ridge - builds shaders (GLSL -> SPIR-V) and C++ (MSBuild, x64) from a clean folder.
rem Usage: build.bat Release | build.bat Debug
setlocal EnableExtensions EnableDelayedExpansion
set "ROOT=%~dp0"
set "CFG=%~1"
if "%CFG%"=="" set "CFG=Release"
if /I "%CFG%"=="release" set "CFG=Release"
if /I "%CFG%"=="debug" set "CFG=Debug"
if not "%CFG%"=="Release" if not "%CFG%"=="Debug" (
    echo [build] ERROR: unknown configuration "%~1". Usage: build.bat Release ^| build.bat Debug
    exit /b 2
)
echo [build] Configuration: %CFG% x64

rem ---- Visual Studio / MSBuild --------------------------------------------------------------
set "VSWHERE_DIR=%ProgramFiles(x86)%\Microsoft Visual Studio\Installer"
if not exist "%VSWHERE_DIR%\vswhere.exe" (
    echo [build] ERROR: vswhere.exe not found in "%VSWHERE_DIR%"
    echo [build]        Install Visual Studio with the "Desktop development with C++" workload.
    exit /b 10
)
set "VSINSTALL="
set "VSNAME="
set "VSVER="
rem vswhere is started from its own folder: its path contains parentheses, which break FOR /F quoting
pushd "%VSWHERE_DIR%"
for /f "usebackq delims=" %%i in (`vswhere.exe -latest -prerelease -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath`) do set "VSINSTALL=%%i"
if not defined VSINSTALL for /f "usebackq delims=" %%i in (`vswhere.exe -latest -prerelease -products * -property installationPath`) do set "VSINSTALL=%%i"
for /f "usebackq delims=" %%i in (`vswhere.exe -latest -prerelease -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property catalog_productLineVersion`) do set "VSNAME=%%i"
for /f "usebackq delims=" %%i in (`vswhere.exe -latest -prerelease -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property catalog_productDisplayVersion`) do set "VSVER=%%i"
popd
if not defined VSINSTALL (
    echo [build] ERROR: no Visual Studio installation was found by vswhere.
    exit /b 11
)
if not exist "%VSINSTALL%\VC\Auxiliary\Build\vcvars64.bat" (
    echo [build] ERROR: Visual Studio at "%VSINSTALL%" has no C++ x64 build tools ^(install "Desktop development with C++"^).
    exit /b 11
)
set "MSBUILD=%VSINSTALL%\MSBuild\Current\Bin\amd64\MSBuild.exe"
if not exist "%MSBUILD%" set "MSBUILD=%VSINSTALL%\MSBuild\Current\Bin\MSBuild.exe"
if not exist "%MSBUILD%" (
    echo [build] ERROR: MSBuild.exe not found under "%VSINSTALL%\MSBuild\Current\Bin"
    exit /b 12
)
echo [build] Visual Studio %VSNAME% %VSVER%: "%VSINSTALL%"
set "VCTOOLS="
if exist "%VSINSTALL%\VC\Auxiliary\Build\Microsoft.VCToolsVersion.default.txt" set /p VCTOOLS=<"%VSINSTALL%\VC\Auxiliary\Build\Microsoft.VCToolsVersion.default.txt"
if defined VCTOOLS (
    echo [build] MSVC tool set: %VCTOOLS%
    if exist "%VSINSTALL%\VC\Tools\MSVC\%VCTOOLS%\bin\Hostx64\x64\cl.exe" (
        "%VSINSTALL%\VC\Tools\MSVC\%VCTOOLS%\bin\Hostx64\x64\cl.exe" 2>&1 | findstr /R "[0-9][0-9]\.[0-9][0-9]\.[0-9]"
    )
)

rem ---- Vulkan SDK ------------------------------------------------------------------------------
set "VKSDK="
if defined VULKAN_SDK if exist "%VULKAN_SDK%\Include\vulkan\vulkan.h" set "VKSDK=%VULKAN_SDK%"
if not defined VKSDK for /d %%d in ("C:\VulkanSDK\*") do if exist "%%~fd\Include\vulkan\vulkan.h" set "VKSDK=%%~fd"
if not defined VKSDK for /d %%d in ("%USERPROFILE%\VulkanSDK\*") do if exist "%%~fd\Include\vulkan\vulkan.h" set "VKSDK=%%~fd"
if not defined VKSDK (
    echo [build] ERROR: Vulkan SDK not found. Set VULKAN_SDK or install the SDK to C:\VulkanSDK.
    exit /b 20
)
if "%VKSDK:~-1%"=="\" set "VKSDK=%VKSDK:~0,-1%"
if not exist "%VKSDK%\Bin\glslc.exe" (
    echo [build] ERROR: glslc.exe is missing in the Vulkan SDK: "%VKSDK%\Bin\glslc.exe"
    exit /b 21
)
if not exist "%VKSDK%\Lib\vulkan-1.lib" (
    echo [build] ERROR: vulkan-1.lib is missing in the Vulkan SDK: "%VKSDK%\Lib\vulkan-1.lib"
    exit /b 22
)
echo [build] Vulkan SDK: "%VKSDK%"

rem ---- shaders ---------------------------------------------------------------------------------
call "%ROOT%tools\compile_shaders.bat" "%VKSDK%" "%ROOT%bin\x64\%CFG%\shaders"
if errorlevel 1 (
    echo [build] ERROR: shader compilation failed ^(see the message above^).
    exit /b 30
)

rem ---- C++ -------------------------------------------------------------------------------------
"%MSBUILD%" "%ROOT%HalcyonRidge.sln" /m /nologo /v:minimal /p:Configuration=%CFG% /p:Platform=x64 "/p:VulkanSdkDir=%VKSDK%" /p:HrSkipShaders=true
if errorlevel 1 (
    echo [build] ERROR: MSBuild reported errors ^(configuration %CFG%^|x64, see the compiler output above^).
    exit /b 40
)
if not exist "%ROOT%bin\x64\%CFG%\HalcyonRidge.exe" (
    echo [build] ERROR: the build finished but "%ROOT%bin\x64\%CFG%\HalcyonRidge.exe" does not exist.
    exit /b 41
)
if not exist "%ROOT%bin\x64\%CFG%\HalcyonRidgeTests.exe" (
    echo [build] ERROR: the build finished but "%ROOT%bin\x64\%CFG%\HalcyonRidgeTests.exe" does not exist.
    exit /b 42
)
echo [build] OK: "%ROOT%bin\x64\%CFG%\HalcyonRidge.exe"
exit /b 0
