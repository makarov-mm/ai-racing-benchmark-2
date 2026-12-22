@echo off
setlocal
pushd "%~dp0" || exit /b 1
set "cfg=%~1"
if not defined cfg set "cfg=Release"
if /I not "%cfg%"=="Release" if /I not "%cfg%"=="Debug" (
 echo Usage: build.bat Release ^| Debug [Rebuild]
 exit /b 2
)
set "task=Build"
if /I "%~2"=="Rebuild" set "task=Rebuild"
set "vswhere=%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe"
if not exist "%vswhere%" (
 echo Visual Studio Installer vswhere.exe missing: "%vswhere%"
 exit /b 3
)
set "vsdir="
pushd "%ProgramFiles(x86)%\Microsoft Visual Studio\Installer"
for /f "usebackq delims=" %%v in (`vswhere.exe -latest -products * -version "[18.0,19.0)" -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 Microsoft.Component.MSBuild -property installationPath`) do set "vsdir=%%v"
popd
if not defined vsdir (
 echo VS 2026 with MSBuild and x64 C++ tools not found
 exit /b 4
)
if not exist "%VULKAN_SDK%\Bin\glslc.exe" for /d %%v in ("%SystemDrive%\VulkanSDK\*") do if exist "%%v\Bin\glslc.exe" set "VULKAN_SDK=%%v"
for %%f in (Bin\glslc.exe Include\vulkan\vulkan.h Lib\vulkan-1.lib) do if not exist "%VULKAN_SDK%\%%f" (
 echo Vulkan SDK file missing: "%VULKAN_SDK%\%%f"
 exit /b 5
)
echo VS: "%vsdir%"  Vulkan: "%VULKAN_SDK%"
"%vsdir%\MSBuild\Current\Bin\MSBuild.exe" Astra.slnx /nologo /m /v:minimal /t:%task% /p:Configuration=%cfg% /p:Platform=x64
set "rc=%errorlevel%"
popd
exit /b %rc%

