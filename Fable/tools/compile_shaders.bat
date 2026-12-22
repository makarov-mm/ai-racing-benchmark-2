@echo off
rem Compiles every GLSL shader of the game to SPIR-V with glslc from the Vulkan SDK
rem (plus the ray-query variants road_rt / car_rt / glass_rt).
rem Usage: compile_shaders.bat "<Vulkan SDK folder>" "<output folder>"
setlocal EnableExtensions EnableDelayedExpansion
set "SDK=%~1"
set "OUT=%~2"
set "SRC=%~dp0..\shaders"
if "%SDK%"=="" (
    echo [shaders] ERROR: the Vulkan SDK folder was not given ^(set VULKAN_SDK or use build.bat^).
    exit /b 2
)
if "%OUT%"=="" (
    echo [shaders] ERROR: the output folder was not given.
    exit /b 2
)
set "GLSLC=%SDK%\Bin\glslc.exe"
if not exist "%GLSLC%" (
    echo [shaders] ERROR: glslc.exe not found: "%GLSLC%"
    exit /b 3
)
if not exist "%SRC%\common.glsl" (
    echo [shaders] ERROR: shader sources not found in "%SRC%"
    exit /b 3
)
if not exist "%OUT%" mkdir "%OUT%"
if not exist "%OUT%" (
    echo [shaders] ERROR: cannot create the output folder "%OUT%"
    exit /b 3
)
set COUNT=0
for %%f in ("%SRC%\*.vert" "%SRC%\*.frag") do (
    "%GLSLC%" -O -I "%SRC%" "%%~ff" -o "%OUT%\%%~nxf.spv"
    if errorlevel 1 (
        echo [shaders] ERROR: glslc failed on %%~nxf
        exit /b 4
    )
    set /a COUNT+=1
)
rem Ray-query variants of the three shaders that show mirror reflections (used only when
rem hardware ray tracing is active; the raster path never loads these files).
set RTCOUNT=0
for %%n in (road car glass) do (
    "%GLSLC%" -O -I "%SRC%" -DRT --target-env=vulkan1.3 "%SRC%\%%n.frag" -o "%OUT%\%%n_rt.frag.spv"
    if errorlevel 1 (
        echo [shaders] ERROR: glslc failed on the ray-tracing variant of %%n.frag
        exit /b 4
    )
    set /a RTCOUNT+=1
)
echo [shaders] !COUNT! shaders and !RTCOUNT! ray-tracing variants compiled to "%OUT%"
exit /b 0
