# Builds the game, shaders and tests. Called from build.bat.
param(
    [string]$Configuration = 'Release',
    [string]$Mode = ''
)

[Console]::OutputEncoding = New-Object System.Text.UTF8Encoding $false
$root = Split-Path -Parent $PSScriptRoot

function Stop-Build([string]$reason, [int]$code = 1) {
    Write-Host ''
    Write-Host "[ERROR] $reason" -ForegroundColor Red
    exit $code
}

$known = @('Release', 'Debug') | Where-Object { $_ -ieq $Configuration }
if (-not $known) { Stop-Build "Unknown configuration '$Configuration'. Use: build.bat Release or build.bat Debug" 2 }
$Configuration = $known

# --- Visual Studio 2026 with the C++ x64 tools
$vswhere = Join-Path ${env:ProgramFiles(x86)} 'Microsoft Visual Studio\Installer\vswhere.exe'
if (-not (Test-Path $vswhere)) {
    Stop-Build "The Visual Studio installer was not found: $vswhere. Visual Studio 2026 with the 'Desktop development with C++' workload is required."
}
$query = @('-latest', '-products', '*', '-version', '[18.0,19.0)', '-requires', 'Microsoft.VisualStudio.Component.VC.Tools.x86.x64', '-property', 'installationPath')
$studio = & $vswhere @query | Select-Object -First 1
if (-not $studio) { $studio = & $vswhere -prerelease @query | Select-Object -First 1 }
if (-not $studio) { Stop-Build 'Visual Studio 2026 (version 18) with the MSVC x64 tools was not found.' }

$msbuild = @('amd64\MSBuild.exe', 'MSBuild.exe') | ForEach-Object { Join-Path $studio "MSBuild\Current\Bin\$_" } | Where-Object { Test-Path $_ } | Select-Object -First 1
if (-not $msbuild) { Stop-Build "MSBuild.exe was not found in $studio" }
$versionFile = Join-Path $studio 'VC\Auxiliary\Build\Microsoft.VCToolsVersion.default.txt'
$msvc = if (Test-Path $versionFile) { (Get-Content $versionFile -TotalCount 1).Trim() } else { 'unknown' }

# --- Vulkan SDK: environment variable first, then the usual install locations
function Test-Sdk([string]$path) {
    $path -and (Test-Path (Join-Path $path 'Include\vulkan\vulkan.h')) -and (Test-Path (Join-Path $path 'Lib\vulkan-1.lib'))
}
$sdk = $env:VULKAN_SDK
if (-not (Test-Sdk $sdk)) {
    $sdk = @("$env:SystemDrive\VulkanSDK", "$env:USERPROFILE\VulkanSDK") | Where-Object { Test-Path $_ } |
        ForEach-Object { Get-ChildItem $_ -Directory } | Where-Object { Test-Sdk $_.FullName } |
        Sort-Object { try { [version]$_.Name } catch { [version]'0.0' } } -Descending | Select-Object -First 1 -ExpandProperty FullName
}
if (-not $sdk) { Stop-Build 'The Vulkan SDK was not found. Install it or set the VULKAN_SDK environment variable.' }
if (-not (Test-Path "$sdk\Bin\glslc.exe") -and -not (Test-Path "$sdk\Bin\glslangValidator.exe")) {
    Stop-Build "The Vulkan SDK contains neither glslc.exe nor glslangValidator.exe: $sdk\Bin"
}
$env:VULKAN_SDK = $sdk

$target = if ($Mode -ieq 'clean') { 'Rebuild' } else { 'Build' }
Write-Host "Visual Studio : $studio"
Write-Host "MSVC          : $msvc"
Write-Host "Vulkan SDK    : $sdk"
Write-Host "Configuration : $Configuration x64, target $target"
Write-Host ''

$logs = Join-Path $root 'build\logs'
New-Item -ItemType Directory -Force $logs | Out-Null
$log = Join-Path $logs "build_$Configuration.log"
Set-Content -Path (Join-Path $logs 'toolchain.txt') -Encoding UTF8 -Value @("Visual Studio: $studio", "MSVC: $msvc", "Vulkan SDK: $sdk")

$exe = Join-Path $root "bin\x64\$Configuration\Kromka.exe"
if (Get-Process -Name Kromka -ErrorAction SilentlyContinue | Where-Object { $_.Path -eq $exe }) {
    Stop-Build "The game is running and keeps the file open: $exe. Close it and build again."
}

if ($Mode -ieq 'clean') {
    # Clean folder: only directories created by the build of this configuration are removed.
    foreach ($folder in "bin\x64\$Configuration", "build\obj\x64\$Configuration", "build\lib\x64\$Configuration", "build\tests\x64\$Configuration") {
        $path = Join-Path $root $folder
        if (Test-Path -LiteralPath $path) { Remove-Item -LiteralPath $path -Recurse -Force -ErrorAction SilentlyContinue }
        if (Test-Path -LiteralPath $path) { Stop-Build "Could not clean $path. A file may be open in another program." }
    }
}

$watch = [Diagnostics.Stopwatch]::StartNew()
& $msbuild (Join-Path $root 'Kromka.sln') -m -nologo "-t:$target" "-p:Configuration=$Configuration" -p:Platform=x64 -v:minimal -fl "-flp:logfile=$log;verbosity=normal;encoding=UTF-8"
if ($LASTEXITCODE -ne 0) {
    $first = Select-String -Path $log -Pattern ': (fatal )?error ' | Select-Object -First 5 -ExpandProperty Line
    if ($first) {
        Write-Host ''
        Write-Host 'First errors:'
        $first | ForEach-Object { Write-Host "  $($_.Trim())" }
    }
    Stop-Build "The $Configuration build failed. Full log: $log"
}
if (-not (Test-Path $exe)) { Stop-Build "MSBuild finished without errors, but the file is missing: $exe" }
Write-Host ''
Write-Host ("Done in {0:N0} s: {1}" -f $watch.Elapsed.TotalSeconds, $exe) -ForegroundColor Green
exit 0
