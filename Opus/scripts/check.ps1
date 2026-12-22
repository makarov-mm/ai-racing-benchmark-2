# Full verification in one run: build, headless tests, self-test in a window, track captures, benchmark. Called from scripts\check.bat.
# The argument lists the steps separated by commas; they always run in the order given below.
param([string]$Order = '')

[Console]::OutputEncoding = New-Object System.Text.UTF8Encoding $false
$root = Split-Path -Parent $PSScriptRoot
$summary = Join-Path $root 'build\logs\check.txt'
New-Item -ItemType Directory -Force (Split-Path -Parent $summary) | Out-Null
if (-not $Order) { $Order = 'rebuild,debug,path,tests,selftest,racetest,rastertest,debugtest,debugrace,modes,noshaders,tour,captures,benchmark,raster,raytraced' }
$steps = $Order -split '[,; ]+'
Set-Content -Path $summary -Encoding UTF8 -Value "Verification $(Get-Date -Format 'yyyy-MM-dd HH:mm:ss')"
# Measurement conditions: processor, memory, system, power.
$cpu = (Get-CimInstance Win32_Processor | Select-Object -First 1).Name.Trim()
$memory = [math]::Round((Get-CimInstance Win32_ComputerSystem).TotalPhysicalMemory / 1GB)
$system = Get-CimInstance Win32_OperatingSystem
$battery = Get-CimInstance Win32_Battery -ErrorAction SilentlyContinue | Select-Object -First 1
$power = if ($battery -and $battery.BatteryStatus -eq 1) { 'battery' } else { 'mains' }
Add-Content -Path $summary -Encoding UTF8 -Value "Computer: $cpu, RAM $memory GB, $($system.Caption) $($system.Version), power: $power"

$failed = @()
function Invoke-Step([string]$name, [scriptblock]$action) {
    if ($steps -notcontains $name) { return }
    Write-Host "=== $name" -ForegroundColor Cyan
    $watch = [Diagnostics.Stopwatch]::StartNew()
    $code = & $action
    Add-Content -Path $summary -Encoding UTF8 -Value ('{0}: exit code {1}, {2:N1} s' -f $name, $code, $watch.Elapsed.TotalSeconds)
    if ($code -eq 0) { return }
    Write-Host "[ERROR] Step $name ended with exit code $code. Summary: $summary" -ForegroundColor Red
    if ($name -in 'build', 'rebuild', 'debug') { exit $code }  # there is nothing to check without a fresh build
    $script:failed += $name
}
function Get-GamePath([string]$configuration) { Join-Path $root "bin\x64\$configuration\Kromka.exe" }
function Start-Game([string]$arguments, [string]$configuration = 'Release', [int]$minutes = 4) {
    $exe = Get-GamePath $configuration
    $process = Start-Process -FilePath $exe -ArgumentList $arguments -WorkingDirectory (Split-Path -Parent $exe) -PassThru
    $null = $process.Handle  # otherwise the exit code is unavailable after completion
    if (-not $process.WaitForExit($minutes * 60000)) {
        Write-Host "The game did not finish within $minutes min and was stopped." -ForegroundColor Red
        $process.Kill()
        return 3
    }
    $process.ExitCode
}
function Start-Script([string]$name, [string[]]$arguments) {
    & powershell -NoLogo -NoProfile -ExecutionPolicy Bypass -File (Join-Path $PSScriptRoot $name) @arguments | Out-Host
    $LASTEXITCODE
}

# Builds a copy of the project in a folder with spaces: scripts and projects must not depend on their location or the current directory.
function Test-SpacedPath {
    $copy = Join-Path ([IO.Path]::GetTempPath()) 'Kromka check path'
    if (Test-Path -LiteralPath $copy) { Remove-Item -LiteralPath $copy -Recurse -Force }
    & robocopy $root $copy /E /XD "$root\bin" "$root\build" "$root\.vs" /NFL /NDL /NJH /NJS /NP | Out-Null
    if ($LASTEXITCODE -ge 8) { return $LASTEXITCODE }
    $env:KROMKA_NOPAUSE = '1'  # batch files must not wait for a key press
    & (Join-Path $copy 'build.bat') Release | Out-Host
    $code = $LASTEXITCODE
    if ($code -eq 0) {
        & (Join-Path $copy 'tests.bat') | Out-Host
        $code = $LASTEXITCODE
    }
    Remove-Item -LiteralPath $copy -Recurse -Force
    $code
}

# Every capability that can be missing: the game must start, name the reason and end without errors.
function Test-Modes {
    $folder = Join-Path (Split-Path -Parent (Get-GamePath 'Release')) 'graphics'
    if (Test-Path -LiteralPath $folder) { Remove-Item -LiteralPath $folder -Recurse -Force }
    $worst = Start-Game '--check-graphics --rt auto'
    foreach ($mode in 'on', 'off') { $worst = [math]::Max($worst, (Start-Game "--check-graphics --rt $mode")) }
    foreach ($defect in 'extensions', 'ray-query', 'deferred-host', 'features', 'device-address', 'limits', 'procedures', 'memory', 'shaders', 'build', 'device-lost') {
        $worst = [math]::Max($worst, (Start-Game "--check-graphics --rt on --simulate-missing $defect"))
    }
    Get-Content (Join-Path $folder 'modes.txt') | Add-Content -Path $summary -Encoding UTF8
    $worst
}

# A copy of the finished game without the ray tracing shaders: the raster mode must not miss them, --rt on must fall back.
function Test-WithoutShaders {
    $copy = Join-Path $root 'build\noshaders'
    if (Test-Path -LiteralPath $copy) { Remove-Item -LiteralPath $copy -Recurse -Force }
    New-Item -ItemType Directory -Force (Join-Path $copy 'shaders') | Out-Null
    $source = Split-Path -Parent (Get-GamePath 'Release')
    Copy-Item (Join-Path $source 'Kromka.exe') $copy
    Copy-Item (Join-Path $source 'shaders\*.spv') (Join-Path $copy 'shaders') -Exclude 'trace_*'
    $worst = 0
    foreach ($mode in 'off', 'on') {
        $process = Start-Process -FilePath (Join-Path $copy 'Kromka.exe') -ArgumentList "--check-graphics --rt $mode" -WorkingDirectory $copy -PassThru
        $null = $process.Handle
        if (-not $process.WaitForExit(240000)) { $process.Kill(); return 3 }
        $worst = [math]::Max($worst, $process.ExitCode)
    }
    Add-Content -Path $summary -Encoding UTF8 -Value 'Without trace_*.spv:'
    Get-Content (Join-Path $copy 'graphics\modes.txt') | Add-Content -Path $summary -Encoding UTF8
    Remove-Item -LiteralPath $copy -Recurse -Force
    $worst
}

# An instance of this very build left over from an interrupted check keeps the EXE open.
$own = (Get-GamePath 'Release'), (Get-GamePath 'Debug')
Get-Process -Name Kromka -ErrorAction SilentlyContinue | Where-Object { $own -contains $_.Path } | Stop-Process

Invoke-Step 'build' { Start-Script 'build.ps1' @('Release') }
Invoke-Step 'rebuild' { Start-Script 'build.ps1' @('Release', 'clean') }
Invoke-Step 'debug' { Start-Script 'build.ps1' @('Debug', 'clean') }
Invoke-Step 'path' { Test-SpacedPath }
Invoke-Step 'tests' { Start-Script 'tests.ps1' @() }
Invoke-Step 'selftest' { Start-Game '--selftest' }
Invoke-Step 'racetest' { Start-Game '--selftest --race' }
Invoke-Step 'rastertest' { Start-Game '--selftest --race --rt off' }
Invoke-Step 'debugtest' { Start-Game '--selftest --validation' 'Debug' 10 }
Invoke-Step 'debugrace' { Start-Game '--selftest --race --validation' 'Debug' 10 }
Invoke-Step 'modes' { Test-Modes }
Invoke-Step 'noshaders' { Test-WithoutShaders }
Invoke-Step 'tour' { Start-Game '--tour' }
Invoke-Step 'captures' { [math]::Max((Start-Game '--captures --race --rt off --seed 42' 'Release' 8), (Start-Game '--captures --race --rt on --seed 42' 'Release' 8)) }
Invoke-Step 'benchmark' { Start-Game '--benchmark' }
Invoke-Step 'raster' { Start-Game '--benchmark --race --rt off --seed 42' }
Invoke-Step 'raytraced' { Start-Game '--benchmark --race --rt on --seed 42' }
if ($failed) {
    Write-Host "Not passed: $($failed -join ', '). Summary: $summary" -ForegroundColor Red
    exit 1
}
Write-Host "Done. Summary: $summary" -ForegroundColor Green
exit 0
