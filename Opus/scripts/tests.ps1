# Automated physics and rules checks without a window or a graphics card. Called from tests.bat.
param([string]$Configuration = 'Release')

[Console]::OutputEncoding = New-Object System.Text.UTF8Encoding $false
$root = Split-Path -Parent $PSScriptRoot
$exe = Join-Path $root "build\tests\x64\$Configuration\KromkaTests.exe"
if (-not (Test-Path $exe)) {
    Write-Host "The tests are not built yet, starting the $Configuration build..."
    & (Join-Path $PSScriptRoot 'build.ps1') $Configuration
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
}
$logs = Join-Path $root 'build\logs'
New-Item -ItemType Directory -Force $logs | Out-Null
& $exe (Join-Path $logs 'tests.log')
$code = $LASTEXITCODE
Write-Host ''
if ($code -eq 0) { Write-Host 'All checks passed.' -ForegroundColor Green } else { Write-Host "[FAILED] Exit code $code" -ForegroundColor Red }
exit $code
