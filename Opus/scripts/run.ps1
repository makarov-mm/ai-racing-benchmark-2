# Launches the finished game. Called from run.bat, arguments are passed on to the EXE (for example --benchmark).
[Console]::OutputEncoding = New-Object System.Text.UTF8Encoding $false
$exe = Join-Path (Split-Path -Parent $PSScriptRoot) 'bin\x64\Release\Kromka.exe'
if (-not (Test-Path $exe)) {
    Write-Host "[ERROR] The game is not built: $exe is missing" -ForegroundColor Red
    Write-Host '        Run build.bat Release first'
    exit 1
}
$start = @{ FilePath = $exe; WorkingDirectory = (Split-Path -Parent $exe); Wait = $true; PassThru = $true }
if ($args.Count -gt 0) { $start.ArgumentList = $args }
$process = Start-Process @start
exit $process.ExitCode
