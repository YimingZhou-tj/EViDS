param(
    [string]$Config = 'config.json',
    [string]$Python = 'python',
    [switch]$PublishResults
)

$ErrorActionPreference = 'Stop'
Push-Location -LiteralPath $PSScriptRoot
try {
    & $Python prepare_run.py --config $Config
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

    $configDirectory = Split-Path -Parent (Resolve-Path -LiteralPath $Config).Path
    $simfile = Join-Path $configDirectory 'runtime\baseline.sim'
    $output = Join-Path $configDirectory 'outputs\carsim_python_cosim.csv'
    $runArgs = @('--config', $Config, '--simfile', $simfile, '--output', $output)
    if ($PublishResults) { $runArgs += '--publish-results' }

    & $Python run_cosim.py @runArgs
    exit $LASTEXITCODE
}
finally {
    Pop-Location
}
