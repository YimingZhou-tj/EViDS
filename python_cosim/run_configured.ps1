param(
    [string]$Config = 'config.json',
    [string]$Python = 'python',
    [switch]$PublishResults
)

$ErrorActionPreference = 'Stop'
Push-Location -LiteralPath $PSScriptRoot
try {
    $runArgs = @('--config', $Config)
    if ($PublishResults) { $runArgs += '--publish-results' }

    & $Python run_cosim.py @runArgs
    exit $LASTEXITCODE
}
finally {
    Pop-Location
}
