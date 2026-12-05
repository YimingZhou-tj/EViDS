param(
    [string]$Config = 'full_cosim_config.json',
    [string]$Python = 'python',
    [double]$Duration,
    [switch]$PublishResults
)

$ErrorActionPreference = 'Stop'
Push-Location -LiteralPath $PSScriptRoot
try {
    & $Python verify_environment.py --config $Config --check-server
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

    $runArgs = @('--config', $Config)
    if ($PSBoundParameters.ContainsKey('Duration')) {
        $runArgs += @('--duration', $Duration.ToString([Globalization.CultureInfo]::InvariantCulture))
    }
    if ($PublishResults) { $runArgs += '--publish-results' }

    & $Python run_carla_carsim.py @runArgs
    exit $LASTEXITCODE
}
finally {
    Pop-Location
}
