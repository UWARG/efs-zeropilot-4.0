param([ValidateSet("l5", "h7")][string]$Board = "l5")
$ErrorActionPreference = 'Stop'
Push-Location (Join-Path $PSScriptRoot '../..')
try {
    $target = if ($Board -eq 'h7') { 'stm32h753iitx' } else { 'stm32l552xx' }
    $driverPath = "$target/boardfiles/drivers/gps"
    $output = Join-Path $env:TEMP "zp-gps-host-test-$Board.exe"
    & g++ '-std=c++17' '-include' 'tests/dronecan_gps_host/stubs/host_time.hpp' '-Itests/dronecan_gps_host/stubs' "-I$driverPath" '-Izeropilot4.0/include/driver_ifaces' '-Izeropilot4.0/include/zp_error' tests/dronecan_gps_host/test.cpp "$driverPath/dronecan_gps.cpp" -o $output
    if ($LASTEXITCODE -ne 0) { throw 'Host test compilation failed' }
    & $output
    if ($LASTEXITCODE -ne 0) { throw 'GPS behavior test failed' }
} finally { Pop-Location }
