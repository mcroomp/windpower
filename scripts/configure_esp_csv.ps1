param(
    [Parameter(Mandatory = $true)]
    [uri]$DeviceUrl,
    [ValidateRange(1, 65535)]
    [int]$HttpPort = 8999
)

$ErrorActionPreference = 'Stop'
$route = [Net.Sockets.Socket]::new(
    [Net.Sockets.AddressFamily]::InterNetwork,
    [Net.Sockets.SocketType]::Dgram,
    [Net.Sockets.ProtocolType]::Udp
)
try {
    $route.Connect($DeviceUrl.Host, $DeviceUrl.Port)
    $localAddress = $route.LocalEndPoint.Address.ToString()
}
finally {
    $route.Dispose()
}

$target = "http://${localAddress}:${HttpPort}/v1/csv"

function Test-FourInputs($config) {
    foreach ($name in @('A', 'B')) {
        $inputs = @($config.amplifiers.$name.inputs)
        if ($inputs.Count -ne 2 -or
                $inputs[0].channel -ne 'A' -or $inputs[0].gain -ne 64 -or
                $inputs[1].channel -ne 'B' -or $inputs[1].gain -ne 32) {
            return $false
        }
    }
    return $true
}

$configUrl = [uri]::new($DeviceUrl, '/api/config')
$config = Invoke-RestMethod -Uri $configUrl -TimeoutSec 15
$patch = @{}
if ($config.csv.destination -ne $target) {
    $patch.csv = @{ destination = $target }
}
else {
    Write-Host '[INFO] ESP CSV destination is already correct; preserving its current file and pending samples.'
}

if (-not (Test-FourInputs $config)) {
    $inputs = @(@{ channel = 'A'; gain = 64 }, @{ channel = 'B'; gain = 32 })
    $patch.amplifiers = @{ A = @{ inputs = $inputs }; B = @{ inputs = $inputs } }
}

if ($patch.Count -gt 0) {
    $body = $patch | ConvertTo-Json -Depth 6 -Compress
    Invoke-RestMethod -Uri $configUrl -Method Patch -ContentType 'application/json' `
        -Body $body -TimeoutSec 15 | Out-Null
}

$config = Invoke-RestMethod -Uri $configUrl -TimeoutSec 15
if ($config.csv.destination -ne $target) {
    throw "ESP CSV destination read-back did not match $target."
}
if (-not (Test-FourInputs $config)) {
    throw 'ESP four-input configuration read-back did not match.'
}

Write-Host "[INFO] Verified ESP CSV destination: $target"
Write-Host '[INFO] Verified ESP requested inputs: A1/B1 (gain 64), A2/B2 (gain 32).'
Write-Host '[INFO] Settings persist after LinkHub stops. File, settling, and sample interval are unchanged.'
