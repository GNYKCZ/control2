[CmdletBinding()]
param(
    [Parameter(Mandatory)][ValidatePattern('^COM[0-9]+$')][string]$Port,
    [ValidateRange(1,3600)][int]$Seconds = 45,
    [string]$OutputRoot = (Join-Path $PSScriptRoot '..\build\board')
)
$ErrorActionPreference = 'Stop'
$serial = [System.IO.Ports.SerialPort]::new($Port, 115200, 'None', 8, 'One')
$serial.Handshake = 'None'
$serial.DtrEnable = $false
$serial.RtsEnable = $false
$serial.ReadTimeout = 100
$serial.ReadBufferSize = 65536
$stream = $null
try {
    $serial.Open()
    $root = [IO.Path]::GetFullPath($OutputRoot)
    $name = (Get-Date -Format 'yyyyMMdd-HHmmss-fff') + '_' + $Port
    $folder = [IO.Directory]::CreateDirectory((Join-Path $root $name)).FullName
    $capture = Join-Path $folder 'serial.log'
    $stream = [IO.File]::Open($capture, 'CreateNew', 'Write', 'Read')
    Write-Host "CAPTURE READY $Port 115200 8N1. Recording for $Seconds seconds."
    Write-Host "LOG=$capture"
    $buffer = [byte[]]::new(4096)
    $pending = ''
    $clock = [Diagnostics.Stopwatch]::StartNew()
    while ($clock.Elapsed.TotalSeconds -lt $Seconds) {
        try { $count = $serial.Read($buffer, 0, $buffer.Length) }
        catch [TimeoutException] { continue }
        $stream.Write($buffer, 0, $count)
        $stream.Flush()
        $pending += [Text.Encoding]::ASCII.GetString($buffer, 0, $count)
        while (($end = $pending.IndexOf("`n")) -ge 0) {
            $line = $pending.Substring(0, $end).TrimEnd([char]13)
            $pending = $pending.Substring($end + 1)
            if ($line.StartsWith('FW1,') -or $line.StartsWith('P1F1,')) {
                Write-Host $line
            }
        }
        if ($pending.Length -gt 8192) { $pending = '' }
    }
    Write-Host "SAVED $($stream.Length) bytes to $capture"
}
finally {
    if ($null -ne $stream) { $stream.Dispose() }
    $serial.Dispose()
}
