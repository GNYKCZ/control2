param([string]$Uv4 = 'D:\Keil_v5\UV4\UV4.exe')
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path (Join-Path $PSScriptRoot '..')).Path
$project = Join-Path $root 'firmware\stm32f103\MDK-ARM\control2.uvprojx'
$output = Join-Path $root 'build\keil'
$null = New-Item -Path $output -ItemType Directory -Force
$targets = [ordered]@{
    encoder = 'Control2 Encoder SMO'
    sensorless = 'Control2 Sensorless'
    witness = 'Control2 Sensorless Witness'
    baseline = 'Control2 Current Baseline'
}
foreach ($mode in $targets.Keys) {
    $target = $targets[$mode]
    $log = Join-Path $output "$mode.log"
    $arguments = @('-r', ('"{0}"' -f $project), '-t', ('"{0}"' -f $target), '-o', ('"{0}"' -f $log))
    $process = Start-Process -FilePath $Uv4 -ArgumentList $arguments -WindowStyle Hidden -Wait -PassThru
    if ($process.ExitCode -gt 1 -or -not (Select-String -LiteralPath $log -Pattern ' - 0 Error\(s\),' -Quiet)) {
        Get-Content -LiteralPath $log
        throw "Rebuild failed for $target"
    }
    Write-Output $target
    Get-Content -LiteralPath $log -Tail 4
}
