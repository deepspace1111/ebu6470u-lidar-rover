param(
    [ValidateSet('Hardware_F446RE','LogicTests')]
    [string]$Target = 'Hardware_F446RE',
    [switch]$All,
    [string]$Keil = 'C:\Keil_v5\UV4\UV4.exe'
)
$ErrorActionPreference = 'Stop'
$projectRoot = Split-Path -Parent $PSScriptRoot
$projectPath = Join-Path $projectRoot 'MDK-ARM\Block2_F446RE.uvprojx'
if ($env:KEIL_UV4) { $Keil = $env:KEIL_UV4 }
if (!(Test-Path -LiteralPath $Keil)) { throw 'Set -Keil or KEIL_UV4 to your UV4.exe path.' }
$logDirectory = Join-Path $projectRoot 'MDK-ARM\Logs'
New-Item -ItemType Directory -Force -Path $logDirectory | Out-Null
$targetsToBuild = if ($All) { @('Hardware_F446RE','LogicTests') } else { @($Target) }
foreach ($buildTarget in $targetsToBuild) {
    $logPath = Join-Path $logDirectory ($buildTarget + '.log')
    $process = Start-Process -FilePath $Keil -ArgumentList @(
        '-r', ('"' + $projectPath + '"'), '-t', $buildTarget, '-o', ('"' + $logPath + '"')
    ) -WindowStyle Hidden -Wait -PassThru
    Get-Content -LiteralPath $logPath
    if ($process.ExitCode -ne 0) { throw ('Build failed: ' + $buildTarget) }
    $text = Get-Content -LiteralPath $logPath -Raw
    if ($text -notmatch '0 Error\(s\), 0 Warning\(s\)') { throw ('Inspect diagnostics: ' + $logPath) }
}
