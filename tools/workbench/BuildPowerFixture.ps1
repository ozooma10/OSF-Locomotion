#requires -Version 7.2
[CmdletBinding()]
param([string]$HarnessRoot = (Join-Path $PSScriptRoot '..\..\..\OSF Test Harness'))

$ErrorActionPreference = 'Stop'
$root = [IO.Path]::GetFullPath((Join-Path $PSScriptRoot '../..'))
$config = Import-PowerShellDataFile (Join-Path $HarnessRoot 'config.psd1')
$local = Join-Path $HarnessRoot 'config.local.psd1'
if (Test-Path -LiteralPath $local) {
    $override = Import-PowerShellDataFile $local
    if ($override.Game) { $config.Game = $override.Game }
}
$imports = (Resolve-Path (Join-Path $root '../PapyrusSource')).Path
$output = Join-Path $root 'build/power-probe'
[IO.Directory]::CreateDirectory($output) | Out-Null
& (Join-Path $config.Game 'Tools/Papyrus Compiler/PapyrusCompiler.exe') 'OSFPowerFixture.psc' "-i=$PSScriptRoot;$imports" "-o=$output" "-f=$imports\Starfield_Papyrus_Flags.flg"
if ($LASTEXITCODE -ne 0) { throw '[blocked] Power fixture compilation failed.' }
