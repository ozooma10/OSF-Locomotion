#requires -Version 7.2
[CmdletBinding(DefaultParameterSetName='Genesis')]
param(
    [ValidateRange(1024, 65535)][int]$Port = 18761,
    [Parameter(ParameterSetName='Genesis')][string]$Meshes,
    [Parameter(ParameterSetName='Export')][string]$Slashes,
    [switch]$SkipBuild
)
$ErrorActionPreference = 'Stop'
$root = Split-Path $PSScriptRoot -Parent
$cache = Join-Path $root 'build\arena'
$source = @()
if ($Meshes) { $source = @('--meshes', (Resolve-Path -LiteralPath $Meshes).Path) }
if ($Slashes) { $source = @('--slashes', (Resolve-Path -LiteralPath $Slashes).Path) }
Push-Location -LiteralPath $root
try {
    if (!$SkipBuild) {
        if (!(Test-Path 'lib/commonlibsf/lib/commonlib-shared/xmake.lua')) {
            git submodule update --init --recursive lib/commonlibsf
            if ($LASTEXITCODE) { throw 'Unable to prepare CommonLibSF.' }
        }
        xmake f -y -m releasedbg
        if ($LASTEXITCODE) { throw 'Unable to configure the preview.' }
        xmake build osf-locomotion-preview
        if ($LASTEXITCODE) { throw 'Unable to build the preview.' }
    }
    if (!(Test-Path "$cache\packages\aiohttp")) {
        python -m pip install --disable-pip-version-check --target "$cache\packages" aiohttp==3.13.3
        if ($LASTEXITCODE) { throw 'Could not install the local arena server.' }
    }
    if (!(Test-Path "$cache\node_modules\three\build\three.module.js")) {
        npm.cmd install --prefix $cache --ignore-scripts --no-audit --no-fund three@0.180.0
        if ($LASTEXITCODE) { throw 'Could not install the local renderer.' }
    }
    python -B -u tools/arena/serve.py --port $Port @source
    if ($LASTEXITCODE) { throw 'The arena stopped. See the error above.' }
} finally {
    Pop-Location
}
