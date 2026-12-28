# Builds tests\build\legacy_reference.cpp from the UNMODIFIED copy of the original
# source (..\..\..\MCA_MotionInterface_v1.9_copy.cpp). The only change: the four
# SCANeR API #include lines are replaced by one include of scaner_stub.h.
param([string]$Out = "$PSScriptRoot\..\build\legacy_reference.cpp")

$src = Join-Path $PSScriptRoot "..\..\..\MCA_MotionInterface_v1.9_copy.cpp"
$lines = Get-Content -LiteralPath $src
$done = $false
$result = foreach ($l in $lines) {
    if ($l -match '^\s*#include\s+"scaner[a-z]*api/' -or $l -match '(?i)^\s*#include\s+"scanerapi/') {
        if (-not $done) { '#include "scaner_stub.h"'; $done = $true }
        continue
    }
    $l
}
if (-not $done) { throw "no SCANeR include found - is this the right file?" }
New-Item -ItemType Directory -Force (Split-Path $Out) | Out-Null
Set-Content -LiteralPath $Out -Value $result -Encoding UTF8
Write-Host "wrote $Out ($($lines.Count) -> $($result.Count) lines)"
