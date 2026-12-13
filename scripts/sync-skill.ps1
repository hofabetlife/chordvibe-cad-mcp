<#
.SYNOPSIS
    Synchronizes the repository SKILL.md to the local Antigravity/Gemini user skills directory.
#>
[CmdletBinding()]
param()

$ErrorActionPreference = 'Stop'

$RepoRoot = Split-Path -Parent $PSScriptRoot
$SourceSkill = Join-Path $RepoRoot 'SKILL.md'
$TargetDir = Join-Path $env:USERPROFILE '.gemini\config\skills\mcp-cad'
$TargetSkill = Join-Path $TargetDir 'SKILL.md'

if (-not (Test-Path -LiteralPath $SourceSkill)) {
    Write-Error "Source skill file not found: $SourceSkill"
    exit 1
}

if (-not (Test-Path -LiteralPath $TargetDir)) {
    New-Item -ItemType Directory -Force -Path $TargetDir | Out-Null
}

Copy-Item -LiteralPath $SourceSkill -Destination $TargetSkill -Force

$TargetInfo = Get-Item -LiteralPath $TargetSkill
Write-Output ("Synced SKILL.md ({0} bytes): {1} -> {2}" -f $TargetInfo.Length, $SourceSkill, $TargetSkill)
Write-Output "Status: SUCCESS"
