param(
  [Parameter(Mandatory = $true)]
  [string]$RepoUrl,

  [string]$Branch = "master"
)

$ErrorActionPreference = "Stop"

$repoRoot = Split-Path -Parent $PSScriptRoot
$gitExe = "C:\Program Files\Git\cmd\git.exe"

if (-not (Test-Path $gitExe)) {
  throw "Git 未安装在预期位置: $gitExe"
}

& $gitExe -C $repoRoot remote remove origin 2>$null
& $gitExe -C $repoRoot remote add origin $RepoUrl
& $gitExe -C $repoRoot branch -M $Branch

Write-Host "已配置远程仓库: $RepoUrl"
Write-Host "当前分支: $Branch"
