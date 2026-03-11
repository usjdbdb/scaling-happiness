param(
  [string]$Message = "update",

  [string]$Branch = "master"
)

$ErrorActionPreference = "Stop"

$repoRoot = Split-Path -Parent $PSScriptRoot
$gitExe = "C:\Program Files\Git\cmd\git.exe"

if (-not (Test-Path $gitExe)) {
  throw "Git 未安装在预期位置: $gitExe"
}

$remoteUrl = & $gitExe -C $repoRoot remote get-url origin 2>$null
if (-not $remoteUrl) {
  throw "尚未配置 origin。请先执行 scripts/setup-github-remote.ps1 -RepoUrl <你的GitHub仓库地址>"
}

& $gitExe -C $repoRoot add -A

$status = & $gitExe -C $repoRoot status --porcelain
if ($status) {
  & $gitExe -C $repoRoot commit -m $Message
} else {
  Write-Host "没有新的文件变更，跳过 commit。"
}

& $gitExe -C $repoRoot push -u origin $Branch

Write-Host "已推送到: $remoteUrl"
