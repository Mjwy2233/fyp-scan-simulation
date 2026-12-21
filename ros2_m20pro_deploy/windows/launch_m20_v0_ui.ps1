<#
.SYNOPSIS
  一键双击启动山猫 M20 Pro 原厂模式控制台 v0（建图 + 选航点实机导航，直连 NOS :8091）

.DESCRIPTION
  可通过环境变量覆盖默认连接参数：
    M20_NOS_HOST   (默认 10.21.31.106，原厂定位/建图/规划所在主机 NOS)
    M20_JUMP_HOST  (默认 192.168.110.84，实验区 Wi-Fi 下 AOS 跳板地址)
    M20_SSH_USER   (默认 user)
    M20_SSH_PASS   (默认山猫出厂密码 ')
#>
param(
  [string]$NosHost = $(if ($env:M20_NOS_HOST) { $env:M20_NOS_HOST } else { "10.21.31.106" }),
  [string]$JumpHost = $(if ($env:M20_JUMP_HOST) { $env:M20_JUMP_HOST } else { "192.168.110.84" }),
  [string]$User = $(if ($env:M20_SSH_USER) { $env:M20_SSH_USER } else { "user" }),
  [string]$Password = $(if ($env:M20_SSH_PASS) { $env:M20_SSH_PASS } else { "'" }),
  [switch]$Direct
)

$ErrorActionPreference = "SilentlyContinue"
$askpass = Join-Path $env:TEMP "m20_ssh_askpass.cmd"
Set-Content -Path $askpass -Value "@echo $Password" -Encoding Ascii
$env:SSH_ASKPASS = $askpass
$env:SSH_ASKPASS_REQUIRE = "force"
$env:DISPLAY = "1"

Write-Host "========================================================" -ForegroundColor Cyan
Write-Host "  山猫 M20 Pro 原厂控制台 v0 (Factory Mode) 启动器" -ForegroundColor Cyan
Write-Host "========================================================" -ForegroundColor Cyan

# 自动检测走有线直连 (10.21.31.106) 还是 Wi-Fi 跳板 (AOS)
$useDirect = $false
if ($Direct -or (Test-Connection -ComputerName $NosHost -Count 1 -Quiet)) {
  $useDirect = $true
  Write-Host "[1/3] 检测到直连链路 -> NOS ($NosHost)" -ForegroundColor Green
} elseif ($JumpHost -and (Test-Connection -ComputerName $JumpHost -Count 1 -Quiet)) {
  $useDirect = $false
  Write-Host "[1/3] 检测到 Wi-Fi 链路 -> 经 AOS ($JumpHost) 跳板连 NOS ($NosHost)" -ForegroundColor Green
} else {
  Write-Host "[ERROR] 未检测到机器狗 ($NosHost 或 $JumpHost)，请检查 Wi-Fi 或网线连接！" -ForegroundColor Red
  Read-Host "按回车退出"
  exit 1
}

$sshBase = @("-o", "StrictHostKeyChecking=accept-new", "-o", "ServerAliveInterval=15", "-o", "ServerAliveCountMax=4")
if (-not $useDirect) {
  $sshBase += @("-J", "$User@$JumpHost")
}

Write-Host "[2/3] 检查并确保 NOS 原厂控制台服务 (:8091) 运行中..." -ForegroundColor Yellow
$ensureSh = @'
set -e
V0_PY="/home/user/m20_v0/m20_v0_factory_console.py"
mkdir -p /home/user/m20_v0/logs
if ! curl -sf http://127.0.0.1:8091/api/v0/ping >/dev/null 2>&1; then
  nohup bash -lc "source /opt/ros/foxy/setup.bash 2>/dev/null || true; exec python3 '$V0_PY'" </dev/null >/home/user/m20_v0/logs/v0_8091.log 2>&1 &
  for i in 1 2 3 4 5 6; do
    sleep 1
    if curl -sf http://127.0.0.1:8091/api/v0/ping >/dev/null 2>&1; then
      break
    fi
  done
fi
if curl -sf http://127.0.0.1:8091/api/v0/ping >/dev/null 2>&1; then
  echo V0_OK
else
  echo "V0_FAIL: $(tail -n 12 /home/user/m20_v0/logs/v0_8091.log 2>/dev/null)"
fi
'@
$b64 = [Convert]::ToBase64String([Text.Encoding]::UTF8.GetBytes(($ensureSh -replace "`r`n", "`n")))
$res = & ssh @sshBase "$User@$NosHost" "echo $b64 | base64 -d | bash"
if ($res -notmatch "V0_OK") {
  Write-Host "[ERROR] 连接 NOS 或启动 :8091 失败：$res" -ForegroundColor Red
  Read-Host "按回车退出"
  exit 1
}

if ($useDirect) {
  $url = "http://$NosHost:8091"
  Write-Host "[3/3] 直连模式，正在打开浏览器: $url" -ForegroundColor Green
  Start-Process $url
  Write-Host "[OK] 已打开原厂控制台 v0 网页！本窗口可关闭。" -ForegroundColor Green
  Start-Sleep -Seconds 3
} else {
  $url = "http://127.0.0.1:8091"
  Write-Host "[3/3] 建立本地端口映射 (:8091 原厂控制台 v0) 并打开浏览器: $url" -ForegroundColor Green
  Write-Host "      请保持本窗口开启（关闭窗口会断开 Wi-Fi 网页映射，但不影响狗上正在跑的任务）" -ForegroundColor Yellow
  Start-Job -ScriptBlock {
    param($u)
    Start-Sleep -Seconds 2
    Start-Process $u
  } -ArgumentList $url | Out-Null
  & ssh @sshBase -N -L "8091:127.0.0.1:8091" "$User@$NosHost"
}
