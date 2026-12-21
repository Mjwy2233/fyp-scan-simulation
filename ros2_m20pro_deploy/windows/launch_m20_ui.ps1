<#
.SYNOPSIS
  一键双击启动山猫 M20 Pro 网页控制中心（自动选有线/Wi-Fi、免输密码、自动建隧道并弹浏览器）

.DESCRIPTION
  可通过环境变量覆盖默认连接参数：
    M20_GOS_HOST   (默认 10.21.31.104)
    M20_JUMP_HOST  (默认 192.168.110.84，实验区 Wi-Fi 下 AOS 地址)
    M20_SSH_USER   (默认 user)
    M20_SSH_PASS   (默认山猫出厂密码 ')
#>
param(
  [string]$GosHost = $(if ($env:M20_GOS_HOST) { $env:M20_GOS_HOST } else { "10.21.31.104" }),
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
Write-Host "  山猫 M20 Pro 一体化网页控制台 启动器" -ForegroundColor Cyan
Write-Host "========================================================" -ForegroundColor Cyan

# 自动检测走有线直连 (10.21.31.104) 还是 Wi-Fi 跳板 (AOS)
$useDirect = $false
if ($Direct -or (Test-Connection -ComputerName $GosHost -Count 1 -Quiet)) {
  $useDirect = $true
  Write-Host "[1/3] 检测到直连链路 -> GOS ($GosHost)" -ForegroundColor Green
} elseif ($JumpHost -and (Test-Connection -ComputerName $JumpHost -Count 1 -Quiet)) {
  $useDirect = $false
  Write-Host "[1/3] 检测到 Wi-Fi 链路 -> 经 AOS ($JumpHost) 跳板连 GOS ($GosHost)" -ForegroundColor Green
} else {
  Write-Host "[ERROR] 未检测到机器狗 ($GosHost 或 $JumpHost)，请检查 Wi-Fi 或网线连接！" -ForegroundColor Red
  Read-Host "按回车退出"
  exit 1
}

$sshBase = @("-o", "StrictHostKeyChecking=accept-new", "-o", "ServerAliveInterval=15", "-o", "ServerAliveCountMax=4")
if (-not $useDirect) {
  $sshBase += @("-J", "$User@$JumpHost")
}

# 确保 GOS 上的总控网页服务 (:8090) 正在运行（优先使用仓库内脚本，兼容旧路径）
Write-Host "[2/3] 检查并确保机载控制中心 (:8090) 运行中..." -ForegroundColor Yellow
$ensureSh = @'
set -e
HUB_PY="/var/opt/robot/data/fyp_nav_ws/SCAN-Planner-Ros2/scripts/m20_web_supervisor.py"
[ -f "$HUB_PY" ] || HUB_PY="/var/opt/robot/data/fyp_nav_ws/m20_web_supervisor.py"
mkdir -p /var/opt/robot/data/fyp_nav_ws/data/logs
if ! curl -sf http://127.0.0.1:8090/api/hub/status >/dev/null 2>&1; then
  nohup python3 "$HUB_PY" </dev/null >/var/opt/robot/data/fyp_nav_ws/data/logs/hub_8090.log 2>&1 &
  for i in 1 2 3 4 5; do
    sleep 1
    if curl -sf http://127.0.0.1:8090/api/hub/status >/dev/null 2>&1; then
      break
    fi
  done
fi
if curl -sf http://127.0.0.1:8090/api/hub/status >/dev/null 2>&1; then
  echo HUB_OK
else
  echo "HUB_FAIL: $(tail -n 10 /var/opt/robot/data/fyp_nav_ws/data/logs/hub_8090.log 2>/dev/null)"
fi
'@
$b64 = [Convert]::ToBase64String([Text.Encoding]::UTF8.GetBytes(($ensureSh -replace "`r`n", "`n")))
$res = & ssh @sshBase "$User@$GosHost" "echo $b64 | base64 -d | bash"
if ($res -notmatch "HUB_OK") {
  Write-Host "[ERROR] 连接 GOS 或启动 :8090 失败：$res" -ForegroundColor Red
  Read-Host "按回车退出"
  exit 1
}

if ($useDirect) {
  $url = "http://$GosHost:8090"
  Write-Host "[3/3] 直连模式，正在打开浏览器: $url" -ForegroundColor Green
  Start-Process $url
  Write-Host "[OK] 已打开网页！本窗口可关闭。" -ForegroundColor Green
  Start-Sleep -Seconds 3
} else {
  $url = "http://127.0.0.1:8090"
  Write-Host "[3/3] 建立本地端口映射 (:8090 总控 + :8088 导航) 并打开浏览器: $url" -ForegroundColor Green
  Write-Host "      请保持本窗口开启（关闭窗口会断开 Wi-Fi 网页映射，但不影响狗上正在跑的任务）" -ForegroundColor Yellow
  Start-Job -ScriptBlock {
    param($u)
    Start-Sleep -Seconds 2
    Start-Process $u
  } -ArgumentList $url | Out-Null
  & ssh @sshBase -N -L "8090:127.0.0.1:8090" -L "8088:127.0.0.1:8088" "$User@$GosHost"
}
