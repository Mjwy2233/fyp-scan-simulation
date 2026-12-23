<#
.SYNOPSIS
  一键双击启动山猫 M20 Pro 网页控制中心（自动选有线/Wi-Fi、AOS/Orin 双跳板自动容灾、免输密码并弹浏览器）

.DESCRIPTION
  可通过环境变量覆盖默认连接参数：
    M20_GOS_HOST        (默认 10.21.31.104)
    M20_JUMP_HOST       (默认 192.168.110.84，实验区 Wi-Fi 下 AOS 地址)
    M20_ORIN_JUMP_HOST  (默认 192.168.110.49，实验区 Wi-Fi 下 Orin 备选跳板地址)
    M20_ORIN_USER       (默认 orin1234)
    M20_ORIN_PASS       (默认 1234)
    M20_SSH_USER        (默认 user)
    M20_SSH_PASS        (默认山猫出厂密码 ')
#>
param(
  [string]$GosHost = $(if ($env:M20_GOS_HOST) { $env:M20_GOS_HOST } else { "10.21.31.104" }),
  [string]$JumpHost = $(if ($env:M20_JUMP_HOST) { $env:M20_JUMP_HOST } else { "192.168.110.84" }),
  [string]$OrinJumpHost = $(if ($env:M20_ORIN_JUMP_HOST) { $env:M20_ORIN_JUMP_HOST } else { "192.168.110.49" }),
  [string]$OrinUser = $(if ($env:M20_ORIN_USER) { $env:M20_ORIN_USER } else { "orin1234" }),
  [string]$OrinPass = $(if ($env:M20_ORIN_PASS) { $env:M20_ORIN_PASS } else { "1234" }),
  [string]$User = $(if ($env:M20_SSH_USER) { $env:M20_SSH_USER } else { "user" }),
  [string]$Password = $(if ($env:M20_SSH_PASS) { $env:M20_SSH_PASS } else { "'" }),
  [switch]$Direct
)

$ErrorActionPreference = "SilentlyContinue"
$askpass = Join-Path $env:TEMP "m20_ssh_askpass.cmd"
$askpassBody = @"
@echo off
echo %* | findstr /I "$OrinJumpHost $OrinUser" >nul
if not errorlevel 1 (
  echo $OrinPass
  exit /b 0
)
echo $Password
"@
Set-Content -Path $askpass -Value $askpassBody -Encoding Ascii
$env:SSH_ASKPASS = $askpass
$env:SSH_ASKPASS_REQUIRE = "force"
$env:DISPLAY = "1"

Write-Host "========================================================" -ForegroundColor Cyan
Write-Host "  山猫 M20 Pro 一体化网页控制台 启动器" -ForegroundColor Cyan
Write-Host "========================================================" -ForegroundColor Cyan

function Test-SshQuick([string]$target, [int]$timeoutSec = 4) {
  $out = & ssh -o StrictHostKeyChecking=accept-new -o ConnectTimeout=$timeoutSec -o BatchMode=no $target "echo SSH_PROBE_OK" 2>$null
  return ($out -match "SSH_PROBE_OK")
}

# 自动检测：1) 有线直连 GOS -> 2) Wi-Fi 经 Orin 跳板（外置天线稳定） / AOS 跳板（自动 SSH 握手探活防丢包假通）
$linkMode = ""
$activeJump = ""
if ($Direct -or (Test-Connection -ComputerName $GosHost -Count 1 -Quiet)) {
  $linkMode = "direct"
  Write-Host "[1/3] 检测到有线直连链路 -> GOS ($GosHost)" -ForegroundColor Green
} else {
  if ($JumpHost -and (Test-Connection -ComputerName $JumpHost -Count 1 -Quiet) -and (Test-SshQuick "$User@$JumpHost" 4)) {
    $linkMode = "aos"
    $activeJump = "$User@$JumpHost"
    Write-Host "[1/3] 检测到 Wi-Fi 链路 -> 经 AOS ($JumpHost) 跳板连 GOS ($GosHost)" -ForegroundColor Green
  } elseif ($OrinJumpHost -and (Test-Connection -ComputerName $OrinJumpHost -Count 1 -Quiet) -and (Test-SshQuick "$OrinUser@$OrinJumpHost" 4)) {
    $linkMode = "orin"
    $activeJump = "$OrinUser@$OrinJumpHost"
    Write-Host "[1/3] AOS Wi-Fi 不可用/高丢包，自动切换经 Orin ($OrinJumpHost) 跳板连 GOS ($GosHost)！" -ForegroundColor Green
  } else {
    Write-Host "[ERROR] 未检测到可用机器狗链路 (GOS=$GosHost, AOS=$JumpHost, Orin=$OrinJumpHost)，请检查 Wi-Fi 或网线！" -ForegroundColor Red
    Read-Host "按回车退出"
    exit 1
  }
}

$sshBase = @("-o", "StrictHostKeyChecking=accept-new", "-o", "ServerAliveInterval=15", "-o", "ServerAliveCountMax=4", "-o", "ConnectTimeout=8")
if ($linkMode -ne "direct") {
  $sshBase += @("-J", $activeJump)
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

if ($linkMode -eq "direct") {
  $url = "http://$GosHost:8090"
  Write-Host "[3/3] 直连模式，正在打开浏览器: $url" -ForegroundColor Green
  Start-Process $url
  Write-Host "[OK] 已打开网页！本窗口可关闭。" -ForegroundColor Green
  Start-Sleep -Seconds 3
} else {
  $url = "http://127.0.0.1:8090"
  Write-Host "[3/3] 建立本地端口映射 (:8090 总控 + :8088 导航)，隧道就绪后自动打开浏览器: $url" -ForegroundColor Green
  Write-Host "      请保持本窗口开启（关闭窗口会断开 Wi-Fi 网页映射，但不影响狗上正在跑的任务）" -ForegroundColor Yellow
  Start-Job -ScriptBlock {
    param($u)
    for ($i = 0; $i -lt 30; $i++) {
      try {
        $c = New-Object System.Net.Sockets.TcpClient
        $ar = $c.BeginConnect("127.0.0.1", 8090, $null, $null)
        if ($ar.AsyncWaitHandle.WaitOne(300, $false) -and $c.Connected) {
          $c.Close()
          Start-Process $u
          return
        }
        $c.Close()
      } catch {}
      Start-Sleep -Milliseconds 500
    }
    Start-Process $u
  } -ArgumentList $url | Out-Null
  while ($true) {
    if ($linkMode -eq "orin") {
      # 经 Orin 单跳直接转发到 GOS 有线内网 (0.3ms)，免二跳更稳更快
      & ssh -o StrictHostKeyChecking=accept-new -o ServerAliveInterval=15 -o ServerAliveCountMax=4 -o ConnectTimeout=8 -o BatchMode=no -N `
        -L "8090:${GosHost}:8090" -L "8088:${GosHost}:8088" "$OrinUser@$OrinJumpHost"
    } else {
      & ssh @sshBase -o BatchMode=no -N -L "8090:127.0.0.1:8090" -L "8088:127.0.0.1:8088" "$User@$GosHost"
    }
    Write-Host "[WARN] Wi-Fi 隧道断开，2 秒后自动检测可用跳板并重连..." -ForegroundColor Yellow
    Start-Sleep -Seconds 2
    if ($OrinJumpHost -and (Test-SshQuick "$OrinUser@$OrinJumpHost" 3)) {
      $linkMode = "orin"
    } elseif ($JumpHost -and (Test-SshQuick "$User@$JumpHost" 3)) {
      $linkMode = "aos"
      $sshBase = @("-o", "StrictHostKeyChecking=accept-new", "-o", "ServerAliveInterval=15", "-o", "ServerAliveCountMax=4", "-o", "ConnectTimeout=8", "-J", "$User@$JumpHost")
    }
  }
}
