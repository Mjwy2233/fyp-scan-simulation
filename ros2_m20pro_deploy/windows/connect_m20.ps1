<#
.SYNOPSIS
  Windows 端山猫 M20 Pro 快捷连接与命令行运维脚本（自动检测直连/Wi-Fi，内置免输密码）
  推荐通过 .\m20.cmd 调用。

.EXAMPLE
  .\m20.cmd web                                     # 映射机载总控 (:8090) 与导航 (:8088) 到本机
  .\m20.cmd ssh-gos                                 # 免密 SSH 登录 GOS (10.21.31.104)
  .\m20.cmd ssh-nos                                 # 免密 SSH 登录 NOS (10.21.31.106)
  .\m20.cmd gos status                              # 查看 GOS 容器、节点、地图与日志
  .\m20.cmd gos map-start lab_clean                 # 开始建图（同名自动覆盖）
  .\m20.cmd gos map-stop lab_clean                  # 结束建图并落盘校验
  .\m20.cmd nos-stop                                # 停止 NOS 原厂 planner.service
  .\m20.cmd nos-start                               # 恢复 NOS 原厂 planner.service
  .\m20.cmd gos nav-live --pcd lab_clean.pcd --gait basic --port 8088
  .\m20.cmd gos stop                                # 安全停机
  .\m20.cmd eth-static                              # 网线直连时设静态 IP 10.21.31.250/24
  .\m20.cmd eth-dhcp                                # 恢复以太网自动获取 IP
#>
param(
  [Parameter(Position=0)]
  [string]$Action = "help",
  [Parameter(Position=1, ValueFromRemainingArguments=$true)]
  [string[]]$RestArgs,
  [string]$JumpHost = $(if ($env:M20_JUMP_HOST) { $env:M20_JUMP_HOST } else { "192.168.110.84" }),
  [string]$GosHost = $(if ($env:M20_GOS_HOST) { $env:M20_GOS_HOST } else { "10.21.31.104" }),
  [string]$NosHost = $(if ($env:M20_NOS_HOST) { $env:M20_NOS_HOST } else { "10.21.31.106" }),
  [string]$User = $(if ($env:M20_SSH_USER) { $env:M20_SSH_USER } else { "user" }),
  [string]$Password = $(if ($env:M20_SSH_PASS) { $env:M20_SSH_PASS } else { "'" }),
  [switch]$Direct
)

$askpass = Join-Path $env:TEMP "m20_ssh_askpass.cmd"
Set-Content -Path $askpass -Value "@echo $Password" -Encoding Ascii
$env:SSH_ASKPASS = $askpass
$env:SSH_ASKPASS_REQUIRE = "force"
$env:DISPLAY = "1"

$useDirect = $Direct -or (Test-Connection -ComputerName $GosHost -Count 1 -Quiet)
$sshArgs = @("-o", "StrictHostKeyChecking=accept-new", "-o", "ServerAliveInterval=15")
if (-not $useDirect -and $JumpHost) {
  $sshArgs += @("-J", "$User@$JumpHost")
}

switch ($Action.ToLower()) {
  "web" {
    Write-Host "[M20] 已把 GOS ($GosHost`:8090 / :8088) 映射到 http://127.0.0.1:8090 与 :8088 (按 Ctrl+C 结束)..." -ForegroundColor Cyan
    & ssh @sshArgs -N -L "8090:127.0.0.1:8090" -L "8088:127.0.0.1:8088" "$User@$GosHost"
  }
  "ssh-gos" {
    Write-Host "[M20] 登录 GOS ($User@$GosHost)..." -ForegroundColor Cyan
    & ssh @sshArgs -t "$User@$GosHost" "cd /var/opt/robot/data/fyp_nav_ws/SCAN-Planner-Ros2 && exec bash -l"
  }
  "ssh-nos" {
    Write-Host "[M20] 登录 NOS ($User@$NosHost)..." -ForegroundColor Cyan
    & ssh @sshArgs -t "$User@$NosHost"
  }
  "gos" {
    $sub = ($RestArgs -join " ")
    if (-not $sub) { $sub = "status" }
    $remoteCmd = "cd /var/opt/robot/data/fyp_nav_ws/SCAN-Planner-Ros2 && ./scripts/m20_gos.sh $sub"
    if ($sub -match '^(shell|route-record)') {
      & ssh @sshArgs -t "$User@$GosHost" $remoteCmd
    } else {
      & ssh @sshArgs "$User@$GosHost" $remoteCmd
    }
  }
  "nos-stop" {
    & ssh @sshArgs "$User@$NosHost" "printf '\047\n' | sudo -S systemctl stop planner.service && (systemctl is-active planner.service || true)"
  }
  "nos-start" {
    & ssh @sshArgs "$User@$NosHost" "printf '\047\n' | sudo -S systemctl start planner.service && systemctl is-active planner.service"
  }
  "eth-static" {
    netsh interface ip set address name="以太网" static 10.21.31.250 255.255.255.0
    Write-Host "[OK] 以太网已设为 10.21.31.250/24（无默认网关，不影响 Wi-Fi 外网）。" -ForegroundColor Green
  }
  "eth-dhcp" {
    netsh interface ip set address name="以太网" dhcp
    Write-Host "[OK] 以太网已恢复 DHCP。" -ForegroundColor Green
  }
  "hotspot-route" {
    route add 10.21.31.0 mask 255.255.255.0 10.21.41.1 metric 5
    Write-Host "[OK] 已添加狗热点静态路由 10.21.31.0/24 -> 10.21.41.1。" -ForegroundColor Green
  }
  default {
    Get-Help $MyInvocation.MyCommand.Path -Examples
  }
}
