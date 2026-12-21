@echo off
chcp 65001 >nul
powershell -NoProfile -ExecutionPolicy Bypass -Command ^
  "$ws = New-Object -ComObject WScript.Shell; " ^
  "$desktop = [Environment]::GetFolderPath('Desktop'); " ^
  "$lnk = $ws.CreateShortcut((Join-Path $desktop '山猫M20控制台v0.lnk')); " ^
  "$lnk.TargetPath = Join-Path '%~dp0' '启动M20控制台v0.bat'; " ^
  "$lnk.WorkingDirectory = '%~dp0'; " ^
  "$lnk.Description = '山猫 M20 Pro 原厂模式控制台 v0（建图 + 航点导航）'; " ^
  "$lnk.IconLocation = 'shell32.dll,14'; " ^
  "$lnk.Save(); " ^
  "Write-Host '[OK] 已在桌面创建快捷方式：山猫M20控制台v0.lnk' -ForegroundColor Green"
pause
