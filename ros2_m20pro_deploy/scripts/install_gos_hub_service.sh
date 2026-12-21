#!/usr/bin/env bash
# 在山猫 M20 Pro GOS (10.21.31.104) 上注册开机自启的一体化网页总控服务 (:8090)
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"
WS_DIR="$(cd "${REPO_DIR}/.." && pwd)"
SERVICE_FILE="/etc/systemd/system/m20-web-hub.service"
DEFAULT_PASS="'"
PASS="${M20_SSH_PASS:-${DEFAULT_PASS}}"

TMP_UNIT="/tmp/m20-web-hub.service"
cat > "${TMP_UNIT}" <<EOF
[Unit]
Description=Lynx M20 Pro Web Control Hub (:8090)
After=network-online.target docker.service
Wants=network-online.target

[Service]
Type=simple
User=${USER}
WorkingDirectory=${REPO_DIR}
Environment=M20_GOS_REPO=${REPO_DIR}
Environment=M20_GOS_WS=${WS_DIR}
ExecStart=/usr/bin/python3 ${REPO_DIR}/scripts/m20_web_supervisor.py
Restart=always
RestartSec=3

[Install]
WantedBy=multi-user.target
EOF

printf '%s\n' "${PASS}" | sudo -S mv "${TMP_UNIT}" "${SERVICE_FILE}"
printf '%s\n' "${PASS}" | sudo -S chmod 644 "${SERVICE_FILE}"
printf '%s\n' "${PASS}" | sudo -S systemctl daemon-reload
pkill -f '[m]20_web_supervisor\.py' || true
sleep 1
printf '%s\n' "${PASS}" | sudo -S systemctl enable --now m20-web-hub.service
systemctl is-active m20-web-hub.service
echo "[OK] m20-web-hub.service 已启用并开机自启 (http://10.21.31.104:8090)"
