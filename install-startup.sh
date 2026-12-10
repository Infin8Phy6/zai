#!/usr/bin/env bash
set -euo pipefail

APP_DIR="$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)"
APP_FILE="$APP_DIR/app.py"
SERVICE_NAME="zai-tank.service"
SERVICE_FILE="/etc/systemd/system/$SERVICE_NAME"

if [[ ! -f "$APP_FILE" ]]; then
    echo "ERROR: app.py was not found next to this script." >&2
    exit 1
fi

if [[ -x "$APP_DIR/venv/bin/python3" ]]; then
    PYTHON="$APP_DIR/venv/bin/python3"
elif command -v python3 >/dev/null 2>&1; then
    PYTHON="$(command -v python3)"
else
    echo "ERROR: python3 was not found." >&2
    exit 1
fi

echo "Installing startup service for $APP_FILE"

sudo tee "$SERVICE_FILE" >/dev/null <<EOF
[Unit]
Description=ZAI Tank Dashboard
Wants=network-online.target
After=network-online.target
StartLimitIntervalSec=0

[Service]
Type=simple
WorkingDirectory=$APP_DIR
ExecStart="$PYTHON" "$APP_FILE" --no-wifi
Environment=PYTHONUNBUFFERED=1
Restart=always
RestartSec=5

[Install]
WantedBy=multi-user.target
EOF

sudo systemctl daemon-reload
sudo systemctl enable "$SERVICE_NAME"
sudo systemctl restart "$SERVICE_NAME"

echo "Startup service installed and enabled."
echo "Check it with: sudo systemctl status $SERVICE_NAME"
