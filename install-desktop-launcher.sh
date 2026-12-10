#!/usr/bin/env bash

set -euo pipefail

APP_DIR="$HOME/Documents/zai"
DESKTOP_DIR="${XDG_DESKTOP_DIR:-$HOME/Desktop}"

if [[ ! -f "$APP_DIR/run-zai.sh" ]]; then
    echo "ERROR: $APP_DIR/run-zai.sh was not found." >&2
    exit 1
fi

chmod +x "$APP_DIR/run-zai.sh"
mkdir -p "$DESKTOP_DIR"
cp "$APP_DIR/run-zai.sh" "$DESKTOP_DIR/run-zai.sh"
cp "$APP_DIR/ZAI Tank.desktop" "$DESKTOP_DIR/ZAI Tank.desktop"
chmod +x "$DESKTOP_DIR/run-zai.sh" "$DESKTOP_DIR/ZAI Tank.desktop"

if command -v gio >/dev/null 2>&1; then
    gio set "$DESKTOP_DIR/ZAI Tank.desktop" metadata::trusted true 2>/dev/null || true
fi

echo "Desktop launcher installed: $DESKTOP_DIR/ZAI Tank.desktop"
echo "Double-click ZAI Tank to run the app."
