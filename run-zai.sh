#!/usr/bin/env bash

set -u

APP_DIR="$HOME/Documents/zai"

if ! cd "$APP_DIR"; then
    echo "ERROR: Cannot open $APP_DIR" >&2
    read -r -p "Press Enter to close..."
    exit 1
fi

if [[ ! -f venv/bin/activate ]]; then
    echo "ERROR: venv/bin/activate was not found in $APP_DIR" >&2
    read -r -p "Press Enter to close..."
    exit 1
fi

source venv/bin/activate
python3 app.py --no-wifi
result=$?

echo
echo "ZAI app exited with status $result."
read -r -p "Press Enter to close..."
exit "$result"
