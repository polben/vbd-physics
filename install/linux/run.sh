#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd -- "${SCRIPT_DIR}/../.." && pwd)"

APP_PATH="${PROJECT_ROOT}/build/vbd_physics"

if [[ ! -x "$APP_PATH" ]]; then
  echo "App not found or not executable: $APP_PATH"
  echo "Run ./install/linux/build.sh first."
  exit 1
fi

cd "$PROJECT_ROOT"
"$APP_PATH"