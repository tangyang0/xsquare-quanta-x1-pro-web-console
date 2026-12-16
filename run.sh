#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
exec "$PWD/env/bin/python" -m uvicorn server:app --host 0.0.0.0 --port "${CONSOLE_PORT:-8088}" --workers 1 --timeout-graceful-shutdown 5 --no-access-log
