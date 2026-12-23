#!/bin/bash
set -eu
cd "$(dirname "$0")"
export QUANTA_CONTROL="${QUANTA_CONTROL:-$PWD/../quanta-codex-control}"
exec "$QUANTA_CONTROL/.venv/bin/python" -u desktop/web.py
