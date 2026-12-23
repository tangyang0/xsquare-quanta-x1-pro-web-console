#!/bin/bash
set -eu
cd "$(dirname "$0")"
export QUANTA_CONTROL="${QUANTA_CONTROL:-$PWD/../quanta-codex-control}"
export OPENBLAS_NUM_THREADS=1
exec "$QUANTA_CONTROL/.venv/bin/python" -u desktop/web.py
