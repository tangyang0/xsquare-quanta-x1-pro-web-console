#!/bin/bash
set -eu
cd "$(dirname "$0")"
export OPENBLAS_NUM_THREADS=1
exec desktop/runtime/.venv/bin/python -u desktop/web.py
