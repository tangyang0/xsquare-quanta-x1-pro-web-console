#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
# The existing wheeled systemd unit invokes run.sh without arguments.
if (( $# == 0 )); then set -- --profile wheeled; fi
python=.venv/bin/python
if [[ ! -x "$python" ]]; then python=env/bin/python; fi
exec "$python" -u -m src "$@"
