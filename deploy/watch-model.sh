#!/bin/bash
# Adopt an already running project model. Never stop a shared model on exit.
set -eu
cd "$(dirname "$0")/.."
if ! ./deploy/model_service.sh status; then
  ./deploy/model_service.sh start
  sleep 6
  ./deploy/model_service.sh status
fi
container=$(.venv/bin/python -c 'from src.robots.desktop.settings import profile;print(profile(name="desktop")["containers"]["tools"])')
while sleep 15; do
  docker exec "$container" bash -c '
    pid=$(cat /tmp/xsquare_console_model.pid)
    [[ "$pid" =~ ^[1-9][0-9]*$ ]] && [[ $(tr "\0" "\n" < "/proc/$pid/cmdline" | tail -1) == xsquare_console_model_only ]]
  ' || exit 1
done
