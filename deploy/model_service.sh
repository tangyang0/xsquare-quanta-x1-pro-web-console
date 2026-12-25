#!/bin/bash
# Robot host only. No motion or controller access.
set -eu
cd "$(dirname "$0")/.."
container=$(.venv/bin/python - "${1:-status}" <<'PY'
import socket, sys
from contextlib import closing
from src.robots.desktop.settings import profile,verify_model
from src.robots.desktop.robot_sdk.quanta_sdk import SDK
c=profile(name="desktop")
if c.get("hostname") and socket.gethostname()!=c["hostname"]: raise SystemExit("Wrong host")
if sys.argv[1] == "start":
    with closing(SDK()) as sdk:
        verify_model(sdk,c)
        if sdk.call("System","GetStaticInfo","xr.sdk.RobotStaticInfo").device_sn!=c["device_sn"]:
            raise SystemExit("Wrong serial")
print(c["containers"]["tools"])
PY
)
case "${1:-status}" in
start)
    service=$(.venv/bin/python -c 'from src.robots.desktop.settings import profile; from src.robots.desktop.workcell import geometry,endpoint; c=profile(name="desktop"); geometry(c); assert c["desktop_workcell"]; print(endpoint(c))')
    docker exec -d "$container" bash -lc 'source /opt/xr/bot/setup.bash && exec python3 -u -c "$1" "$2" "$3" xsquare_console_model_only >>/tmp/xsquare_console_model.log 2>&1' probe "$(cat src/robots/desktop/robot_sdk/model_service.py)" "$(cat config/local/workcell.local.json)" "$service"
    ;;
stop|status)
    docker exec "$container" bash -c '
    p=$(cat /tmp/xsquare_console_model.pid 2>/dev/null)
    if [[ "$p" =~ ^[1-9][0-9]*$ ]] && [[ -r "/proc/$p/cmdline" ]] && [[ $(tr "\0" "\n" < "/proc/$p/cmdline" | tail -1) == xsquare_console_model_only ]]; then
        if [[ "$1" == stop ]]; then kill -INT "$p"; else echo "ROS model process $p"; fi
    else echo "No running model process"; exit 1; fi' probe "$1"
    ;;
*) exit 2;;
esac
