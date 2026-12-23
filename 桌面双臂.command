#!/bin/bash
set -eu
cd "$(dirname "$0")"
url=http://127.0.0.1:8090
online() {
    curl -fsS --max-time 1 "$url/" 2>/dev/null | grep -q 'id="desktop-console"'
}
if online; then
    open "$url/"
    exit 0
fi
( for i in {1..25}; do sleep .4; if online; then open "$url/"; break; fi; done ) &
exec ./run-desktop.sh
