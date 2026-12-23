#!/usr/bin/env bash
# Install user units only. No controller access, service starts or restarts.
set -euo pipefail
cd "$(dirname "$0")/.."
case "${1:-}" in
  desktop)
    units=(xsquare-desktop xsquare-workcell)
    for file in desktop.local.json workcell.local.json; do
      [[ -f config/local/$file ]] || { echo "Missing config/local/$file" >&2; exit 1; }
    done
    ;;
  wheeled) units=(quanta-console) ;;
  *) echo "Usage: ./deploy/install.sh desktop|wheeled" >&2; exit 2 ;;
esac
prefix="${XDG_CONFIG_HOME:-$HOME/.config}/systemd/user"
mkdir -p "$prefix"
.venv/bin/python - "$prefix" "${units[@]}" <<'PY'
import sys
from pathlib import Path
root=str(Path.cwd())
if any(c in root for c in "%$\\\"'\n\r\t"):
    raise SystemExit("Unsupported systemd path")
for name in sys.argv[2:]:
    file=name+'.service'
    template=(Path("deploy")/file).read_text()
    for base in ("%h/xsquare-quanta-x1-pro-web-console","/home/xr/tangyang/quanta-console"):
        template=template.replace("WorkingDirectory="+base,"WorkingDirectory="+root)
        for script in ("run.sh","deploy/watch-model.sh"):
            template=template.replace(f" {base}/{script}",f' "{root}/{script}"')
    (Path(sys.argv[1])/file).write_text(template)
PY
systemctl --user daemon-reload
systemctl --user enable "${units[@]}"
