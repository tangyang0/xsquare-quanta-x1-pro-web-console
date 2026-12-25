"""Single entry point. Only import the selected robot's code."""

import argparse
import os
import socket
import threading
from contextlib import ExitStack
import uvicorn

from src.core.paths import ROOT


def main():
    parser = argparse.ArgumentParser(description="X Square robot console")
    parser.add_argument("--profile", choices=("wheeled", "desktop"), required=True)
    parser.add_argument("--port", type=int, default=os.getenv("CONSOLE_PORT", "8088"))
    args = parser.parse_args()
    if not 1 <= args.port <= 65535:
        parser.error("Invalid port")
    os.chdir(ROOT)
    if args.profile == "desktop":
        os.environ["OPENBLAS_NUM_THREADS"] = "1"
        from src.api import desktop
        from src.robots.desktop import console

        if socket.gethostname() != console.cfg.get("hostname") or not console.cfg.get(
            "desktop_workcell"
        ):
            parser.error("Desktop local profile and robot hostname required")
        iface = desktop.interface_address()
        host = "127.0.0.1"
        app = desktop.create_app(iface, args.port)
    else:
        from src.api.wheeled import app

        host = "0.0.0.0"

    config = uvicorn.Config(
        app,
        host=host,
        port=args.port,
        workers=1,
        access_log=False,
        proxy_headers=False,
        timeout_graceful_shutdown=5,
        ws="websockets-sansio",
        ws_ping_interval=2,
        ws_ping_timeout=3,
        ws_max_size=2048,
    )
    server = uvicorn.Server(config)
    if args.profile == "desktop":

        def check_interface():
            while not console.shutdown.wait(10):
                if console.active or console.lease:
                    continue
                try:
                    if desktop.interface_address() == iface:
                        continue
                except Exception:
                    pass
                server.should_exit = True
                return

        threading.Thread(target=check_interface, daemon=True).start()
    with ExitStack() as stack:
        listeners = None
        if args.profile == "desktop":
            addresses = [host]
            if iface:
                addresses.append(str(iface.ip))
            if socket.has_ipv6:
                addresses.append("::1")
            listeners = []
            for addr in addresses:
                family = socket.AF_INET6 if ":" in addr else socket.AF_INET
                try:
                    listener = socket.create_server((addr, args.port), family=family)
                except OSError as exc:
                    if addr == "::1" and exc.errno in (97, 99):
                        continue
                    raise
                listeners.append(stack.enter_context(listener))
        server.run(sockets=listeners)
    if not server.started:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
