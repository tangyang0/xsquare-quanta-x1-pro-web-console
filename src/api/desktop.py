"""Desktop HTTP routes and transport-owned control lease."""

import asyncio
import ipaddress
import json
import os
import socket
import subprocess
import threading
from contextlib import asynccontextmanager
from fastapi import Request, WebSocket, WebSocketDisconnect
from fastapi.responses import JSONResponse, Response
from src.api.common import application
from src.robots.desktop import console

PORT = 8088
INTERFACE = os.environ.get("DESKTOP_INTERFACE", "wlo1")
LAN_RANGES = tuple(
    ipaddress.ip_network(cidr)
    for cidr in ("10.0.0.0/8", "172.16.0.0/12", "192.168.0.0/16")
)


def interface_address():
    data = subprocess.check_output(["ip", "-j", "-4", "addr", "show"], timeout=3)
    addresses = next(
        (
            entry["addr_info"]
            for entry in json.loads(data)
            if entry["ifname"] == INTERFACE
        ),
        [],
    )
    for item in addresses:
        iface = ipaddress.ip_interface(f"{item['local']}/{item['prefixlen']}")
        if any(iface.network.subnet_of(net) for net in LAN_RANGES):
            return iface
    return None


def on_lan(iface, address):
    try:
        return ipaddress.ip_address(address) in iface.network
    except ValueError:
        return False


@asynccontextmanager
async def lifespan(app):
    if socket.gethostname() != console.cfg.get("hostname") or not console.cfg.get(
        "desktop_workcell"
    ):
        raise RuntimeError("Run on the configured desktop robot")
    console.shutdown.clear()
    threads = [
        threading.Thread(target=fn, args=args, daemon=True)
        for fn, args in [
            (console.read_loop, ("video",)),
            (console.read_loop, ("status",)),
            (console.watchdog, ()),
        ]
    ]
    for thread in threads:
        thread.start()
    try:
        yield
    finally:
        console.shutdown.set()
        with console.lock:
            console.release("服务退出")
        for thread in threads:
            await asyncio.to_thread(thread.join, 3)


def create_app(iface, port=PORT):
    app = application("desktop", lifespan)
    local_hosts = {
        f"{address}:{port}" for address in ("localhost", "127.0.0.1", "[::1]")
    }

    def permitted(request):
        if not request.client:
            return False
        host = request.headers.get("host", "")
        peer = request.client.host
        if host in local_hosts:
            return peer in {"127.0.0.1", "::1"}
        return (
            iface is not None and host == f"{iface.ip}:{port}" and on_lan(iface, peer)
        )

    def same_origin(request):
        return request.headers.get("origin") == "http://" + request.headers.get(
            "host", ""
        )

    @app.middleware("http")
    async def lan_only(request, call_next):
        if not permitted(request) or (
            request.method == "POST" and not same_origin(request)
        ):
            return Response(status_code=403)
        return await call_next(request)

    @app.get("/state")
    def state(request: Request):
        return console.snapshot(request.headers.get("x-session"))

    @app.get("/{camera:int}")
    def frame(camera: int):
        data = console.recent(camera) if camera in (0, 1, 2) else None
        return (
            Response(data, media_type="image/jpeg")
            if data
            else Response(status_code=404)
        )

    @app.post("/api")
    async def api(request: Request):
        try:
            size = int(request.headers.get("content-length", "0"))
            if not 0 < size < 2048 or request.headers.get("transfer-encoding"):
                raise ValueError("请求长度错误")
            data = json.loads(await request.body())
            if not isinstance(data, dict) or data.get("op") not in {
                "move",
                "check",
                "release",
                "stop",
                "estop",
                "recover",
            }:
                raise ValueError("未知请求")
            result = await asyncio.to_thread(
                console.dispatch, data, request.headers.get("x-session")
            )
            return JSONResponse(result)
        except Exception as exc:
            msg = (
                str(exc)[:160]
                if isinstance(exc, ValueError)
                else "请求未确认，请检查连接和现场状态"
            )
            return JSONResponse({"error": msg}, status_code=409)

    @app.websocket("/control")
    async def control(ws: WebSocket):
        if not permitted(ws) or not same_origin(ws):
            await ws.close(code=1008)
            return
        await ws.accept()
        token = None
        try:
            if await asyncio.wait_for(ws.receive_text(), 3) != "claim":
                await ws.close(code=1008)
                return
            token = console.dispatch({"op": "claim"}, None)["token"]
            await ws.send_json({"token": token})
            # Protocol ping/pong is handled by Uvicorn, independent of JS timers.
            while True:
                try:
                    await asyncio.wait_for(ws.receive_text(), 0.75)
                    break
                except asyncio.TimeoutError:
                    with console.lock:
                        if console.lease != token:
                            break
                        console.dispatch({"op": "ping"}, token)
        except ValueError as exc:
            await ws.send_json({"error": str(exc)})
        except (WebSocketDisconnect, asyncio.TimeoutError):
            return
        finally:
            with console.lock:
                if token and console.lease == token:
                    console.release("网页控制连接关闭")
        await ws.close()

    return app
