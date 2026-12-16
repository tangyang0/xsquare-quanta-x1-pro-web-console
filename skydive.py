"""Serve the Skydive UI without opening another robot SDK session."""
from contextlib import asynccontextmanager
from pathlib import Path

import httpx
from starlette.applications import Starlette
from starlette.requests import Request
from starlette.responses import FileResponse, JSONResponse, StreamingResponse
from starlette.routing import Mount, Route
from starlette.staticfiles import StaticFiles

STATIC = Path(__file__).resolve().parent / "static"
BACKEND = "http://127.0.0.1:8088"


@asynccontextmanager
async def lifespan(app):
    async with httpx.AsyncClient(trust_env=False, timeout=httpx.Timeout(60, connect=2)) as client:
        app.state.client = client
        yield


async def index(request):
    return FileResponse(STATIC / "index.html", headers={
        "Cache-Control": "no-store", "X-Frame-Options": "DENY",
        "X-Content-Type-Options": "nosniff", "Referrer-Policy": "same-origin",
    })


class Feed(StreamingResponse):
    async def __call__(self, scope, receive, send):
        try:
            await super().__call__(scope, receive, send)
        finally:
            await self.upstream.aclose()


async def proxy(request: Request):
    # Preserve the browser's actual Host and Origin for the console's same-origin check.
    headers = {k: v for k, v in request.headers.items()
               if k in {"host", "origin", "content-type", "x-control-token"}}
    url = httpx.URL(BACKEND + "/api/" + request.path_params["path"],
                    query=request.scope["query_string"])
    body = bytearray()
    async for chunk in request.stream():
        if len(body) + len(chunk) > 8 * 1024 * 1024:
            return JSONResponse({"detail": "请求不能超过8MB"}, status_code=413)
        body.extend(chunk)
    is_feed = url.path.startswith("/api/camera/")
    client = request.app.state.client
    req = client.build_request(request.method, url, headers=headers, content=bytes(body),
                               timeout=httpx.Timeout(None if is_feed else 60, connect=2))
    try:
        upstream = await client.send(req, stream=True)
    except httpx.HTTPError:
        return JSONResponse({"detail": "控制服务连接异常，请核实机器人状态"}, status_code=502)
    response = Feed(upstream.aiter_raw(), status_code=upstream.status_code,
                    headers={k: v for k, v in upstream.headers.items()
                             if k in {"content-type", "content-encoding", "cache-control",
                                      "x-frame-options", "x-content-type-options", "referrer-policy"}})
    response.upstream = upstream
    return response


app = Starlette(lifespan=lifespan, routes=[
    Route("/", index),
    Mount("/static", app=StaticFiles(directory=STATIC)),
    Route("/api/{path:path}", proxy, methods=["GET", "POST"]),
])
