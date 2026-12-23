"""One HTTP stack, serving only the selected robot's routes and assets."""

from urllib.parse import urlsplit
from fastapi import FastAPI
from fastapi.responses import FileResponse, JSONResponse
from fastapi.staticfiles import StaticFiles
from src.core.paths import ROOT


def application(profile, lifespan):
    wheeled = profile == "wheeled"
    assets = ROOT / "frontend" / profile
    app = FastAPI(
        title="QUANTA Control Console" if wheeled else "X Square Desktop",
        lifespan=lifespan,
        docs_url="/api/docs" if wheeled else None,
        openapi_url="/openapi.json" if wheeled else None,
        redoc_url=None,
    )
    if wheeled:
        app.mount("/static", StaticFiles(directory=assets), name="static")
    else:

        @app.get("/app.js")
        def js():
            return FileResponse(assets / "app.js", media_type="text/javascript")

        @app.get("/style.css")
        def css():
            return FileResponse(assets / "style.css", media_type="text/css")

    @app.get("/shared/angles.js")
    def angles():
        return FileResponse(
            ROOT / "frontend/shared/angles.js", media_type="text/javascript"
        )

    @app.get("/")
    def index():
        return FileResponse(assets / "index.html")

    @app.middleware("http")
    async def same_origin(request, call_next):
        if request.method not in ("GET", "HEAD", "OPTIONS"):
            size = request.headers.get("content-length", "0")
            if not size.isdecimal() or len(size) > 10 or int(size) > 8 * 1024 * 1024:
                return JSONResponse({"detail": "请求不能超过8MB"}, status_code=413)
            origin = request.headers.get("origin")
            if origin and urlsplit(origin).netloc != request.headers.get("host"):
                return JSONResponse({"detail": "仅允许同源控制请求"}, status_code=403)
            if (
                request.headers.get("content-type", "").split(";")[0]
                != "application/json"
            ):
                return JSONResponse(
                    {"detail": "请求需要application/json"}, status_code=415
                )
        response = await call_next(request)
        response.headers.update(
            {
                "X-Content-Type-Options": "nosniff",
                "Referrer-Policy": "same-origin",
                "Cache-Control": "no-store",
                "X-Frame-Options": "DENY",
                "Cross-Origin-Resource-Policy": "same-origin",
            }
        )
        return response

    return app
