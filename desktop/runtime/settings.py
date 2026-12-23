import json, socket, os, subprocess, re
from pathlib import Path

ROOT = Path(__file__).resolve().parent
MODELS = {"wheeled": 2, "desktop": 3}


def select(name):
    if name not in MODELS:
        raise ValueError("Unknown profile")
    os.environ["QUANTA_PROFILE"] = name


def identify(sdk):
    reply = sdk.call(
        "System",
        "GetModelType",
        "xr.sdk.ModelTypeResult",
        sdk.message("google.protobuf.Empty"),
    )
    return reply.model_type


def verify_model(sdk, c):
    actual = identify(sdk)
    if actual != MODELS[c["profile"]]:
        raise RuntimeError(f"SDK model {actual} differs from {c['profile']}")
    return actual


def _merge(base, overrides):
    for key, value in overrides.items():
        if isinstance(value, dict) and isinstance(base.get(key), dict):
            _merge(base[key], value)
        else:
            base[key] = value


def profile(live=False, name=None):
    name = name or os.environ.get("QUANTA_PROFILE", "wheeled")
    if name not in MODELS:
        raise ValueError("Unknown profile")
    path = ROOT / f"config/{name}.local.json"
    if live and not path.is_file():
        raise RuntimeError(f"Missing {path.name}. Live control disabled.")
    data = json.loads((ROOT / f"config/{name}.json").read_text())
    if path.exists():
        _merge(data, json.loads(path.read_text()))
    if data.get("profile") != name:
        raise ValueError("Profile file mismatch")
    if live:
        if data["hostname"] and data["hostname"] != socket.gethostname():
            raise RuntimeError(f"Wrong host for {path.name}: {socket.gethostname()}")
        if data.get("motion_enabled") is not True:
            raise RuntimeError(f"Live control disabled in {path.name} (motion_enabled)")
    return data


def container(c, key):
    """Only resolve services needed by this action. Never guess between matches."""
    if c["containers"].get(key):
        return c["containers"][key]
    names = subprocess.check_output(
        ["docker", "ps", "--format", "{{.Names}}"], text=True, timeout=8
    ).splitlines()
    suffix = {
        "sdk": "sdk[-_]server",
        "tools": "tools",
        "client": "robot[-_]client",
    }[key]
    matches = [n for n in names if re.search(rf"(?:^|[-_]){suffix}(?:[-_]\d+)?$", n)]
    if len(matches) != 1:
        raise RuntimeError(
            f"Set containers.{key} in config/{c['profile']}.local.json. Running: {names}"
        )
    c["containers"][key] = matches[0]
    return matches[0]
