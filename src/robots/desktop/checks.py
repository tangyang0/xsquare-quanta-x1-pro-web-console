"""One session-scoped, read-only ROS process. Never cache a validity result."""

from pathlib import Path
import json
import select
import subprocess
from src.robots.desktop.workcell import endpoint


class Checks:
    def __init__(self, cfg):
        self.cfg = cfg
        self.endpoint = endpoint(cfg)
        self.p = subprocess.Popen(
            [
                "docker",
                "exec",
                "-i",
                cfg["containers"]["tools"],
                "bash",
                "-lc",
                'source /opt/xr/bot/setup.bash >/dev/null && exec python3 -u -c "$1" --worker "$2"',
                "checks",
                Path(__file__).with_name("check_path.py").read_text(),
                self.endpoint,
            ],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
        )
        self.seq = 0

    def query(self, kind, timeout=8, **data):
        self.seq += 1
        msg = json.dumps(dict(kind=kind, seq=self.seq, **data), allow_nan=False)
        self.p.stdin.write((msg + "\n").encode())
        self.p.stdin.flush()
        if not select.select([self.p.stdout], [], [], timeout)[0]:
            raise TimeoutError("ROS 检查超时")
        raw = self.p.stdout.readline()
        if not raw:
            raise RuntimeError("ROS 检查连接中断")
        reply = json.loads(raw)
        if reply.get("seq") != self.seq:
            raise RuntimeError("ROS 检查响应不匹配")
        if "error" in reply:
            raise RuntimeError(reply["error"])
        return reply["result"]

    def controllers(self):
        return set(self.query("controllers"))

    def audit(self, cfg, start, positions, grips):
        if endpoint(cfg) != self.endpoint:
            raise RuntimeError("碰撞模型配置已更改")
        result = self.query(
            "path",
            timeout=50,
            positions=positions,
            grips=grips,
            left_start=list(start[:6]),
            right_start=list(start[6:]),
            arms=cfg["arms"],
            endpoint=self.endpoint,
        )
        if not positions or result != len(positions):
            raise RuntimeError("路径检查不完整")

    def close(self):
        self.p.stdin.close()
        try:
            self.p.wait(timeout=2)
        except subprocess.TimeoutExpired:
            self.p.terminate()
            self.p.wait(timeout=2)
        self.p.stdout.close()
