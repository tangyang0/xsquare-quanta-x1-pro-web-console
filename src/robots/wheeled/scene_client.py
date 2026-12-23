"""Serialize fresh read-only ROS requests through a single container process."""
import atexit
import json
import os
from pathlib import Path
import selectors
import subprocess
import threading
import time
import uuid

_lock = threading.Lock()
_worker = None


def _close():
    global _worker
    p, _worker = _worker, None
    if p is None:
        return
    p.stdin.close()
    p.stdout.close()
    try:
        p.wait(timeout=1)
    except subprocess.TimeoutExpired:
        p.kill()
        p.wait()


atexit.register(_close)


def query(data, timeout=15):
    global _worker
    tag = uuid.uuid4().hex
    packet = memoryview((json.dumps(dict(data, tag=tag), allow_nan=False)+'\n').encode())
    deadline = time.monotonic()+timeout
    if not _lock.acquire(timeout=timeout):
        raise RuntimeError('ROS 检查繁忙，未下发运动')
    try:
        if _worker is None or _worker.poll() is not None:
            _close()
            script = Path(__file__).with_name('ros_pose_check.py').read_text()
            _worker = subprocess.Popen(['docker','exec','-i','ex001-sdk_server-1',
                '/opt/xr/setup_env.sh','python3','-u','-c',script],
                stdin=subprocess.PIPE, stdout=subprocess.PIPE, bufsize=0)
            os.set_blocking(_worker.stdin.fileno(), False)
        p = _worker
        buf = bytearray()
        with selectors.DefaultSelector() as sel:
            sel.register(p.stdin, selectors.EVENT_WRITE)
            sel.register(p.stdout, selectors.EVENT_READ)
            while True:
                remaining = deadline-time.monotonic()
                if remaining <= 0:
                    raise RuntimeError('ROS 检查超时，未下发运动')
                for key, event in sel.select(remaining):
                    if event == selectors.EVENT_WRITE:
                        packet = packet[os.write(p.stdin.fileno(), packet):]
                        if not packet:
                            sel.unregister(p.stdin)
                        continue
                    chunk = os.read(p.stdout.fileno(), 65536)
                    if not chunk:
                        raise RuntimeError('ROS 检查进程断开，未下发运动')
                    buf.extend(chunk)
                    while b'\n' in buf:
                        line, _, buf = buf.partition(b'\n')
                        if not line.startswith(b'{'):
                            continue
                        reply = json.loads(line)
                        if reply.get('tag') != tag or packet:
                            raise RuntimeError('ROS 检查响应不匹配')
                        if 'error' in reply:
                            raise RuntimeError(str(reply['error']))
                        return reply
    except Exception:
        _close()
        raise
    finally:
        _lock.release()
