"""Single-operator desktop console hosted on the robot LAN."""

import collections
import json
import math
import os
import secrets
import select
import socket
import ipaddress
import struct
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE / "runtime"
sys.path.insert(0, str(ROOT))
from box import fk
from settings import profile
from desktop_preflight import blockers, notices
from bridge import plan_for, sequence

cfg = profile(name="desktop")

PORT = 8088
INTERFACE = os.environ.get("DESKTOP_INTERFACE", "wlo1")
LAN_RANGES = tuple(
    ipaddress.ip_network(cidr)
    for cidr in ("10.0.0.0/8", "172.16.0.0/12", "192.168.0.0/16")
)


def interface_address():
    data = subprocess.check_output(
        ["ip", "-j", "-4", "addr", "show", "dev", INTERFACE], timeout=3
    )
    for item in json.loads(data)[0]["addr_info"]:
        iface = ipaddress.ip_interface(f"{item['local']}/{item['prefixlen']}")
        if any(iface.network.subnet_of(net) for net in LAN_RANGES):
            return iface
    raise RuntimeError("No private IPv4 address on " + INTERFACE)


class RobotServer(ThreadingHTTPServer):
    request_queue_size = 64

    def __init__(self, iface):
        self.iface = iface
        self.next_check = time.monotonic() + 10
        super().__init__((str(iface.ip), PORT), Web)
        self.origin = f"http://{iface.ip}:{PORT}"

    def verify_request(self, request, client_address):
        return ipaddress.ip_address(client_address[0]) in self.iface.network

    def service_actions(self):
        # Let systemd rebind after DHCP changes, never during an active session.
        if time.monotonic() >= self.next_check and not (active or lease):
            self.next_check = time.monotonic() + 10
            if interface_address() != self.iface:
                raise RuntimeError("LAN address changed")


clock = time.monotonic
lock = threading.RLock()
history = collections.deque(maxlen=40)
latest = {}
lease = None
until = 0
active = None
viewed = 0
warm = None
primed = False
phase = ""
last_prep = -100
retained = False


def launch():
    return subprocess.Popen(
        command("standby"),
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        bufsize=0,
    )


def discard(proc):
    proc.stdin.close()
    try:
        proc.wait(timeout=8)
    except subprocess.TimeoutExpired:
        proc.terminate()
        proc.wait()
    finally:
        proc.stdout.close()


def manage_standby():
    global warm, primed, last_prep, retained, phase
    if active or not lease:
        return
    if warm is None:
        if phase != "申请控制权":
            release("会话已结束，请重新开启控制")
            return
        warm = launch()
        last_prep = clock()

    if warm.poll() is not None:
        release("控制连接已断开" if retained else "申请控制权失败")
        return
    if clock() - last_prep > (25 if retained else 30):
        release("空闲 25 秒" if retained else "申请控制权超时")
        return
    if primed:
        warm.stdin.write(b".")
    if not retained and select.select([warm.stdout], [], [], 0)[0]:
        line = warm.stdout.readline().strip()
        if line == b"PRIMED" and not primed:
            warm.stdin.write(b'{"op":"claim"}\n')
            primed = True
        elif line == b"ACQUIRED" and primed:
            primed = retained = True
            phase = ""
            last_prep = clock()
            note("已接管 · 空闲 25 秒释放")
        elif not line:
            release("申请控制权失败")


def note(msg):
    with lock:
        history.appendleft(time.strftime("%H:%M:%S") + "  " + msg)
    print(msg)


def command(op, *args):
    if op == "video":
        args = ((HERE / "stream_guard.py").read_text(),)
    return [sys.executable, "-u", str(HERE / "bridge.py"), op, cfg["device_sn"], *args]


def read_loop(op):
    while True:
        if clock() - viewed > 12:
            time.sleep(0.5)
            continue
        p = None
        try:
            p = subprocess.Popen(
                command(op), stdout=subprocess.PIPE, stdin=subprocess.PIPE
            )
            beat = 0
            while clock() - viewed < 12:
                if op == "video" and clock() - beat > 1:
                    p.stdin.write(b".")
                    p.stdin.flush()
                    beat = clock()
                if op == "status":
                    data = json.loads(p.stdout.readline())

                    key = "status"
                else:
                    key, stamp, size = struct.unpack("!BQI", p.stdout.read(13))
                    if key > 3 or size > 4000000:
                        raise ValueError("帧格式错误")
                    data = p.stdout.read(size)
                    if len(data) != size:
                        raise EOFError()
                    if key == 3:
                        data = struct.unpack("!14d", data)
                latest[key] = (clock(), data)
        except Exception as e:
            print(op, str(e)[:150])
            time.sleep(2)
        finally:
            if p:
                if op == "video":
                    discard(p)
                else:
                    p.stdin.close()
                    p.terminate()
                    p.wait()


def recent(k):
    t, d = latest.get(k, (-100, None))
    return d if clock() - t < (3 if k == "status" else 1.5) else None


def allowed():
    s = recent("status")
    if not s or any(recent(i) is None for i in range(4)):
        return "等待实时反馈"

    if (
        s["estop"] is not False
        or s["faults"]
        or (not retained and (s["busy"] or s["mode"] != "idle"))
        or (retained and s["mode"] != "sdk")
        or s["arms"] != ["idle", "idle"]
    ):
        return "设备非空闲或有告警"
    if not s["enabled"]:
        return "机器人端未启用运动"
    return ""


def release(reason="手动退出"):
    global lease, until, warm, primed, retained, phase
    phase = ""
    if warm:
        threading.Thread(target=discard, args=(warm,), daemon=True).start()
        warm = None
        primed = retained = False
    if active:
        active.set()
    if lease:
        note("已退出网页控制 · " + reason)
    lease = None
    until = 0


def disconnect_reason():
    status = recent("status")
    if clock() > until:
        return "网页心跳超时"
    if not status:
        return "设备状态超时"
    if status.get("estop") is not False:
        return "急停触发或状态未知"
    if status.get("faults"):
        return "设备告警"
    for i, source in enumerate(("正面相机", "左腕相机", "右腕相机", "关节")):
        if recent(i) is None:
            return source + "反馈超时"


def watchdog():
    while True:
        with lock:
            if lease and (reason := disconnect_reason()):
                release(reason)
            try:
                manage_standby()
            except OSError as exc:
                print("standby", exc)
                release("申请或保持控制权失败")
        time.sleep(0.15)


def outcome(rc, output, cancelled):
    lines = output.splitlines()
    if rc == 0 and "WEB_ACTION_COMPLETE" in lines:
        return "success", "执行成功"
    if cancelled:
        return "unknown", "已请求停止，最终位置未确认"
    if rc in (0, 255) or rc < 0 or not lines:
        return "unknown", "执行结果未确认，未收到设备完成反馈"
    detail = lines[-1].removeprefix("RuntimeError: ")[:140]
    if "tracking timed out" in detail:
        return "failed", "执行失败 · 轨迹跟踪超时或动作被中断，请检查关节反馈"
    if "CalledProcessError" in detail:
        detail = "机器人端检查未通过，请运行设备诊断"
    if "超时" in detail or "未收到完成反馈" in detail:
        return "unknown", "执行结果未确认 · " + detail
    return "failed", "执行失败 · " + detail


def measured_result(job, q):
    if not q:
        return "unknown", "执行结束，未收到新位置反馈"
    side = int(job["side"] == "right")
    if job["kind"] == "opening":
        actual = max(0.0, min(1.0, q[12 + side] / 1.526))
        return "success", f"执行成功 · 目标 {job['value']:.3f}，反馈 {actual:.3f}"
    if job["kind"] == "zero":
        return (
            "success",
            f"回零流程完成 · 最大剩余角度 {math.degrees(max(map(abs, q[:12]))):.2f}°",
        )
    idx = 6 * side + job["joint"] - 1
    start = math.degrees(job["start"][idx])
    target = job["value"] + (start if job["kind"] == "step" else 0)
    actual = math.degrees(q[idx])
    text = f"J{job['joint']} 目标 {target:.2f}°，反馈 {actual:.2f}°"
    if abs(actual - target) > 0.2 or (
        abs(target - start) > 0.05 and abs(actual - start) < 0.02
    ):
        return "unknown", "未确认到位 · " + text
    return "success", "执行成功 · " + text


def action(job, cancel):
    global active, warm, primed, phase, retained, last_prep
    p = None
    started = clock()
    try:
        with lock:
            if cancel.is_set() or not retained or not warm or warm.poll() is not None:
                return "failed", "控制会话不可用，请重新开启控制"
            p = warm
            warm = None
            primed = retained = False
            phase = "更新反馈"
            p.stdin.write((json.dumps(job, allow_nan=False) + "\n").encode())
        output = []
        beat = clock()
        while True:
            if cancel.is_set() and not p.stdin.closed:
                p.stdin.close()
            if not p.stdin.closed and clock() - beat >= 0.2:
                try:
                    p.stdin.write(b".")
                except BrokenPipeError:
                    p.stdin.close()
                beat = clock()
            if not select.select([p.stdout], [], [], 0.05)[0]:
                continue
            raw = p.stdout.readline()
            if not raw:
                break
            line = raw.decode(errors="replace").strip()
            if line == "WEB_ACTION_COMPLETE":
                with lock:
                    if lease and not cancel.is_set():
                        warm, p = p, None
                        primed = retained = True
                        last_prep = clock()
                        output.append(line)
                        break
                continue
            if line == "CHECK":
                phase = "检查路径"
            elif line == "MOVING":
                phase = "运动中"
                note(f"开始执行 · 提交后 {clock() - started:.2f} 秒")
            else:
                output.append(line)
        rc = p.wait() if p else 0
        status, message = outcome(rc, "\n".join(output), cancel.is_set())
        if status == "success":
            finished = clock()
            while clock() - finished < 0.45:
                stamp, q = latest.get(3, (0, None))
                if stamp > finished + 0.15:
                    return measured_result(job, q)
                time.sleep(0.02)
            return measured_result(job, None)
        return status, message
    except Exception as exc:
        print("action", type(exc).__name__, str(exc)[:100])
        return "unknown", "执行结果未确认，请检查连接和实际位置"
    finally:
        if p and p.poll() is None:
            p.terminate()
        if p:
            p.stdin.close()
            p.stdout.close()
        with lock:
            active = None
            phase = ""
            if lease and not retained:
                release("控制会话已结束")


def dispatch(body, token):
    global lease, until, active, phase
    op = body["op"]
    if op == "check":
        try:
            raw = subprocess.check_output(
                [sys.executable, str(ROOT / "desktop_preflight.py"), "--robot"],
                cwd=ROOT,
                timeout=35,
                stderr=subprocess.PIPE,
            )
            r = json.loads(raw)
            fields = (
                "version",
                "mode",
                "occupied",
                "states",
                "enabled",
                "estop",
                "faults",
                "active_errors",
                "arms",
                "motors",
                "units",
                "components",
                "spacing_mm",
                "service",
                "tool_xyz",
            )
            ignored = [
                k
                for k in ("left_gripper", "right_gripper")
                if r.get("components", {}).get(k) == "error"
                and r.get("motors", {}).get(k) == [0, [0]]
                and r.get("units", {}).get(k) == [2, 0]
            ]
            tips = [
                msg
                for msg in notices(r)
                if not any(msg.startswith(k + " SDK ") for k in ignored)
            ]
            for side in ("left", "right"):
                key = side + "_arm_gripper"
                limit = r.get("limits", {}).get(key)
                gap = r["arms"][side][1]
                if limit and not limit[0] - 0.002 <= gap <= limit[1]:
                    tips.append(side + "_gripper 开度反馈异常，请检查传感器")
            # Display the motion service result separately from hardware health.
            issues = [
                msg
                for msg in blockers(cfg, r)
                if not msg.startswith(
                    ("工位服务未通过", "实机 MoveIt /check_state_validity 不可用")
                )
            ]
            return dict(
                modelLimits=[
                    [r["limits"][name] for name in cfg["arms"][side]["joint_names"]]
                    for side in ("left", "right")
                ]
                if r.get("limits")
                and all(
                    name in r["limits"]
                    for side in ("left", "right")
                    for name in cfg["arms"][side]["joint_names"]
                )
                else None,
                sampled=time.strftime("%Y-%m-%d %H:%M:%S"),
                issues=issues,
                ignored=ignored,
                notices=tips,
                frames=list(r["frames"]),
                controllers={
                    key: r["controllers"].get(name)
                    for key, name in cfg["controllers"].items()
                },
                **{key: r.get(key) for key in fields},
            )
        except subprocess.TimeoutExpired:
            raise ValueError("诊断超时，请检查机器人连接后重试") from None
        except subprocess.CalledProcessError:
            raise ValueError("机器人未完成诊断，请检查 SDK 和 ROS 服务") from None
        except (KeyError, TypeError, ValueError):
            raise ValueError("诊断数据不完整或格式异常，请重新检测") from None
    if op in ("estop", "stop"):
        with lock:
            release("急停请求" if op == "estop" else "停止请求")
        if op == "estop":
            note("已请求原厂急停")
            subprocess.run(
                command("estop"), check=True, timeout=10, capture_output=True
            )
            note("SDK 已确认急停请求")
        return {}
    with lock:
        if op == "claim":
            if lease or active or allowed():
                raise ValueError(allowed() or "另一页面正在控制")
            lease = secrets.token_hex(24)
            until = clock() + 5
            phase = "申请控制权"
            note("正在申请控制权")
            return dict(token=lease)
        if not lease or token != lease or clock() > until:
            raise ValueError("网页控制已失效")
        if op == "ping":
            until = clock() + 5
        elif op in ("release", "hidden"):
            release("页面转入后台" if op == "hidden" else "手动退出")
        elif op == "move":
            if not retained or not warm or clock() - last_prep >= 25:
                raise ValueError("请等待接管完成或重新开启控制")
            if active or allowed():
                raise ValueError(allowed() or "正在执行")
            job = body["job"]
            q = list(recent(3)[:12])
            for stage in sequence(job):
                plan_for(cfg, q, stage)
            job.update(start=q)
            phase = "准备连接"
            cancel = active = threading.Event()
            label = {"left": "左臂", "right": "右臂", "both": "双臂"}[job["side"]]
            note(
                label
                + " · "
                + {
                    "zero": "关节回零",
                    "angle": "关节角度",
                    "opening": "夹爪开度",
                    "step": "微调",
                }[job["kind"]]
                + " "
                + (f"J{job['joint']} · " if job["kind"] in ("angle", "step") else "")
                + str(job.get("value", ""))
            )
        else:
            raise ValueError("未知请求")
    if op == "move":
        # Wait in this HTTP worker, leaving the lock free for stop and lease renewals.
        status, message = action(job, cancel)
        note(message)
        return dict(status=status, message=message)
    return {}


class Web(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def reply(self, data, mime="application/json", code=200):
        if not isinstance(data, bytes):
            data = json.dumps(data, allow_nan=False).encode()
        self.send_response(code)
        self.send_header("Content-Type", mime)
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(data)))
        self.send_header("X-Frame-Options", "DENY")
        self.send_header("Cross-Origin-Resource-Policy", "same-origin")
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        global viewed
        if "http://" + self.headers.get("Host", "") != self.server.origin:
            return self.send_error(403)
        path = self.path.split("?")[0]
        if path in ("/", "/app.js", "/style.css"):
            file, mime = {
                "/": ("index.html", "text/html; charset=utf-8"),
                "/app.js": ("app.js", "text/javascript"),
                "/style.css": ("style.css", "text/css"),
            }[path]
            return self.reply((HERE / file).read_bytes(), mime)
        if path == "/state":
            viewed = clock()
            q = recent(3)
            tcp = (
                [
                    (fk(q[i * 6 : i * 6 + 6], cfg["arms"][side])[0] * 1000)
                    .round(1)
                    .tolist()
                    for i, side in enumerate(("left", "right"))
                ]
                if q
                else None
            )
            with lock:
                return self.reply(
                    dict(
                        status=recent("status"),
                        q=q,
                        limits=[
                            [cfg["arms"][side][key] for key in ("lower", "upper")]
                            for side in ("left", "right")
                        ],
                        tcp=tcp,
                        reason=allowed(),
                        cams=[recent(i) is not None for i in range(3)],
                        history=list(history),
                        busy=active is not None,
                        phase=phase,
                        primed=primed,
                        retained=retained,
                        claimed=bool(lease),
                        mine=lease is not None
                        and lease == self.headers.get("X-Session"),
                    )
                )
        if path in ("/0", "/1", "/2"):
            data = recent(int(path[1]))
            if data:
                return self.reply(data, "image/jpeg")
        self.send_error(404)

    def do_POST(self):
        if (
            self.path != "/api"
            or "http://" + self.headers.get("Host", "") != self.server.origin
            or self.headers.get("Origin") != self.server.origin
            or self.headers.get_content_type() != "application/json"
        ):
            return self.send_error(403)
        try:
            size = int(self.headers.get("Content-Length", "0"))
            if not 0 < size < 2048:
                raise ValueError("请求长度错误")
            result = dispatch(
                json.loads(self.rfile.read(size)), self.headers.get("X-Session")
            )
        except Exception as e:
            msg = (
                str(e)[:160]
                if isinstance(e, ValueError)
                else "请求未确认，请检查连接和现场状态"
            )
            return self.reply(dict(error=msg), code=409)
        self.reply(result)


if __name__ == "__main__":
    if socket.gethostname() != cfg["hostname"] or not cfg.get("desktop_workcell"):
        raise SystemExit("Run on the configured desktop robot")
    os.chdir(ROOT)
    http = RobotServer(interface_address())
    for fn, args in [(read_loop, ("video",)), (read_loop, ("status",)), (watchdog, ())]:
        threading.Thread(target=fn, args=args, daemon=True).start()
    print(http.origin)
    http.serve_forever()
