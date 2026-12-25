"""Single-operator desktop console hosted on the robot LAN."""

import collections
import json
import math
import secrets
import select
import struct
import subprocess
import sys
import threading
import time


from src.core.paths import ROOT, DESKTOP, LOCAL

from src.robots.desktop.kinematics import fk
from src.robots.desktop.settings import profile
from src.robots.desktop.diagnostics import blockers, notices
from src.robots.desktop.bridge import plan_for, sequence

cfg = profile(name="desktop")
scene_file = LOCAL / "workcell.local.json"
environment_count = (
    len(json.loads(scene_file.read_text())["boxes"]) if scene_file.exists() else 0
)

clock = time.monotonic
lock = threading.RLock()
history = collections.deque(maxlen=40)
latest = {}
lease = None
until = 0
active = None
viewed = -100
prepared = False
requested_at = 0
shutdown = threading.Event()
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
    """Preload only feedback and validation. Claim requires an explicit browser lease."""
    global warm, prepared, primed, last_prep, retained, phase
    if active:
        return
    if not lease and (clock() - viewed > 12 or not cfg.get("motion_enabled")):
        if warm:
            release()
        return
    if warm is None:
        if not lease and (clock() - last_prep < 4 or allowed()):
            return
        warm = launch()
        last_prep = clock()
    if warm.poll() is not None:
        release("控制连接已断开" if retained else "申请控制权失败")
        return
    if not lease and clock() - last_prep > 200:
        release()
        return
    if lease and not retained and clock() - requested_at > 30:
        release("申请控制权超时")
        return
    if primed:
        warm.stdin.write(b".")
    if not retained and select.select([warm.stdout], [], [], 0)[0]:
        line = warm.stdout.readline().strip()
        if line == b"PRIMED" and not primed:
            prepared = True
        elif line == b"ACQUIRED" and primed and lease:
            retained = True
            phase = ""
            note(f"已接管 · 用时 {clock() - requested_at:.2f} 秒 · 退出或断连时释放")
        elif not line:
            release("申请控制权失败")
    if warm and lease and prepared and not primed:
        warm.stdin.write(b'{"op":"claim"}\n')
        primed = True


def note(msg):
    with lock:
        history.appendleft(time.strftime("%H:%M:%S") + "  " + msg)
    print(msg)


def command(op, *args):
    if op == "video":
        args = ((DESKTOP / "stream_guard.py").read_text(),)
    return [
        sys.executable,
        "-u",
        "-m",
        "src.robots.desktop.bridge",
        op,
        cfg["device_sn"],
        *args,
    ]


def read_loop(op):
    while not shutdown.is_set():
        if not lease and clock() - viewed > 12:
            time.sleep(0.5)
            continue
        p = None
        try:
            p = subprocess.Popen(
                command(op), stdout=subprocess.PIPE, stdin=subprocess.PIPE
            )
            beat = 0
            while not shutdown.is_set() and (lease or clock() - viewed < 12):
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
    global lease, until, warm, primed, retained, phase, prepared
    prepared = False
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
    while not shutdown.is_set():
        with lock:
            if lease and (reason := disconnect_reason()):
                release(reason)
            try:
                manage_standby()
            except OSError as exc:
                print("standby", exc)
                release("申请或保持控制权失败")
        shutdown.wait(0.05)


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
    if job["kind"] == "tcp":
        from src.robots.desktop.kinematics import TCP_AXES, tcp_change, tcp_delta

        sl = slice(6 * side, 6 * side + 6)
        axis, value = job["axis"], job["value"]
        delta = tcp_change(job["start"][sl], q[sl], cfg["arms"][job["side"]])
        err = delta - tcp_delta(axis, value)
        i = TCP_AXES.index(axis)
        actual = delta[i] * 1000 if i < 3 else math.degrees(delta[i])
        unit = "mm" if i < 3 else "°"
        text = f"{axis} 目标 {value:+g}{unit}，反馈 {actual:+.2f}{unit}"
        if (
            math.hypot(*err[:3]) > 0.0008
            or math.hypot(*err[3:]) > math.radians(0.4)
            or not 0.5 <= actual / value <= 1.5
        ):
            return "unknown", "未确认到位 · " + text
        return "success", "执行成功 · " + text
    idx = 6 * side + job["joint"] - 1
    start = math.degrees(job["start"][idx])
    target = job["value"] + (start if job["kind"] == "step" else 0)
    actual = math.degrees(q[idx])
    text = f"J{job['joint']} 目标 {target:.2f}°，反馈 {actual:.2f}°"
    # Display classification only. Executor tracking and collision checks are independent.
    tolerance = 1.5 if job["joint"] in (4, 5, 6) else 0.2
    if abs(actual - target) > tolerance or (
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
            if not p.stdin.closed and clock() - beat >= 0.05:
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
    global lease, until, active, phase, requested_at
    op = body["op"]
    if op == "check":
        try:
            raw = subprocess.check_output(
                [sys.executable, "-m", "src.robots.desktop.diagnostics", "--robot"],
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
                    ("当前姿态未通过运动检查", "实机 MoveIt /check_state_validity 不可用")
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
    if op == "recover":
        if active or lease:
            raise ValueError("请先退出当前控制会话，再进行急停恢复")
        if recent("status") is not None and recent("status").get("estop") is False:
            raise ValueError("当前未检测到原厂急停")
        note("正在请求原厂解除急停")
        subprocess.run(command("recover"), check=True, timeout=10, capture_output=True)
        note("原厂急停恢复请求已完成")
        return {}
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
            requested_at = clock()
            phase = "申请控制权"
            note("正在申请控制权")
            return dict(token=lease)
        if not lease or token != lease or clock() > until:
            raise ValueError("网页控制已失效")
        if op == "ping":
            until = clock() + 5
        elif op == "release":
            release("手动退出")
        elif op == "move":
            if not retained or not warm:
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
                    "tcp": "末端点动 " + str(job.get("axis", "")),
                }[job["kind"]]
                + " "
                + (f"J{job['joint']} · " if job["kind"] in ("angle", "step") else "")
                + str(job.get("value", ""))
                + (
                    (" mm" if len(job["axis"]) == 1 else "°")
                    if job["kind"] == "tcp"
                    else ""
                )
            )
        else:
            raise ValueError("未知请求")
    if op == "move":
        # Wait in this HTTP worker, leaving the lock free for stop and lease renewals.
        status, message = action(job, cancel)
        note(message)
        return dict(status=status, message=message)
    return {}


def snapshot(token):
    global viewed
    viewed = clock()
    q = recent(3)
    tcp = (
        [
            (fk(q[i * 6 : i * 6 + 6], cfg["arms"][side])[0] * 1000).round(1).tolist()
            for i, side in enumerate(("left", "right"))
        ]
        if q
        else None
    )
    with lock:
        return dict(
            status=recent("status"),
            environmentCount=environment_count,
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
            prepared=prepared,
            retained=retained,
            claimed=bool(lease),
            mine=lease is not None and lease == token,
        )
