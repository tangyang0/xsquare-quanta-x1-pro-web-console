"""Robot-local subprocess in the desktop control checkout."""

import json
import math
import os
import select
import socket
from pathlib import Path
import subprocess
import sys
import time


# Cartesian planning targets in m/s. The robot also enforces profile limits.
ARM_SPEED = 0.09
STEP_SPEED = 0.025


def plan_for(c, q, job):
    from src.robots.desktop.plans import grip
    from src.robots.desktop.planning import validate

    side = job["side"]
    kind = job["kind"]
    if kind == "zero" and side == "both":
        plan = dict(
            profile="desktop",
            name="official_mode9_home",
            start=q,
            arm=1,
            parts=[["mode9_home", 0]],
        )
        validate(plan, c)
        return plan
    if side not in ("left", "right"):
        raise ValueError("请选择机械臂")
    idx = int(side == "right")
    if (
        kind == "opening"
        and type(job["value"]) in (float, int)
        and 0 <= job["value"] <= 1
    ):
        plan = grip(c, q, side, job["value"] * 1.526)
        plan["name"] = "desktop_opening"
    elif kind == "zero":
        # Official Desktop/Quanta X1 controller home: Mode 9 then Mode 1.
        plan = dict(
            profile="desktop",
            name="official_mode9_home",
            start=q,
            arm=1,
            parts=[["mode9_home", 0]],
        )
    elif kind in ("step", "angle"):
        j, deg = job["joint"], job["value"]
        if (
            type(j) is not int
            or not 1 <= j <= 6
            or type(deg) not in (float, int)
            or not math.isfinite(deg)
            or (kind == "step" and deg not in (-1, -0.5, -0.1, 0.1, 0.5, 1))
        ):
            raise ValueError("无效步长")
        a = c["arms"][side]
        target = list(q[6 * idx : 6 * idx + 6])
        target[j - 1] = (target[j - 1] if kind == "step" else 0) + math.radians(deg)
        if not a["lower"][j - 1] <= target[j - 1] <= a["upper"][j - 1]:
            raise ValueError("目标超出关节限位")
        plan = dict(
            profile="desktop",
            name="web_step",
            start=q,
            arm=idx,
            parts=[[kind, [[STEP_SPEED if kind == "step" else ARM_SPEED, target]]]],
        )
    else:
        raise ValueError("不支持此操作")
    validate(plan, c)
    return plan


def sequence(job):
    if job["kind"] == "zero":
        if job["side"] != "both":
            raise ValueError("请刷新页面后使用双臂回零")
        return [job]
    return [job]


def next_job(timeout):
    # Heartbeats are dots, jobs are newline-delimited JSON. Avoid buffered
    # reads swallowing the heartbeat needed to detect parent disconnection.
    deadline = time.monotonic() + timeout if timeout is not None else float("inf")
    packet = bytearray()
    while time.monotonic() < deadline:
        if not select.select([0], [], [], 2 if timeout is None else timeout)[0]:
            break
        chunk = os.read(0, 4096)
        if not chunk:
            break
        packet.extend(chunk if packet else chunk.lstrip(b"."))
        if len(packet) > 4096:
            raise ValueError("Request too large")
        if b"\n" in packet:
            raw, _, tail = packet.partition(b"\n")
            if tail.strip(b"."):
                raise ValueError("Unexpected queued request")
            return json.loads(raw)
    return None


def run_action(c, job=None):
    from src.robots.desktop.plans import parse_ready, encode

    # A pipe on the robot propagates lost browser/parent keepalives to server.py.
    warm = job is None
    p = subprocess.Popen(
        [
            sys.executable,
            "-u",
            "-m",
            "src.robots.desktop.executor",
            "--standby" if warm else "--live",
            "desktop",
        ],
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        bufsize=0,
    )
    deadline = time.monotonic() + 70
    alive = time.monotonic()
    sent = done = finished = False
    jobs = [] if warm else sequence(job)
    last = "未收到完成反馈"
    try:
        if warm:
            while select.select([p.stdout], [], [], 15)[0]:
                raw = p.stdout.readline()
                if not raw:
                    raise RuntimeError("只读初始化失败，请核对机器人端程序")
                if raw.strip() == b"STANDBY":
                    break
            else:
                raise RuntimeError("只读初始化超时")
            print("PRIMED", flush=True)
            # The browser claim, never a motion request, starts ownership.
            if next_job(250) != {"op": "claim"}:
                return
            if not select.select([0], [], [], 2)[0] or not os.read(0, 4096):
                return
            p.stdin.write(b"activate\n")
            alive = time.monotonic()
            deadline = alive + 100
        while time.monotonic() < deadline:
            events = select.select([0, p.stdout], [], [], 0.2)[0]
            if 0 in events:
                if not os.read(0, 4096):
                    raise RuntimeError("已请求停止")
                alive = time.monotonic()
            if time.monotonic() - alive > 2:
                raise RuntimeError("控制连接超时")
            if p.stdout not in events:
                continue
            line = p.stdout.readline().decode(errors="replace").strip()
            if not line and p.poll() is not None:
                if p.returncode == 0 and finished:
                    return
                raise RuntimeError(last)
            if not line:
                continue
            if "Invalid robot state at sample" in line:
                raise RuntimeError(
                    "运动检查未通过 · "
                    + line.split("Invalid robot state at sample")[-1][:80]
                )
            if "incomplete " in line:
                raise RuntimeError("夹爪动作未完成")
            fields = line.split()
            if len(fields) > 1 and fields[1] == "ready":
                q, _ = parse_ready(line)
                if sent and not done:
                    raise RuntimeError(last)
                if (
                    not sent
                    and jobs
                    and max(abs(a - b) for a, b in zip(q, job["start"], strict=True))
                    > 0.008
                ):
                    raise RuntimeError("起点已变，请重新确认")
                if sent and job["kind"] == "zero":
                    if max(abs(v) for v in q[: 6 if jobs else 12]) > 0.032:
                        raise RuntimeError("未确认关节回零")
                if not jobs and warm:
                    print("WEB_ACTION_COMPLETE" if sent else "ACQUIRED", flush=True)
                    job = next_job(None)
                    if not job:
                        p.stdin.write(b"exit\n")
                        return
                    jobs = sequence(job)
                    for stage in jobs:
                        plan_for(c, job["start"], stage)
                    if not select.select([0], [], [], 2)[0] or not os.read(0, 4096):
                        raise RuntimeError("控制连接中断")
                    alive = time.monotonic()
                    deadline = alive + 100
                    sent = done = False
                    p.stdin.write(b"refresh\n")
                    continue
                if not jobs:
                    finished = True
                    p.stdin.write(b"exit\n")
                    continue
                if warm:
                    print("CHECK", flush=True)
                plan = plan_for(c, q, jobs.pop(0))
                p.stdin.write((encode(plan, line) + "\n").encode())
                sent = True
                done = False
            elif len(fields) > 1 and fields[1] == "begin":
                if warm:
                    print("MOVING", flush=True)
            elif (
                len(fields) > 2
                and fields[1] == "end"
                and sent
                and fields[2] == plan["name"]
            ):
                done = True
            else:
                last = line[:180]
        raise RuntimeError("动作超时")
    finally:
        p.stdin.close()
        if p.poll() is None:
            p.terminate()
            p.wait(timeout=55)
        p.stdout.close()


def main():
    from src.robots.desktop.settings import profile, verify_model
    from src.robots.desktop.robot_sdk.quanta_sdk import SDK
    from contextlib import closing

    c = profile(name="desktop")
    op = sys.argv[1]
    if socket.gethostname() != c["hostname"] or not c.get("desktop_workcell"):
        raise RuntimeError("工位不匹配")
    with closing(SDK()) as sdk:
        verify_model(sdk, c)
        info = sdk.call("System", "GetStaticInfo", "xr.sdk.RobotStaticInfo")
        if info.device_sn != c["device_sn"] or info.device_sn != sys.argv[2]:
            raise RuntimeError("设备序列号不匹配")
        if op == "recover":
            sdk.execute(
                "RobotControl",
                "RecoverEmergencyStop",
                sdk.message("google.protobuf.Empty"),
            )
            return
        if op == "estop":
            sdk.execute(
                "RobotControl", "EmergencyStop", sdk.message("google.protobuf.Empty")
            )
            return
        if op == "status":
            while True:
                r = json.loads(
                    sdk.call(
                        "RobotStatus",
                        "GetRobotStatus",
                        "xr.sdk.GetRobotStatusReply",
                        sdk.message("xr.sdk.GetRobotStatusRequest"),
                    ).json
                )
                e, s = r["execution"], r["safety"]
                print(
                    json.dumps(
                        dict(
                            mode=e["operation_mode"],
                            busy=bool(e["control_owner"]),
                            arms=[e["arm_state_" + k] for k in ("left", "right")],
                            estop=s["emergency_stop_active"],
                            faults=s["fault_alerts"],
                            enabled=c["motion_enabled"],
                            version=info.software_version,
                        )
                    ),
                    flush=True,
                )
                time.sleep(1)
    if op == "video":
        source = Path(__file__).with_name("camera_reader.py").read_text()
        # Keep the ROS timestamp checks; cap camera bandwidth on the LAN.
        marker = "stamp <= latest.get(index, 0)"
        if marker not in source:
            raise RuntimeError("Unknown camera reader version")
        source = source.replace(marker, "stamp - latest.get(index, 0) < 110000000")
        # Let gRPC finish cleaning up its native threads in the parent.
        subprocess.run(
            [
                "docker",
                "exec",
                "-i",
                c["containers"]["tools"],
                "bash",
                "-lc",
                'source /opt/xr/bot/setup.bash >/dev/null && exec python3 -u -c "$@"',
                "stream",
                sys.argv[3] + "\n" + source,
                "3600",
                *[c["camera_topics"][k] for k in ("front", "left", "right")],
            ],
            check=True,
        )
    elif op == "official-home":
        for mode in (9, 1):
            shell = (
                "source /opt/xr/bot/setup.bash && "
                "ros2 service call /realtime_controller_manager/switch_controller_mode "
                f'protocol/srv/SwitchControllerMode "{{mode: {mode}}}"'
            )
            result = subprocess.run(
                [
                    "docker",
                    "exec",
                    "-i",
                    c["containers"]["tools"],
                    "bash",
                    "-lc",
                    shell,
                ],
                text=True,
                capture_output=True,
                timeout=90 if mode == 9 else 30,
            )
            if result.returncode or "status=1" not in result.stdout:
                raise RuntimeError(f"官方 Mode {mode} 失败: {result.stderr[-300:]}")
        print("WEB_ACTION_COMPLETE", flush=True)
    elif op == "standby":
        run_action(c)
    elif op == "action":
        job = json.loads(sys.argv[3])

        if not select.select([0], [], [], 2)[0] or not os.read(0, 4096):
            raise RuntimeError("控制已取消")
        run_action(c, job)
        print("WEB_ACTION_COMPLETE", flush=True)


if __name__ == "__main__":
    main()
