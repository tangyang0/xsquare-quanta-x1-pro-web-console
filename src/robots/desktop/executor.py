import sys
import select
import fcntl, json, signal, subprocess, threading, time
import re
from contextlib import ExitStack
from pathlib import Path
import grpc
import numpy as np
from src.robots.desktop.motion_defaults import actuate, HZ
from src.robots.desktop.robot_sdk.quanta_sdk import (
    SDK,
    JointStream,
    warn_gripper_status,
)
from src.robots.desktop.robot_sdk.sdk_session import Session


from src.robots.desktop.planning import validate, path, feedback
from src.robots.desktop.settings import (
    container,
    profile,
    ROOT as root,
    select as select_robot,
    verify_model,
    MODELS,
)

standby = sys.argv[1:] == ["--standby", "desktop"]
if __name__ != "__main__" or not standby:
    raise SystemExit("Only --standby desktop is supported")
select_robot(sys.argv[2])
cfg = profile(live=True)
container(cfg, "tools")
(root / "logs").mkdir(exist_ok=True)
(Path.home() / ".dreamlabs").mkdir(exist_ok=True)
PERIOD = 1 / HZ
stopping = threading.Event()
signal.signal(signal.SIGTERM, lambda *_: stopping.set())
signal.signal(signal.SIGINT, lambda *_: stopping.set())


def watch_connection():
    poll = select.poll()
    poll.register(sys.stdin, select.POLLHUP | select.POLLERR)
    while not stopping.is_set():
        if poll.poll(100):
            stopping.set()
            return


threading.Thread(target=watch_connection, daemon=True).start()


def status(s):
    for attempt in range(2):
        try:
            r = s.call(
                "RobotStatus",
                "GetRobotStatus",
                "xr.sdk.GetRobotStatusReply",
                s.message("xr.sdk.GetRobotStatusRequest"),
                timeout=3,
            )
            return json.loads(r.json)
        except grpc.RpcError as exc:
            if attempt or exc.code() not in (
                grpc.StatusCode.DEADLINE_EXCEEDED,
                grpc.StatusCode.UNAVAILABLE,
            ):
                raise
            if stopping.wait(0.15):
                raise RuntimeError("Execution interrupted") from exc


with ExitStack() as e:
    lock = e.enter_context((Path.home() / ".dreamlabs/arms.lock").open("a+"))
    if not standby:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    checks = None
    if standby:
        from src.robots.desktop.checks import Checks

        if not cfg.get("desktop_workcell"):
            raise RuntimeError("Desktop workcell missing")
        checks = Checks(cfg)
        e.callback(checks.close)
    sdk = SDK()
    e.callback(sdk.close)
    verify_model(sdk, cfg)
    subs = {}
    for k in ("left_arm", "right_arm", "left_gripper", "right_gripper"):
        # Arm positions are always needed. Read grippers on demand for
        # collision geometry, commanded motion, or optional logging.
        subs[k] = JointStream(
            sdk, f"/{k}/joint_states", wait_initial=k.endswith("_arm")
        )
        e.callback(subs[k].close)

    def state(k):
        d = subs[k].read(wait=0.15)
        return feedback(k, d, cfg)

    def safe():
        return np.r_[state("left_arm")[0], state("right_arm")[0]]

    def gaps():
        return np.array([state(k + "_gripper")[0][0] for k in ("left", "right")])

    def logged_gaps():
        try:
            return gaps().tolist()
        except (RuntimeError, ValueError, KeyError, grpc.RpcError) as exc:
            log("WARNING", "gripper telemetry:", exc)
            return None

    def control_config_changed():
        current = profile(live=True)
        # Resolve auto-detected container names before comparing. Host, model
        # and motion enablement are validated by profile(live=True).
        container(current, "tools")
        keys = (
            "profile",
            "device_sn",
            "containers",
            "controllers",
            "arms",
            "motion",
            "desktop_workcell",
            "hostname",
        )
        return any(current.get(key) != cfg.get(key) for key in keys)

    if standby:
        print("STANDBY", flush=True)
        if (
            not select.select([sys.stdin], [], [], 300)[0]
            or sys.stdin.readline() != "activate\n"
        ):
            raise SystemExit(0)
        if stopping.is_set() or control_config_changed():
            raise RuntimeError("Configuration changed")
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    safe()
    d = status(sdk)
    warn_gripper_status(d)
    if (
        d["safety"]["emergency_stop_active"] is not False
        or d["execution"]["control_owner"]
    ):
        raise RuntimeError("Emergency stop or existing control owner")
    sess = Session()
    e.callback(sess.close)
    sess.beat()
    sess.thread = threading.Thread(target=sess._run, daemon=True)
    sess.thread.start()

    def mode(svc, meth, typ, value):
        if (
            stopping.is_set()
            or status(sdk)["safety"]["emergency_stop_active"] is not False
        ):
            raise RuntimeError(
                "Motion control preparation interrupted or emergency stop active"
            )
        sess.check()
        sess._check(
            sdk.call(
                svc,
                meth,
                "xr.sdk.ExecutionResult",
                sdk.message(typ, mode=value),
                timeout=8,
            ),
            meth,
        )

    def active_controllers():
        if checks:
            return checks.controllers()
        cmd = [
            "docker",
            "exec",
            cfg["containers"]["tools"],
            "bash",
            "-lc",
            "source /opt/ros/jazzy/setup.bash; source /opt/xr/core/install/setup.bash; ros2 control list_controllers",
        ]
        output = subprocess.check_output(cmd, text=True, timeout=8)
        lines = re.sub(r"\x1b\[[0-9;]*m", "", output).splitlines()
        return {
            fields[0]
            for line in lines
            if (fields := line.split()) and fields[-1] == "active"
        }

    def required_controllers():
        return {
            cfg["controllers"][key]
            for key in (
                "left_arm_joint",
                "right_arm_joint",
                "left_gripper",
                "right_gripper",
                "safety",
            )
        }

    def prepare_joint_control():
        motion_mode = (
            "RobotControl",
            "SetManipulatorControlMode",
            "xr.sdk.ManipulatorControlModeParam",
        )
        required = required_controllers()
        if len(required) != 5 or not all(required):
            raise ValueError("Invalid controller mapping")
        mode("System", "SetWorkMode", "xr.sdk.RobotModeParam", 3)
        mode(*motion_mode, 1)
        missing = required - active_controllers()
        if missing:
            # Homing can leave the SDK mode cached after ROS controllers go idle.
            print("Refreshing SDK joint mode after controller idle", flush=True)
            mode(*motion_mode, 0)
            mode(*motion_mode, 1)
            missing = required - active_controllers()
        if missing:
            raise RuntimeError(
                f"Controllers still inactive after SDK mode refresh: {', '.join(sorted(missing))}"
            )
        d = status(sdk)
        if (
            d["safety"]["emergency_stop_active"] is not False
            or d["execution"]["operation_mode"] != "sdk"
        ):
            raise RuntimeError("SDK mode unavailable")

    if stopping.is_set():
        raise RuntimeError("Disconnected")
    prepare_joint_control()

    def command(q, *, hold=False):
        if stopping.is_set() and not hold:
            raise RuntimeError("Execution interrupted")
        sess.check()
        sdk.execute(
            side + "ArmController",
            "SetJointPositions",
            sdk.message("xr.sdk.JointPositions", positions=q[sl].tolist()),
        )

    def play(points):
        points = np.asarray(points)
        times = points[:, 0]
        positions = points[:, 1:]
        start = last = deadline = time.monotonic()
        t = 0.0
        last_goal = positions[0]
        i = 0
        rate = 1.0
        trace = []
        history = [(start, positions[0])]
        cursor = 0
        while t < times[-1]:
            delay = deadline - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            now = time.monotonic()
            if stopping.is_set() or now - start > 2 * times[-1] + 6:
                raise RuntimeError("Execution interrupted or tracking timed out")
            q = safe()
            # Compare feedback with the actual command history at the measured servo delay.
            while cursor + 1 < len(history) and history[cursor + 1][0] <= now - 0.090:
                cursor += 1
            lag = max(abs(history[cursor][1] - q))
            lead = max(abs(last_goal - q))
            if lead > 0.125:
                raise RuntimeError("Excessive command lead")
            if lag > 0.065:
                raise RuntimeError(f"Arm did not track the trajectory ({lag:.3f} rad)")
            # Ease into the existing tracking hold instead of toggling at full speed.
            target_rate = max(
                0.0, min(1.0, (0.033 - lag) / 0.010, (0.115 - lead) / 0.022)
            )
            rate = min(rate + 0.025, rate + 0.15 * (target_rate - rate))
            if lag >= 0.033 or lead >= 0.115:
                rate = 0.0
            t = min(times[-1], t + rate * min(0.0075, now - last))
            last = now
            while i + 1 < len(times) - 1 and times[i + 1] < t:
                i += 1
            a = (t - times[i]) / (times[i + 1] - times[i])
            last_goal = (1 - a) * positions[i] + a * positions[i + 1]
            stamp = time.monotonic()
            command(last_goal)
            history.append((stamp, last_goal))
            trace.append((stamp, *q[sl], t, lag, rate, lead))
            deadline += PERIOD
            if deadline < stamp + 0.0025:
                deadline = stamp + PERIOD
        print(
            "\n".join("tick " + " ".join(map(str, row)) for row in trace),
            file=tracefile,
            flush=True,
        )

    tracefile = e.enter_context((root / "logs/ticks.log").open("a"))

    def log(*args):
        print(time.time(), *args, flush=True)

    def grip(v):
        key = side.lower() + "_gripper"
        g = state(key)[0][0]
        log("grip", side, g, v)

        def check():
            sess.check()
            if stopping.is_set():
                raise RuntimeError("stop")

        origin = max(g, 0)
        travel = v - origin

        def send(f):
            x = origin + travel * f
            if (
                cfg.get("desktop_workcell")
                and abs(travel) > 0.31
                and abs(state(key)[0][0] - x) > 0.15
            ):
                raise RuntimeError("Check jaw tracking")
            sdk.execute(
                side + "GripperController",
                "SetPosition",
                sdk.message("xr.sdk.GripperPosition", position=float(x)),
            )

        actuate(send, check, travel=travel, console=standby)
        a = state(key)[0][0]
        log("gap", a)
        if v > g and abs(a - v) > 0.04:
            raise RuntimeError("open incomplete")
        if v < 0.02 and a > 0.115:
            raise RuntimeError("close incomplete")
        return a

    def official_mode9_home():
        command = [
            "docker",
            "exec",
            "-i",
            cfg["containers"]["tools"],
            "bash",
            "-lc",
            "source /opt/xr/bot/setup.bash && ros2 service call "
            "/realtime_controller_manager/switch_controller_mode "
            'protocol/srv/SwitchControllerMode "{mode: 9}"',
        ]
        result = subprocess.run(command, text=True, capture_output=True, timeout=90)
        if result.returncode or "status=1" not in result.stdout:
            raise RuntimeError("官方 Mode 9 回零失败: " + result.stderr[-300:])
        command[-1] = (
            "source /opt/xr/bot/setup.bash && ros2 service call "
            "/realtime_controller_manager/switch_controller_mode "
            'protocol/srv/SwitchControllerMode "{mode: 1}"'
        )
        result = subprocess.run(command, text=True, capture_output=True, timeout=30)
        if result.returncode or "status=1" not in result.stdout:
            raise RuntimeError("官方 Mode 1 切回失败: " + result.stderr[-300:])
        log("home_confirmed", safe().tolist())

    def execute(plan):
        global sl, side, j
        j = plan["arm"]
        sl = slice(6 * j, 6 * j + 6)
        side = ["Left", "Right"][j]
        start = safe()
        if max(abs(start - plan["start"])) >= 0.035:
            raise RuntimeError("Arm position differs from planned start")
        q = start[sl]
        desktop = cfg.get("desktop_workcell", False)
        gripper = gaps() if desktop else None
        initial_grip = gripper.copy() if desktop else None
        grip_audit = [gripper.tolist()] if desktop else None
        audit = [start.tolist()] if desktop else []
        parts = []
        seen = set()
        for name, steps in plan["parts"]:
            if name == "mode9_home":
                parts.append((name, steps))
                continue
            if name == "home":
                raise ValueError("Mode 9 disabled")
            if isinstance(steps, list):
                p = path(q, steps, cfg["arms"][side.lower()], cfg["motion"])
                q = p[-1]
                a = np.tile(start, (len(p), 1))
                a[:, sl] = p
                for row in a if desktop else [*a[::6], a[-1]]:
                    if desktop:
                        audit.append(row.tolist())
                        grip_audit.append(gripper.tolist())
                        continue
                    k = tuple(row.round(5))
                    if k not in seen:
                        audit.append(row.tolist())
                        seen.add(k)
                steps = np.c_[np.arange(len(p)) / HZ, a]
            elif desktop and name != "home":
                pose = start.copy()
                pose[sl] = q
                for sample in np.linspace(
                    gripper[j],
                    steps,
                    1 + max(1, int(np.ceil(abs(steps - gripper[j]) / 0.003))),
                )[1:]:
                    gripper[j] = sample
                    audit.append(pose.tolist())
                    grip_audit.append(gripper.tolist())
            parts.append((name, steps))
        if desktop and not any(name == "mode9_home" for name, _ in parts):
            from src.robots.desktop.workcell import audit as audit_path

            (checks.audit if checks else audit_path)(cfg, start, audit, grip_audit)
            if max(abs(initial_grip - gaps())) > 0.008:
                raise RuntimeError("Gripper changed during validation")
        elif audit:
            subprocess.run(
                [
                    "docker",
                    "exec",
                    "-i",
                    cfg["containers"]["tools"],
                    "bash",
                    "-lc",
                    'source /opt/ros/jazzy/setup.bash; source /opt/xr/core/install/setup.bash; exec python3 -c "$1"',
                    "check",
                    (Path(__file__).with_name("check_path.py")).read_text(),
                ],
                input=json.dumps(
                    dict(
                        left_start=start[:6].tolist(),
                        right_start=start[6:].tolist(),
                        positions=audit,
                        arms=cfg["arms"],
                    )
                ),
                text=True,
                check=True,
                timeout=50,
            )
        final_status = status(sdk)
        if (
            stopping.is_set()
            or max(abs(start - safe())) > 0.008
            or final_status["safety"]["emergency_stop_active"] is not False
            or (
                standby
                and (
                    final_status["execution"]["operation_mode"] != "sdk"
                    or final_status["safety"]["fault_alerts"]
                )
            )
        ):
            raise RuntimeError(
                "Arm moved during path validation or emergency stop active"
            )
        log("begin", plan["name"], start.tolist())
        for name, p in parts:
            log("action", name)
            if name == "mode9_home":
                official_mode9_home()
                return True
            if isinstance(p, np.ndarray):
                if max(abs(safe() - p[0, 1:])) > 0.036:
                    raise RuntimeError("start deviation")
                play(p)
                for _ in range(50):
                    if max(abs(safe() - p[-1, 1:])) < 0.018:
                        break
                    command(p[-1, 1:])
                    time.sleep(PERIOD)
                if max(abs(safe() - p[-1, 1:])) > 0.032:
                    raise RuntimeError("endpoint")
                log("pose", name, safe().tolist(), logged_gaps())
            else:
                try:
                    a = grip(p)
                    if name == "clamp" and not 0.025 < a < 0.115:
                        raise RuntimeError("grip needs inspection")
                except (
                    RuntimeError,
                    ValueError,
                    KeyError,
                    grpc.RpcError,
                    TimeoutError,
                ) as exc:
                    # Do not run a dependent lift after an unconfirmed grasp.
                    sess.check()
                    if (
                        stopping.is_set()
                        or status(sdk)["safety"]["emergency_stop_active"] is not False
                    ):
                        raise
                    log("WARNING", side, name, exc)
                    log("incomplete", plan["name"], name)
                    return False
        log("end", plan["name"])

    import secrets

    while not stopping.is_set():
        token = secrets.token_hex(12)
        log("ready", safe().tolist(), token)
        # stdin closes with the SSH session. Never read stale commands from disk.
        while not stopping.is_set() and not select.select([sys.stdin], [], [], 1)[0]:
            sess.check()
        if stopping.is_set():
            break
        line = sys.stdin.readline()
        if not line or line.strip() == "exit":
            break
        if standby and line.strip() == "refresh":
            sess.check()
            # Refresh only issues a fresh token. execute() checks the
            # emergency stop after the complete path audit on every command.
            if control_config_changed():
                raise RuntimeError("Configuration changed")
            if not required_controllers() <= active_controllers():
                raise RuntimeError("Controllers inactive")
            continue
        plan = json.loads(line)
        if (
            stopping.is_set()
            or plan.get("token") != token
            or plan.get("reference_only", False)
        ):
            raise RuntimeError("Wrong request token or archived trajectory")
        validate(plan, cfg)
        sess.check()
        if execute(plan):
            break
