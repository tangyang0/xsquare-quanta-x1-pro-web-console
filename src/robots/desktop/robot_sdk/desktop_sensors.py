"""Short-lived, read-only desktop ROS probe. Run inside the tools container."""

import base64
import json
import sys
import tempfile
import time
from pathlib import Path
from xml.etree import ElementTree as ET

import rclpy
import yaml
from controller_manager_msgs.srv import ListControllers
from diagnostic_msgs.msg import DiagnosticArray
from moveit.core.robot_model import RobotModel
from moveit.core.robot_state import RobotState
from moveit_msgs.srv import GetStateValidity
from protocol.msg import DomainEnum, MotionUnitEnum, StatusCode
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image, JointState
from std_msgs.msg import String


def read_service(node, service, name, request):
    client = node.create_client(service, name)
    if not client.wait_for_service(timeout_sec=1.5):
        return None
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=2)
    return future.result() if future.done() else None


def observe(cameras, photos, endpoint):
    rclpy.init()
    node = rclpy.create_node("quanta_desktop_read_only")
    frames = {}
    # SHM desktop hardware reports through DiagnosticArray and StatusCode.
    units = {
        MotionUnitEnum.LEFT_ARM: "left_arm",
        MotionUnitEnum.RIGHT_ARM: "right_arm",
        MotionUnitEnum.LEFT_RM_GRIPPER: "left_gripper",
        MotionUnitEnum.RIGHT_RM_GRIPPER: "right_gripper",
    }
    motors = {}
    states_seen = {}

    def unit_status(msg):
        if msg.domain == DomainEnum.MOTION and msg.unit in units:
            states_seen[units[msg.unit]] = [int(msg.state_code), len(msg.error_code)]

    def diagnostic(msg):
        for item in msg.status:
            if not item.name.endswith(": Motor Status"):
                continue
            name = item.name.split(":")[0].replace("_arm_gripper", "_gripper")
            if name not in units.values():
                continue
            codes = [int(x.value) for x in item.values if x.key.endswith("_error_code")]
            motors[name] = [
                int.from_bytes(item.level, "little")
                if isinstance(item.level, bytes)
                else int(item.level),
                codes,
            ]

    samples = {}
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

    def receive(key, msg):
        if key != "model":
            stamp = msg.header.stamp
            age = time.time() - (stamp.sec + stamp.nanosec * 1e-9)
            if not -0.1 <= age < (0.2 if key == "joints" else 1.0):
                return
        if key in cameras:
            raw = bytes(msg.data).rstrip(b"\x00")
            if not (raw.startswith(b"\xff\xd8") and raw.endswith(b"\xff\xd9")):
                return
            frames[key] = base64.b64encode(raw).decode() if photos else len(raw)
        elif key == "depth":
            if msg.width and msg.height and len(msg.data) == msg.step * msg.height:
                frames[key] = [msg.width, msg.height, msg.encoding]
        else:
            samples[key] = msg

    try:
        node.create_subscription(
            DiagnosticArray, "/diagnostics", diagnostic, qos_profile_sensor_data
        )
        node.create_subscription(
            StatusCode, "/application/status_code", unit_status, qos_profile_sensor_data
        )
        for key, topic in cameras.items():
            node.create_subscription(
                CompressedImage,
                topic,
                lambda msg, k=key: receive(k, msg),
                qos_profile_sensor_data,
            )
        node.create_subscription(
            Image,
            "/camera_head_front/depth/image_raw",
            lambda msg: receive("depth", msg),
            qos_profile_sensor_data,
        )
        node.create_subscription(
            String,
            "/planning_robot_description",
            lambda msg: receive("model", msg),
            latched,
        )
        node.create_subscription(
            JointState,
            "/joint_states",
            lambda msg: receive("joints", msg),
            qos_profile_sensor_data,
        )
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if (
                len(samples) == 2
                and len(frames) == len(cameras) + 1
                and len(motors) == 4
                and len(states_seen) == 4
            ):
                break
        if "joints" not in samples or "model" not in samples:
            raise RuntimeError("Missing /joint_states or /planning_robot_description")
        controllers = read_service(
            node,
            ListControllers,
            "/controller_manager/list_controllers",
            ListControllers.Request(),
        )
        msg = samples["joints"]
        age = time.time() - (msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
        if not -0.1 <= age < 0.2 or len(set(msg.name)) != len(msg.name):
            raise RuntimeError("Stale or ambiguous joint feedback")
        request = GetStateValidity.Request()
        request.robot_state.joint_state = msg
        response = read_service(node, GetStateValidity, endpoint, request)
        service = None if response is None else response.valid
        states = (
            {}
            if controllers is None
            else {v.name: v.state for v in controllers.controller}
        )
        health = {
            "motors": motors,
            "units": states_seen,
            "motor_publishers": {
                key: node.count_publishers("/" + key + "/joint_motor_status")
                for key in units.values()
            },
        }
        return (
            health,
            frames,
            service,
            states,
            samples["model"].data,
            dict(zip(msg.name, msg.position, strict=True)),
        )
    finally:
        node.destroy_node()
        rclpy.shutdown()


def model_feedback(xml, joints, mounts):
    """Return FK and joint limits. The workcell service already checks collisions."""
    root = ET.fromstring(xml)
    if root.get("name") != "desktop_robot":
        raise ValueError("Unexpected planning model")
    if mounts:
        for side in ("left", "right"):
            connector = root.find(f"joint[@name='{side}_arm_connector']/origin")
            connector.set("xyz", " ".join(map(str, mounts[side]["mount_xyz"])))
            connector.set("rpy", " ".join(map(str, mounts[side]["base_rpy"])))
        xml = ET.tostring(root, encoding="unicode")
    required = {
        j.get("name")
        for j in root.findall("joint")
        if j.get("type") != "fixed" and j.find("mimic") is None
    }
    if required != joints.keys():
        raise ValueError(f"Planning joints differ: {required ^ joints.keys()}")
    srdf = "/opt/xr/bot/desktop_moveit_config/share/desktop_moveit_config/config/desktop_robot.srdf"
    with tempfile.NamedTemporaryFile("w", suffix=".urdf") as file:
        file.write(xml)
        file.flush()
        model = RobotModel(file.name, srdf)
    state = RobotState(model)
    state.set_to_default_values()
    state.joint_positions = joints
    state.update()
    links = {
        s: state.get_global_link_transform(s + "_arm_link6").tolist()
        for s in ("left", "right")
    }
    limits = {
        j.get("name"): [float(j.find("limit").get(k)) for k in ("lower", "upper")]
        for j in root.findall("joint")
        if j.get("name") in required
    }
    return {
        "link6": links,
        "limits": limits,
        "joints": joints,
    }


def main():
    request = json.load(sys.stdin)
    health, frames, service, controllers, xml, joints = observe(
        request["cameras"], request["photos"], request["endpoint"]
    )
    calibration = Path("/opt/xr/config/calibration")
    tcp = yaml.safe_load((calibration / "gripper_tcp.yaml").read_text())
    if not request["serial"] or tcp["robot_sn"] != request["serial"]:
        raise RuntimeError("TCP calibration serial mismatch")
    # Camera calibration is optional for joint diagnostics.
    try:
        external = yaml.safe_load(
            (calibration / tcp["robot_sn"] / "external_params.yaml").read_text()
        )
        head_flag = external["topic list"]["head_front_RGBD_camera"]["calibration_flag"]
    except (OSError, KeyError, TypeError, yaml.YAMLError):
        head_flag = None
    result = model_feedback(xml, joints, request["mounts"])
    result.update(
        **health,
        frames=frames,
        service=service,
        controllers=controllers,
        head_flag=head_flag,
        tool_xyz=[tcp["tcp_offset"][axis] for axis in "xyz"],
    )
    print(json.dumps(result, allow_nan=False))


if __name__ == "__main__":
    main()
