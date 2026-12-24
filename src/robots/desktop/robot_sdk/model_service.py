"""Read-only MoveIt services. Workcell adds live feedback and full mesh envelopes."""

import fcntl
import json
import math
import os
import sys
import tempfile
import time
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np


def closed_sample(value, observed, reference):
    """Match a measured closed encoder value within one count, never a target alone."""
    step = 0.000382
    return (
        reference is not None
        and -0.006 <= reference < 0
        and value < 0 and observed < 0
        and abs(value - reference) <= step
        and abs(observed - reference) <= step
        and abs(value - observed) <= step
    )


def box_array(boxes):
    """Explicitly empty scenes have zero (center, size) pairs."""
    if not isinstance(boxes, dict):
        raise ValueError("Expected named workcell obstacles")
    if not boxes:
        return np.empty((0, 2, 3), dtype=float)
    raw = np.asarray(list(boxes.values()), dtype=float)
    if raw.shape != (len(boxes), 2, 3) or not np.isfinite(raw).all() or np.any(raw[:, 1] <= 0):
        raise ValueError("Invalid workcell obstacle")
    return raw


def distinct_boxes(boxes):
    """Keep the same occupied volume, omitting solids already inside another."""
    kept = {}
    for name, (center, size) in boxes.items():
        half = np.asarray(size) / 2
        low, high = center - half, center + half
        for other, (pos, dims) in boxes.items():
            if name == other:
                continue
            radius = np.asarray(dims) / 2
            lo, hi = pos - radius, pos + radius
            if np.all(lo <= low) and np.all(hi >= high):
                if np.any(lo < low) or np.any(hi > high) or other in kept:
                    break
        else:
            kept[name] = boxes[name]
    return kept


def finger_clear(vertices, rotation, translation, pos, size, margin):
    """World bounds of all actual vertices enclose the full triangle mesh."""
    world = vertices @ rotation.T + translation
    lo, hi = world.min(axis=0), world.max(axis=0)
    gap = np.maximum(lo - (pos + size / 2), (pos - size / 2) - hi)
    return np.isfinite(gap).all() and np.any(gap > margin)


class Model:
    def __init__(self, xml, workcell):
        from ament_index_python.packages import get_package_share_directory
        from geometry_msgs.msg import Pose
        from moveit.core.planning_scene import PlanningScene
        from moveit.core.robot_model import RobotModel
        from moveit_msgs.msg import CollisionObject
        from shape_msgs.msg import SolidPrimitive

        root = ET.fromstring(xml)
        if root.get("name") != "desktop_robot":
            raise ValueError("Wrong robot")
        if workcell:
            for side in ("left", "right"):
                mount = workcell["arms"][side]
                connector = root.find(f"joint[@name='{side}_arm_connector']/origin")
                connector.set("xyz", " ".join(map(str, mount["mount_xyz"])))
                connector.set("rpy", " ".join(map(str, mount["base_rpy"])))
            xml = ET.tostring(root, encoding="unicode")
        self.envelopes = {}
        self.finger_boxes = {}
        self.finger_vertices = {}
        self.feedback = None
        self.closed_readings = workcell.get("closed_encoder_rad", {})
        box_array(workcell["boxes"])
        boxes = distinct_boxes(workcell["boxes"])
        self.obstacles = box_array(boxes)
        # Use a second, conservative envelope from every slave-arm visual STL.
        # Includes the camera and wrist meshes omitted in the factory collision model.
        for link in root.findall("link"):
            name = link.get("name")
            if not name.startswith(("left_arm_", "right_arm_")):
                continue
            for mesh in link.findall("visual/geometry/mesh"):
                origin = link.find("visual/origin")
                if mesh.get("scale") or any(
                    float(x) for k in ("xyz", "rpy") for x in origin.get(k).split()
                ):
                    raise ValueError("Unexpected mesh transform")
                pkg, sub = mesh.get("filename").removeprefix("package://").split("/", 1)
                path = Path(get_package_share_directory(pkg)) / sub
                triangles = np.fromfile(
                    path,
                    dtype=np.dtype(
                        [
                            ("normal", "<f4", 3),
                            ("vertices", "<f4", (3, 3)),
                            ("attr", "<u2"),
                        ]
                    ),
                    offset=84,
                )
                vertices = triangles["vertices"].reshape(-1, 3)
                if (
                    len(triangles) * 50 + 84 != path.stat().st_size
                    or not np.isfinite(vertices).all()
                    or name in self.envelopes
                    or not 0.001 < np.max(np.abs(vertices)) < 1
                ):
                    raise ValueError("Invalid STL geometry")
                if name.endswith(("_gripper_left_link", "_gripper_right_link")):
                    # Partition by centroid, enclose all three vertices of each face.
                    self.finger_vertices[name] = np.unique(vertices, axis=0).astype(float)
                    faces = triangles["vertices"].astype(float)
                    cells = np.floor(faces.mean(axis=1) / 0.01)
                    keys, ids = np.unique(cells, axis=0, return_inverse=True)
                    lower = np.full(keys.shape, np.inf)
                    upper = np.full(keys.shape, -np.inf)
                    np.minimum.at(lower, ids.ravel(), faces.min(axis=1))
                    np.maximum.at(upper, ids.ravel(), faces.max(axis=1))
                    self.finger_boxes[name] = ((lower + upper) / 2, (upper - lower) / 2)
                lo, hi = vertices.min(axis=0), vertices.max(axis=0)
                self.envelopes[name] = ((hi + lo) / 2, (hi - lo) / 2)
        if len(self.envelopes) != 22:
            raise ValueError("Unexpected desktop mesh inventory")
        self.limits = {
            j.get("name"): tuple(
                float(j.find("limit").get(k)) for k in ("lower", "upper")
            )
            for j in root.findall("joint")
            if j.get("type") != "fixed" and j.find("mimic") is None
        }
        srdf = "/opt/xr/bot/desktop_moveit_config/share/desktop_moveit_config/config/desktop_robot.srdf"
        with tempfile.NamedTemporaryFile("w", suffix=".urdf") as f:
            f.write(xml)
            f.flush()
            self.robot = RobotModel(f.name, srdf)
        self.scene = PlanningScene(self.robot)
        if workcell:
            for name, (pos, size) in boxes.items():
                box = CollisionObject()
                box.id = name
                box.header.frame_id = self.robot.model_frame
                box.pose.orientation.w = 1.0
                shape = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=size)
                pose = Pose()
                pose.position.x, pose.position.y, pose.position.z = pos
                pose.orientation.w = 1.0
                box.primitives = [shape]
                box.primitive_poses = [pose]
                box.operation = CollisionObject.ADD
                self.scene.apply_collision_object(box)
            if {
                o.id for o in self.scene.planning_scene_message.world.collision_objects
            } != set(boxes):
                raise RuntimeError("Missing scene objects")

    def on_joints(self, msg):
        self.feedback = msg

    def fresh(self, q):
        msg = self.feedback
        if (
            msg is None
            or len(msg.name) != len(self.limits)
            or set(msg.name) != self.limits.keys()
        ):
            return False
        now = time.time()
        if not (
            -0.1 <= now - (msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
            < 0.2
        ):
            return False
        if len(msg.position) != len(msg.name) or not np.isfinite(msg.position).all():
            return False
        return all(
            abs(q[n] - v) <= 0.008
            for n, v in zip(msg.name, msg.position)
            if n.startswith("master_")
        )

    def clear(self, state):
        for name, (center, half) in self.envelopes.items():
            transform = state.get_global_link_transform(name)
            rotation = transform[:3, :3]
            xyz = rotation @ center + transform[:3, 3]
            bounds = np.abs(rotation) @ half
            margin = 0.0 if name.endswith("_arm_base_link") else 0.015
            gap = np.abs(self.obstacles[:, 0] - xyz) - self.obstacles[:, 1] / 2 - bounds
            if not np.isfinite(gap).all():
                return False
            nearby = self.obstacles[gap.max(axis=1) <= margin]
            if not len(nearby):
                continue
            if name not in self.finger_boxes:
                return False
            centers, halves = self.finger_boxes[name]
            world = centers @ rotation.T + transform[:3, 3]
            radii = halves @ np.abs(rotation).T
            for pos, size in nearby:
                separation = np.abs(world - pos) - size / 2 - radii
                if not np.isfinite(separation).all():
                    return False
                # A rotated cell can protrude beyond the mesh. Only reject
                # if both independent, enclosing bounds fail to prove clearance.
                if (separation.max(axis=1) <= margin).any() and not finger_clear(
                    self.finger_vertices[name], rotation, transform[:3, 3], pos, size, margin
                ):
                    return False
        return True

    def workcell(self, req, res):
        from moveit.core.robot_state import RobotState

        res.valid = False
        state = req.robot_state
        js = state.joint_state
        if (
            req.group_name
            or state.is_diff
            or state.attached_collision_objects
            or state.multi_dof_joint_state.joint_names
            or req.constraints != type(req.constraints)()
            or len(js.name) != len(self.limits)
            or len(js.position) != len(self.limits)
            or set(js.name) != self.limits.keys()
        ):
            return res
        q = dict(zip(js.name, js.position))
        # Closed feedback observed down to -0.001717 rad on this station.
        # Map only measured near-zero undershoot to the closed mesh pose.
        if self.feedback is not None:
            live = dict(zip(self.feedback.name, self.feedback.position))
            for key in ("left_arm_gripper", "right_arm_gripper"):
                # One encoder step (0.00038147 rad) can separate two
                # consecutive measurements of the same closed jaws.
                observed = live.get(key, math.inf)
                if (
                    -0.002 <= q[key] < 0
                    and -0.002 <= observed <= 0.0002
                    and abs(q[key] - observed) <= 0.000382
                ) or closed_sample(q[key], observed, self.closed_readings.get(key)):
                    q[key] = 0.0
        if any(
            not math.isfinite(q[n]) or not lo <= q[n] <= hi
            for n, (lo, hi) in self.limits.items()
        ):
            return res
        try:
            if not self.fresh(q):
                return res
            s = RobotState(self.robot)
            s.set_to_default_values()
            s.joint_positions = q
            s.update()
            res.valid = bool(self.scene.is_state_valid(s, "", False) and self.clear(s))
        except (RuntimeError, ValueError, TypeError) as error:
            print(error, flush=True)
        return res


def main():
    import rclpy
    from moveit_msgs.srv import GetStateValidity
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String

    path = Path("/tmp/xsquare_console_model.pid")
    with path.open("a+") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        lock.truncate(0)
        lock.write(str(os.getpid()))
        lock.flush()
        rclpy.init()
        node = rclpy.create_node("xsquare_console_model_only")
        current = []

        def update(msg):
            if current:
                if msg.data != current[0]:
                    raise RuntimeError("Robot description changed")
                return
            if sys.argv[2] in dict(node.get_service_names_and_types()):
                raise RuntimeError("Duplicate model service")
            model = Model(msg.data, json.loads(sys.argv[1]))
            node.create_subscription(
                JointState, "/joint_states", model.on_joints, qos_profile_sensor_data
            )
            node.create_service(GetStateValidity, sys.argv[2], model.workcell)
            current.append(msg.data)
            print("Ready", sys.argv[2], flush=True)

        node.create_subscription(
            String,
            "/planning_robot_description",
            update,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
            lock.truncate(0)


if __name__ == "__main__":
    main()
