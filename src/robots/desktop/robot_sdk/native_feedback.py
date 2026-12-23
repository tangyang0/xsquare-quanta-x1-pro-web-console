"""Desktop subscription settings."""

from pathlib import Path
from src.core import feedback
from src.robots.desktop.settings import container, profile


class Feedback(feedback.Feedback):
    def __init__(self):
        super().__init__(
            Path(__file__).with_name("ros_feedback.py"),
            container(profile(), "sdk"),
            detached=True,
        )


class JointStream(feedback.JointStream):
    pool = feedback.StreamPool(Feedback)


class PoseStream(JointStream):
    """Fresh native end-pose samples from the same topic as SDK GetEndPose."""

    def __init__(self, sdk, side):
        if side not in ("left", "right"):
            raise ValueError("Expected left or right")
        self.side = side
        super().__init__(sdk, f"/{side}_arm/end_pose")

    def read(self, wait=0.1):
        import numpy as np
        from scipy.spatial.transform import Rotation

        sample = super().read(wait=wait)
        if sample.get("frame") != self.side + "_arm_neutral":
            raise RuntimeError("Unexpected end-pose frame: " + str(sample.get("frame")))
        position = np.asarray(sample["position"], dtype=float)
        orientation = np.asarray(sample["orientation"], dtype=float)
        if (
            position.shape != (3,)
            or orientation.shape != (4,)
            or not np.isfinite(position).all()
            or not np.isfinite(orientation).all()
            or abs(np.linalg.norm(orientation) - 1) > 0.001
        ):
            raise ValueError("Invalid native end-pose sample: " + self.side)
        return np.r_[position, Rotation.from_quat(orientation).as_euler("xyz")]
