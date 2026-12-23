"""EX001 subscription settings."""
from src.core import feedback
from src.core.paths import WHEELED


class Feedback(feedback.Feedback):
    def __init__(self, source_file="ros_feedback.py", max_age=.2):
        super().__init__(WHEELED / source_file, "ex001-sdk_server-1", max_age)


class JointStream(feedback.JointStream):
    pool = feedback.StreamPool(Feedback)
