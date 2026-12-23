from settings import container, profile
"""Host-side cache for one container ROS subscriber, shared by both arms."""
import json
from pathlib import Path
import subprocess
import threading
import time

ROOT = Path(__file__).resolve().parent
_lock = threading.Lock()
_worker = None


class Feedback:
    def __init__(self):
        self.condition = threading.Condition()
        self.samples = {}
        self.error = None
        self.references = 0
        self.closed = False
        (ROOT.parent / "logs").mkdir(parents=True, exist_ok=True)
        self.log = (ROOT.parent / "logs" / "feedback.stderr.log").open("a")
        self.process = subprocess.Popen(["docker", "exec", "-i", container(profile(), "sdk"),
            "/opt/xr/setup_env.sh", "python3", "-u", "-c", (ROOT / "ros_feedback.py").read_text()],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=self.log, text=True,
            start_new_session=True)
        self.thread = threading.Thread(target=self.receive, daemon=True)
        self.thread.start()

    def receive(self):
        try:
            for line in self.process.stdout:
                if not line.startswith("{"):
                    continue
                state = json.loads(line)
                with self.condition:
                    self.samples[state["topic"]] = (state, time.monotonic())
                    self.condition.notify_all()
        except Exception as error:
            self.error = error
        finally:
            if not self.closed:
                self.error = self.error or RuntimeError("ROS feedback worker exited")
            with self.condition:
                self.condition.notify_all()

    def read(self, topic, wait=0):
        with self.condition:
            deadline = time.monotonic() + max(0, wait)
            while True:
                if self.error:
                    raise RuntimeError(f"ROS feedback failed: {self.error}; see feedback.stderr.log")
                sample = self.samples.get(topic)
                if sample is not None:
                    state, received = sample
                    source_age = time.time() - state['stamp']
                    if time.monotonic()-received <= .2 and -.1 <= source_age < .2:
                        return state
                remaining = deadline-time.monotonic()
                if remaining <= 0:
                    if sample is None:
                        raise RuntimeError(f'No feedback from {topic}')
                    raise RuntimeError(f'Stale feedback from {topic}: {source_age:.3f}s')
                # Startup's wait=8 means wait for a FRESH sample, not merely
                # any queued sample. Runtime reads keep wait=0 and fail closed.
                self.condition.wait(remaining)

    def close(self):
        self.closed = True
        # stdin EOF also terminates the process inside the container, not only docker CLI.
        self.process.stdin.close()
        try:
            self.process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            self.process.terminate()
            self.process.wait(timeout=3)
        self.thread.join(timeout=2)
        self.process.stdout.close()
        self.log.close()


class JointStream:
    def __init__(self, sdk, topic, *, wait_initial=True):
        global _worker
        self.topic = topic
        self.closed = False
        with _lock:
            if _worker is None:
                _worker = Feedback()
            self.worker = _worker
            self.worker.references += 1
        try:
            if wait_initial:
                self.worker.read(topic, wait=8)
        except Exception:
            self.close()
            raise

    @property
    def latest(self):
        with self.worker.condition:
            return self.worker.samples.get(self.topic)

    def read(self, wait=0):
        return self.worker.read(self.topic, wait=wait)

    def close(self):
        global _worker
        with _lock:
            if self.closed:
                return
            self.closed = True
            self.worker.references -= 1
            if not self.worker.references:
                self.worker.close()
                if _worker is self.worker:
                    _worker = None


class PoseStream(JointStream):
    """Fresh native end-pose samples from the same topic as SDK GetEndPose."""
    def __init__(self, sdk, side):
        if side not in ('left', 'right'):
            raise ValueError('Expected left or right')
        self.side = side
        super().__init__(sdk, f'/{side}_arm/end_pose')

    def read(self, wait=.1):
        import numpy as np
        from scipy.spatial.transform import Rotation
        sample = super().read(wait=wait)
        if sample.get('frame') != self.side + '_arm_neutral':
            raise RuntimeError('Unexpected end-pose frame: ' + str(sample.get('frame')))
        position = np.asarray(sample['position'], dtype=float)
        orientation = np.asarray(sample['orientation'], dtype=float)
        if (position.shape != (3,) or orientation.shape != (4,) or
                not np.isfinite(position).all() or not np.isfinite(orientation).all() or
                abs(np.linalg.norm(orientation)-1) > .001):
            raise ValueError('Invalid native end-pose sample: ' + self.side)
        return np.r_[position, Rotation.from_quat(orientation).as_euler('xyz')]
