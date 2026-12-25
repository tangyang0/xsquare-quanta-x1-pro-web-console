"""Host-side cache for one container ROS subscriber, shared by both arms."""

import json
import subprocess
import threading
import time

from src.core.paths import ROOT


class Feedback:
    def __init__(self, source, container, max_age=0.2, *, detached=False):
        self.max_age = max_age
        self.condition = threading.Condition()
        self.samples = {}
        self.error = None
        self.references = 0
        self.closed = False
        (ROOT / "logs").mkdir(parents=True, exist_ok=True)
        self.log = (ROOT / "logs" / "feedback.stderr.log").open("a")
        self.process = subprocess.Popen(
            [
                "docker",
                "exec",
                "-i",
                container,
                "/opt/xr/setup_env.sh",
                "python3",
                "-u",
                "-c",
                source.read_text(),
            ],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=self.log,
            text=True,
            start_new_session=detached,
        )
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
                    raise RuntimeError(
                        f"ROS feedback failed: {self.error}; see feedback.stderr.log"
                    )
                sample = self.samples.get(topic)
                if sample is not None:
                    state, received = sample
                    source_age = time.time() - state["stamp"]
                    if (
                        time.monotonic() - received <= self.max_age
                        and -0.1 <= source_age < self.max_age
                    ):
                        return state
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    if sample is None:
                        raise RuntimeError(f"No feedback from {topic}")
                    raise RuntimeError(
                        f"Stale feedback from {topic}: {source_age:.3f}s"
                    )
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


class StreamPool:
    """Keep one subscription per adapter and release it with the last reader."""

    def __init__(self, factory):
        self.lock = threading.Lock()
        self.worker = None
        self.factory = factory

    def acquire(self):
        with self.lock:
            if self.worker is None:
                self.worker = self.factory()
            self.worker.references += 1
            return self.worker

    def release(self, stream):
        with self.lock:
            if stream.closed:
                return
            stream.closed = True
            self.worker.references -= 1
            if not self.worker.references:
                self.worker.close()
                self.worker = None


class JointStream:
    pool: StreamPool

    def __init__(self, sdk, topic, *, wait_initial=True):
        self.topic = topic
        self.closed = False
        self.worker = self.pool.acquire()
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
        self.pool.release(self)
