"""Manufacturer SDK ownership heartbeat and explicit native end-pose session."""
import threading
import uuid
from .quanta_sdk import SDK


class Session:
    def __init__(self):
        self.sdk = SDK()
        self.client_id = 'wallx-quanta-' + uuid.uuid4().hex
        self.stop = threading.Event()
        self.error = None
        self.thread = None

    def beat(self):
        result = self.sdk.call('State', 'HeartBeat', 'xr.sdk.HeartBeatResponse',
            self.sdk.message('xr.sdk.HeartBeatRequest', client_id=self.client_id), timeout=1)
        if not result.success:
            raise RuntimeError('Manufacturer SDK refused heartbeat')

    def __enter__(self):
        try:
            self.beat()
            self.thread = threading.Thread(target=self._run, daemon=True)
            self.thread.start()
            result = self.sdk.call('System', 'SetWorkMode', 'xr.sdk.ExecutionResult',
                self.sdk.message('xr.sdk.RobotModeParam', mode=3), timeout=10)
            self._check(result, 'SDK work mode')
            result = self.sdk.call('RobotControl', 'SetManipulatorControlMode', 'xr.sdk.ExecutionResult',
                self.sdk.message('xr.sdk.ManipulatorControlModeParam', mode=0), timeout=10)
            self._check(result, 'end-pose control mode')
            self.check()
            return self
        except Exception:
            self.close()
            raise

    @staticmethod
    def _check(result, action):
        if not result.is_success or result.error_code:
            raise RuntimeError(f'SDK refused {action}: {result.error_code} {result.error_message}')

    def _run(self):
        while not self.stop.wait(.25):
            try:
                self.beat()
            except Exception as error:
                self.error = error
                return

    def check(self):
        if self.error:
            raise RuntimeError(f'SDK heartbeat failed: {self.error}')

    def close(self):
        self.stop.set()
        if self.thread is not None:
            self.thread.join(timeout=2)
        self.sdk.close()
        # The manufacturer's no-active-client watchdog ends SDK mode after heartbeat loss.

    def __exit__(self, *args):
        self.close()
