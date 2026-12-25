"""Contain SDK 1.0.2 read cancellations without relaxing caller timeouts.

This is a client-side workaround, not a repair of the vendor's reactor lifetime.
Only read-only calls use this helper. Motion, heartbeat and stop methods retain
their existing transport. Timed-out reads are discarded, never replayed.
"""

import threading


class ReadOnlyCalls:
    def __init__(self, channel, timeout_error=TimeoutError):
        self.channel = channel
        self.timeout_error = timeout_error
        self.lock = threading.RLock()
        self.pending = {}
        self.closing = False
        self.drain_thread = None

    @property
    def pending_keys(self):
        with self.lock:
            return sorted(self.pending)

    def call(self, key, rpc, request, timeout):
        with self.lock:
            if self.closing:
                raise RuntimeError("Read-only SDK transport is closing")
            if key in self.pending:
                raise TimeoutError(f"{key}: previous read still pending; no duplicate sent")
            # Deliberately no wire deadline: cancellation triggers a known SDK
            # lifetime defect. The caller's local wait below stays bounded.
            future = rpc.future(request)
            self.pending[key] = future

        def finished(value):
            with self.lock:
                if self.pending.get(key) is value:
                    self.pending.pop(key)

        future.add_done_callback(finished)
        try:
            return future.result(timeout=timeout)
        except self.timeout_error:
            raise TimeoutError(
                f"{key}: local read timeout; pending RPC retained without cancellation"
            ) from None

    def close(self):
        with self.lock:
            if self.closing:
                return
            self.closing = True
            pending = list(self.pending.values())
        if not pending:
            self.channel.close()
            return

        def drain():
            for future in pending:
                try:
                    future.result()
                except Exception:
                    pass
            self.channel.close()

        # A normal console shutdown must not cancel outstanding read callbacks.
        self.drain_thread = threading.Thread(target=drain, name="sdk-read-drain", daemon=False)
        self.drain_thread.start()
