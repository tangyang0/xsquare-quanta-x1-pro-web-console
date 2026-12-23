"""Quanta SDK transport. Descriptors are exported from this robot's SDK reflection.

Construction, subscriptions and close never change the robot's work/control mode.
"""

from src.core.paths import ROOT

from src.core.sdk import SDKTransport
from google.protobuf import descriptor_pb2


def warn_gripper_status(status):
    """Report gripper errors already present in the SDK status without polling."""
    health = status.get("health")
    if isinstance(health, dict):
        for key, value in health.items():
            state = value.get("status") if isinstance(value, dict) else value
            if "gripper" in key.lower() and str(state).lower() == "error":
                print(f"WARNING SDK {key}: {value}", flush=True)


class SDK(SDKTransport):
    def __init__(self, address="127.0.0.1:50051"):
        # The deployed endpoint is local to the robot, not a public service.
        if address not in ("127.0.0.1:50051", "localhost:50051"):
            raise ValueError("This adapter only connects to the robot's local SDK")
        super().__init__(address, 16777216)
        raw = (ROOT / "config/protocol/sdk_descriptor.pb").read_bytes()
        self.load_descriptors(descriptor_pb2.FileDescriptorSet.FromString(raw).file)

    def message(self, name, **kwargs):
        return self.message_class(name)(**kwargs)

    def call(self, service, method, output, request=None, timeout=2):
        request = (
            request if request is not None else self.message("google.protobuf.Empty")
        )
        rpc = self.unary(
            "/xr.sdk." + service + "/" + method, request, self.message_class(output)
        )
        return rpc(request, timeout=timeout)

    def execute(self, service, method, request):
        result = self.call(
            service, method, "xr.sdk.ExecutionResult", request, timeout=0.5
        )
        if not result.is_success or result.error_code != 0:
            raise RuntimeError(
                f"SDK refused {service}.{method}: {result.error_code} {result.error_message}"
            )


# SDK 1.0.2 generic SubscribeTopic crashes under continuous feedback.
# Read joint feedback with the robot's native ROS subscriptions instead.
from .native_feedback import JointStream
