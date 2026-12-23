"""Quanta SDK transport. Descriptors are exported from this robot's SDK reflection.

Construction, subscriptions and close never change the robot's work/control mode.
"""
from pathlib import Path

import grpc
from google.protobuf import descriptor_pb2, descriptor_pool, message_factory


def warn_gripper_status(status):
    """Report gripper errors already present in the SDK status without polling."""
    health = status.get("health")
    if isinstance(health, dict):
        for key, value in health.items():
            state = value.get("status") if isinstance(value, dict) else value
            if "gripper" in key.lower() and str(state).lower() == "error":
                print(f"WARNING SDK {key}: {value}", flush=True)


class SDK:
    def __init__(self, address="127.0.0.1:50051"):
        # The deployed endpoint is local to the robot, not a public service.
        if address not in ("127.0.0.1:50051", "localhost:50051"):
            raise ValueError("This adapter only connects to the robot's local SDK")
        self.channel = grpc.insecure_channel(address, options=[("grpc.max_receive_message_length", 16777216)])
        self.pool = descriptor_pool.DescriptorPool()
        files = list(descriptor_pb2.FileDescriptorSet.FromString(
            Path(__file__).with_name("sdk_descriptor.pb").read_bytes()).file)
        while files:
            added = 0
            for file in files[:]:
                try:
                    self.pool.Add(file)
                except (TypeError, ValueError):
                    continue
                files.remove(file)
                added += 1
            if not added:
                raise ValueError("Missing SDK descriptor dependencies: " + str([f.name for f in files]))

    def message(self, name, **kwargs):
        return message_factory.GetMessageClass(self.pool.FindMessageTypeByName(name))(**kwargs)

    def call(self, service, method, output, request=None, timeout=2):
        request = request if request is not None else self.message("google.protobuf.Empty")
        result_type = type(self.message(output))
        return self.channel.unary_unary(
            "/xr.sdk." + service + "/" + method,
            request_serializer=type(request).SerializeToString,
            response_deserializer=result_type.FromString,
        )(request, timeout=timeout)

    def execute(self, service, method, request):
        result = self.call(service, method, "xr.sdk.ExecutionResult", request, timeout=.5)
        if not result.is_success or result.error_code != 0:
            raise RuntimeError(f"SDK refused {service}.{method}: {result.error_code} {result.error_message}")

    def close(self):
        self.channel.close()



# SDK 1.0.2 generic SubscribeTopic crashes under continuous feedback.
# Read joint feedback with the robot's native ROS subscriptions instead.
from .native_feedback import JointStream
