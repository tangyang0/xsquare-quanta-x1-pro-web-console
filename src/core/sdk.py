"""gRPC transport shared by reflected and file-backed robot protocols."""

import grpc
from google.protobuf import descriptor_pool, message_factory


class SDKTransport:
    def __init__(self, address, max_message_bytes):
        self.channel = grpc.insecure_channel(
            address, options=[("grpc.max_receive_message_length", max_message_bytes)]
        )
        self.pool = descriptor_pool.DescriptorPool()

    def load_descriptors(self, files):
        pending = list(files)
        while pending:
            missing = []
            for descriptor in pending:
                try:
                    self.pool.Add(descriptor)
                except (TypeError, ValueError):
                    missing.append(descriptor)
            if len(missing) == len(pending):
                raise RuntimeError(
                    f"Missing protobuf dependencies: {[d.name for d in missing]}"
                )
            pending = missing

    def message_class(self, name):
        return message_factory.GetMessageClass(self.pool.FindMessageTypeByName(name))

    def unary(self, path, request, response_type):
        return self.channel.unary_unary(
            path,
            request_serializer=type(request).SerializeToString,
            response_deserializer=response_type.FromString,
        )

    def close(self):
        self.channel.close()
