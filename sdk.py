"""Discover this robot's actual RPCs through reflection; never writes at import/startup."""
import base64
import json
import threading
from console_readonly_calls import ReadOnlyCalls
from pathlib import Path
import grpc
from grpc_reflection.v1alpha import reflection_pb2, reflection_pb2_grpc
from google.protobuf import descriptor_pb2, descriptor_pool, message_factory, json_format

ROOT = Path(__file__).resolve().parent


class RobotSDK:
    def __init__(self, address='127.0.0.1:50051'):
        self.address = address
        self.channel = grpc.insecure_channel(address, options=[('grpc.max_receive_message_length', 32*1024*1024)])
        self.pool = descriptor_pool.DescriptorPool()
        self.methods = {}
        self.error = None
        self._read_calls = ReadOnlyCalls(self.channel, grpc.FutureTimeoutError)
        self._discover()

    def _discover(self):
        cache = ROOT/'data/sdk.pb'
        files = {}
        advertised = set()
        header_methods = json.loads((ROOT/"protocol_headers.json").read_text())
        try:
            stub = reflection_pb2_grpc.ServerReflectionStub(self.channel)
            def request(**kw):
                responses = list(stub.ServerReflectionInfo(iter([reflection_pb2.ServerReflectionRequest(**kw)]), timeout=4))
                if not responses or responses[0].HasField('error_response'):
                    raise RuntimeError(str(responses))
                return responses[0]
            names = [s.name for s in request(list_services='').list_services_response.service if not s.name.startswith('grpc.')]
            advertised = set(names)
            (ROOT/'data').mkdir(exist_ok=True)
            (ROOT/'data/advertised.json').write_text(json.dumps(names))
            for name in names:
                try:
                    response = request(file_containing_symbol=name)
                except RuntimeError:
                    continue  # Some deployed advertised services have no reflection symbol.
                for raw in response.file_descriptor_response.file_descriptor_proto:
                    d = descriptor_pb2.FileDescriptorProto.FromString(raw)
                    files[d.name] = d
            for name in {m[k] for m in header_methods if m['service'] in advertised for k in ('input','output')}:
                try:
                    response = request(file_containing_symbol=name)
                    for raw in response.file_descriptor_response.file_descriptor_proto:
                        d = descriptor_pb2.FileDescriptorProto.FromString(raw)
                        files.setdefault(d.name, d)
                except RuntimeError:
                    pass
            if not files:
                raise RuntimeError('SDK reflection returned no descriptors')
            cache.parent.mkdir(exist_ok=True)
            cache.write_bytes(descriptor_pb2.FileDescriptorSet(file=list(files.values())).SerializeToString())
        except Exception as exc:
            self.error = str(exc)
            if not cache.exists():
                return
            files = {d.name:d for d in descriptor_pb2.FileDescriptorSet.FromString(cache.read_bytes()).file}
        if not advertised and (ROOT/'data/advertised.json').exists():
            advertised = set(json.loads((ROOT/'data/advertised.json').read_text()))
        for d in descriptor_pb2.FileDescriptorSet.FromString((ROOT/'base_messages.pb').read_bytes()).file:
            files.setdefault(d.name, d)
        pending = list(files.values())
        while pending:
            progressed = False
            for d in pending[:]:
                try:
                    self.pool.Add(d)
                except (TypeError, ValueError):
                    continue
                pending.remove(d)
                progressed = True
            if not progressed:
                raise RuntimeError('Missing protobuf dependencies: '+str([d.name for d in pending]))
        for file in files.values():
            for service in file.service:
                full = f'{file.package}.{service.name}'
                descriptor = self.pool.FindServiceByName(full)
                for method in descriptor.methods:
                    if service.name == 'RosBridge':
                        continue  # Known deployed SDK crash in generic subscription; use typed services.
                    self.methods[f'{service.name}/{method.name}'] = method

        # Aliased native services are advertised but not fully reflected on SDK 1.0.2.
        # Their exact signatures come from this machine's installed generated headers.
        for service in sorted(advertised):
            short = service.split('.')[-1]
            if short in ('RosBridge', 'Benchmark'):
                continue
            unknown = [m for m in header_methods if m['service']==service and f"{short}/{m['method']}" not in self.methods]
            if not unknown:
                continue
            file = descriptor_pb2.FileDescriptorProto(name=f'console/{short}.proto', package=service.rsplit('.',1)[0], syntax='proto3')
            svc = file.service.add(name=short)
            deps = set()
            for m in unknown:
                try:
                    deps.add(self.pool.FindMessageTypeByName(m['input']).file.name)
                    deps.add(self.pool.FindMessageTypeByName(m['output']).file.name)
                except KeyError:
                    continue
                svc.method.add(name=m['method'], input_type='.'+m['input'], output_type='.'+m['output'], server_streaming=m['stream'])
            if not svc.method:
                continue
            file.dependency.extend(sorted(deps))
            try:
                self.pool.Add(file)
            except TypeError:
                continue
            for m in self.pool.FindServiceByName(service).methods:
                self.methods[f'{short}/{m.name}'] = m
        self.methods = {k:m for k,m in self.methods.items() if not k.startswith(('Benchmark/','RosBridge/'))}

    def message(self, name, data=None):
        result = message_factory.GetMessageClass(self.pool.FindMessageTypeByName(name))()
        return json_format.ParseDict(data or {}, result, ignore_unknown_fields=False)

    @staticmethod
    def dict(message):
        return json_format.MessageToDict(message, preserving_proto_field_name=True,
            always_print_fields_with_no_presence=True, use_integers_for_enums=True)

    def invoke(self, key, data=None, timeout=2):
        method = self.methods.get(key)
        if not method:
            raise ValueError('此SDK未提供接口：'+key)
        if method.client_streaming or method.server_streaming:
            raise ValueError('此接口是流式接口，请使用流采样')
        req = self.message(method.input_type.full_name, data)
        out = message_factory.GetMessageClass(method.output_type)
        rpc = self.channel.unary_unary('/'+method.containing_service.full_name+'/'+method.name,
            request_serializer=req.SerializeToString, response_deserializer=out.FromString)
        if self.readonly(key):
            reply = self._read_calls.call(key, rpc, req, timeout)
        else:
            reply = rpc(req, timeout=timeout)
        result = self.dict(reply)
        if 'is_success' in result and (not result['is_success'] or result.get('error_code', 0)):
            raise RuntimeError(f"SDK拒绝 {key}: {result.get('error_code')} {result.get('error_message')}")
        return result

    def stream(self, key, data=None, timeout=None):
        method = self.methods[key]
        if not method.server_streaming or method.client_streaming:
            raise ValueError('不支持此流类型')
        req = self.message(method.input_type.full_name, data)
        out = message_factory.GetMessageClass(method.output_type)
        return self.channel.unary_stream('/'+method.containing_service.full_name+'/'+method.name,
            request_serializer=req.SerializeToString, response_deserializer=out.FromString)(req, timeout=timeout)

    def catalog(self):
        def schema(desc, depth=0):
            fields = []
            for f in desc.fields:
                row = {'name': f.name, 'repeated': f.is_repeated, 'type': f.type,
                       'message': f.message_type.full_name if f.message_type else None}
                if f.enum_type:
                    row['enum'] = {v.name:v.number for v in f.enum_type.values}
                if f.message_type and depth < 2:
                    row['fields'] = schema(f.message_type, depth+1)
                fields.append(row)
            return fields
        return [{'key':key, 'service':key.split('/')[0], 'method':m.name,
                 'input':m.input_type.full_name, 'output':m.output_type.full_name,
                 'stream':m.server_streaming, 'client_stream':m.client_streaming,
                 'readonly': self.readonly(key), 'fields':schema(m.input_type)}
                for key,m in self.methods.items()]

    @staticmethod
    def readonly(key):
        service, method = key.split('/')
        return method.startswith(('Get','List','Query')) and service not in ('FileTransfer',)

    def close(self):
        self._read_calls.close()
