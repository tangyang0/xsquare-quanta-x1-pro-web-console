"""List hardware by default. Explicit arguments change exactly one arm component."""
import json
import sys
import rclpy
from controller_manager_msgs.srv import ListHardwareComponents, SetHardwareComponentState
from std_srvs.srv import SetBool


def main():
    args=sys.argv[1:]
    if args and (len(args)!=3 or args[0] not in ('left','right') or args[1] not in ('enable','disable') or args[2] not in ('arm','gripper')):
        raise ValueError('Invalid arm operation')
    rclpy.init()
    node=rclpy.create_node('quanta_console_arm_power')
    def call(cls,name,request):
        client=node.create_client(cls,name if name.startswith('/') else '/controller_manager/'+name)
        try:
            if not client.wait_for_service(timeout_sec=2):raise RuntimeError(name+' unavailable')
            future=client.call_async(request)
            rclpy.spin_until_future_complete(node,future,timeout_sec=3)
            if not future.done() or future.exception():raise RuntimeError(name+' timed out')
            return future.result()
        finally:node.destroy_client(client)
    def snapshot():
        return {c.name:{'id':c.state.id,'label':c.state.label,'plugin':c.plugin_name}
                for c in call(ListHardwareComponents,'list_hardware_components',ListHardwareComponents.Request()).component}
    try:
        before=snapshot()
        if not args:
            print(json.dumps({'components':before}),flush=True);return
        target=args[0]+('_arm' if args[2]=='arm' else '_arm_gripper'); desired=3 if args[1]=='enable' else 2
        entry=before.get(target,{})
        if entry.get('plugin')!='x2robot_hardware_interface/CustomMotorSystemInterface' or entry.get('id') not in (2,3):
            raise RuntimeError('Unexpected hardware component/state: '+str(entry))
        if args[2]=='gripper' and desired==3:
            probe=node.create_client(SetBool,'/gripper/set_motor_enable/'+args[0])
            try:
                if not probe.wait_for_service(timeout_sec=2):
                    raise RuntimeError('本机不提供该夹爪的独立电机使能服务；未改变硬件状态')
            finally:node.destroy_client(probe)
        if entry['id']!=desired:
            request=SetHardwareComponentState.Request();request.name=target
            request.target_state.id=desired;request.target_state.label='active' if desired==3 else 'inactive'
            response=call(SetHardwareComponentState,'set_hardware_component_state',request)
            if not response.ok or response.state.id!=desired:raise RuntimeError('Hardware transition refused: '+str(response))
        if args[2]=='gripper' and desired==3:
            request=SetBool.Request();request.data=desired==3
            response=call(SetBool,'/gripper/set_motor_enable/'+args[0],request)
            if not response.success:raise RuntimeError('Gripper motor enable refused: '+response.message)
        after=snapshot()
        if after[target]['id']!=desired:raise RuntimeError('Hardware state did not remain at requested state')
        unrelated=[k for k,v in before.items() if k!=target and after.get(k,{}).get('id')!=v['id']]
        if unrelated:raise RuntimeError('Other hardware changed state: '+str(unrelated))
        print(json.dumps({'side':args[0],'part':args[2],'enabled':desired==3,'components':after}),flush=True)
    finally:
        node.destroy_node();rclpy.shutdown()

if __name__=='__main__':
    try:main()
    except Exception as exc:
        print(json.dumps({'error':str(exc)}),flush=True);sys.exit(1)
