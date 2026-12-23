"""Container-side native lift trajectory. No ROS writes on import or --inspect."""
import json
import math
import os
import sys
import threading
import time

CONTROLLER = 'lift_joint_trajectory_controller'
LIFT_CONTROLLERS = ('lift_absolute_movej_controller', 'lift_relative_movej_controller')


def plan_trajectory(start, target, speed):
    if (not all(math.isfinite(v) for v in (start,target,speed))
            or not 0 <= target <= .78 or not .002 <= speed <= .1):
        raise ValueError('升降轨迹参数无效')
    distance=abs(target-start)
    if distance < 1e-12:
        return [(0.,start,0.,0.),(.3,target,0.,0.)]
    # Symmetric jerk-limited S-curve. The factory permits 0.5m/s² and
    # 1m/s³. At <=0.1m/s, triangular acceleration stays below 0.5m/s².
    jerk=1. if target>start else -1.
    ramp=min(math.sqrt(speed), (distance/2)**(1/3))
    peak=ramp*ramp
    cruise=max(0.,(distance-2*ramp**3)/peak)
    points=[(0.,start,0.,0.)]
    t=0.;q=start;v=0.;a=0.
    for length,j in ((ramp,jerk),(ramp,-jerk),(cruise,0.),(ramp,-jerk),(ramp,jerk)):
        if length < 1e-12:continue
        q+=v*length+a*length**2/2+j*length**3/6
        v+=a*length+j*length**2/2
        a+=j*length
        t+=length
        points.append((t,q,v,a))
    scale=max(1.,.3/t)
    points=[(t*scale,q,v/scale,a/scale**2) for t,q,v,a in points]
    points[-1]=(points[-1][0],target,0.,0.)
    return points


def reference(points, elapsed):
    if elapsed <= 0:return points[0][1]
    for first,last in zip(points,points[1:]):
        if elapsed <= last[0]:
            t,q,v,a=first
            dt=elapsed-t
            jerk=(last[3]-a)/(last[0]-t)
            return q+v*dt+a*dt**2/2+jerk*dt**3/6
    return points[-1][1]


def main():
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.qos import qos_profile_sensor_data
    from builtin_interfaces.msg import Duration, Time
    from sensor_msgs.msg import JointState
    from trajectory_msgs.msg import JointTrajectoryPoint
    from control_msgs.action import FollowJointTrajectory
    from control_msgs.msg import JointTolerance
    from controller_manager_msgs.srv import ListControllers, SwitchController
    from rcl_interfaces.srv import GetParameters

    inspect = sys.argv[1:] == ['--inspect']
    if not inspect:
        target, speed = map(float, sys.argv[1:])
        if not math.isfinite(target) or not 0 <= target <= .78:
            raise ValueError('升降目标必须在0～0.78m')
        plan_trajectory(target, target, speed)
    rclpy.init()
    node = rclpy.create_node('quanta_console_lift_trajectory')
    stop = threading.Event()
    latest = None
    received = 0.
    goal_handle = None
    result_future = None
    pending_goal = False
    client = None

    def emit(**data):
        print(json.dumps(data, ensure_ascii=False), flush=True)

    def wait(future, timeout=2):
        until = time.monotonic() + timeout
        while not future.done() and time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=.025)
        if not future.done():
            raise RuntimeError('升降原厂接口响应超时')
        if future.exception():
            raise RuntimeError(str(future.exception()))
        return future.result()

    def call(kind, name, request):
        service = node.create_client(kind, name)
        try:
            if not service.wait_for_service(timeout_sec=1):
                raise RuntimeError('升降原厂接口不可用：' + name)
            return wait(service.call_async(request))
        finally:
            node.destroy_client(service)

    def states():
        response = call(ListControllers, '/controller_manager/list_controllers', ListControllers.Request())
        return {c.name: c.state for c in response.controller}

    def receive(message):
        nonlocal latest, received
        if 'lift_joint' in message.name:
            index = message.name.index('lift_joint')
            if len(message.position) <= index or len(message.velocity) <= index:
                return
            latest = (message.position[index], message.velocity[index],
                      message.header.stamp.sec + message.header.stamp.nanosec / 1e9)
            received = time.monotonic()

    def sample():
        now = node.get_clock().now().nanoseconds / 1e9
        if latest is None or time.monotonic() - received > .2 or not -.05 <= now - latest[2] <= .2:
            raise RuntimeError('升降原生反馈过期，已取消轨迹')
        if not all(math.isfinite(v) for v in latest) or not -.01 <= latest[0] <= .79:
            raise RuntimeError('升降原生反馈无效')
        return latest

    def check_stop():
        if stop.is_set():
            raise InterruptedError('升降准备已取消')

    def cancel():
        if goal_handle is None:
            return not pending_goal
        if result_future is not None and result_future.done():
            return True
        try:
            response = wait(goal_handle.cancel_goal_async(), 1)
            if not response.goals_canceling:
                return result_future is not None and result_future.done()
            wait(result_future, 1)
            return True
        except Exception:
            return False

    try:
        # Check native interpolation and joint mapping before any controller switch.
        request = GetParameters.Request()
        request.names = ['interpolation_method', 'joints', 'command_interfaces', 'command_joints']
        parameters = call(GetParameters, '/' + CONTROLLER + '/get_parameters', request).values
        if (len(parameters) != 4 or parameters[0].string_value != 'splines'
                or list(parameters[1].string_array_value) != ['lift_joint']
                or list(parameters[2].string_array_value) != ['position']
                or list(parameters[3].string_array_value) != ['safety_controller/lift_joint']):
            raise RuntimeError('原厂升降轨迹插值或关节配置不符合预期，未发送轨迹')
        before = states()
        def watch_parent():
            # Buffered stdin held by a daemon thread can deadlock CPython's
            # interpreter shutdown after a successfully completed action.
            os.read(sys.stdin.fileno(), 1)
            stop.set()
        if not inspect:
            threading.Thread(target=watch_parent, daemon=True).start()
        subscription = node.create_subscription(JointState, '/lift/joint_states', receive, qos_profile_sensor_data)
        until = time.monotonic() + 3
        while latest is None and time.monotonic() < until:
            check_stop()
            rclpy.spin_once(node, timeout_sec=.025)
        position, velocity, stamp = sample()
        if inspect:
            emit(controllers=before, interpolation='splines', joint='lift_joint', readonly=True,
                 position=position, velocity=velocity, stamp=stamp)
            return 0
        if abs(velocity) > .005:
            raise RuntimeError('升降柱尚未停稳，未发送新轨迹')
        check_stop()
        if before.get(CONTROLLER) != 'active':
            active = [name for name in LIFT_CONTROLLERS if before.get(name) == 'active']
            if not active:
                raise RuntimeError('原厂升降控制模式尚未激活')
            request = SwitchController.Request()
            request.activate_controllers = [CONTROLLER]
            request.deactivate_controllers = active
            request.strictness = SwitchController.Request.STRICT
            request.timeout = Duration(sec=1)
            response = call(SwitchController, '/controller_manager/switch_controller', request)
            if not response.ok:
                raise RuntimeError('原厂升降轨迹控制器切换失败')
            after = states()
            if after.get(CONTROLLER) != 'active' or any(after.get(n) == 'active' for n in LIFT_CONTROLLERS):
                raise RuntimeError('原厂升降轨迹控制器状态核实失败')
            if any(after.get(n) != v for n, v in before.items() if n not in (*LIFT_CONTROLLERS, CONTROLLER)):
                raise RuntimeError('升降切换期间其他控制器状态变化，未发送轨迹')
        check_stop()
        position, velocity, _ = sample()
        if abs(velocity) > .005:
            raise RuntimeError('升降柱尚未停稳，未发送新轨迹')
        points=plan_trajectory(position,target,speed)
        duration=points[-1][0]
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ['lift_joint']
        for seconds, height, velocity, acceleration in points:
            point = JointTrajectoryPoint()
            point.positions = [height]; point.velocities = [velocity]; point.accelerations = [acceleration]
            ns = round(seconds * 1e9)
            point.time_from_start = Duration(sec=ns // 10**9, nanosec=ns % 10**9)
            goal.trajectory.points.append(point)
        tolerance = JointTolerance(name='lift_joint', position=.04)
        goal.path_tolerance = [tolerance]; goal.goal_tolerance = [tolerance]
        goal.goal_time_tolerance = Duration(sec=2)
        client = ActionClient(node, FollowJointTrajectory, '/' + CONTROLLER + '/follow_joint_trajectory')
        if not client.wait_for_server(timeout_sec=1):
            raise RuntimeError('原厂升降轨迹动作接口不可用')
        check_stop()
        start_time = node.get_clock().now().nanoseconds / 1e9 + .25
        start_ns = round(start_time * 1e9)
        goal.trajectory.header.stamp = Time(sec=start_ns // 10**9, nanosec=start_ns % 10**9)
        pending_goal = True
        goal_handle = wait(client.send_goal_async(goal))
        pending_goal = False
        if not goal_handle.accepted:
            goal_handle = None
            raise RuntimeError('原厂升降轨迹目标被拒绝')
        result_future = goal_handle.get_result_async()
        until = time.monotonic() + duration + 4
        while not result_future.done():
            if stop.is_set():
                if not cancel():
                    raise RuntimeError('原厂升降轨迹取消未确认')
                emit(event='finished', cancelled=True)
                return 0
            rclpy.spin_once(node, timeout_sec=.025)
            actual, _, stamp = sample()
            expected = reference(points, stamp - start_time)
            if abs(actual - expected) > .04:
                raise RuntimeError('升降轨迹跟随误差超过40mm，已取消')
            if time.monotonic() > until:
                raise RuntimeError('升降轨迹到位超时，已取消')
            emit(event='progress', actual=actual, target=target,
                 progress=max(0., min(1., (stamp - start_time) / duration)), duration=duration)
        response = result_future.result()
        if response.status != 4 or response.result.error_code != 0:
            raise RuntimeError('原厂升降轨迹未完成：' + response.result.error_string)
        actual, _, _ = sample()
        if abs(actual - target) > .04:
            raise RuntimeError('升降最终跟随误差超过40mm')
        emit(event='finished', actual=actual, target=target, residual_mm=(target-actual)*1000,
             progress=1., phase='command_sent', duration=duration)
        return 0
    except InterruptedError:
        emit(event='finished', cancelled=True)
        return 0
    except Exception as exc:
        emit(error=str(exc), uncertain_motion=not cancel())
        return 1
    finally:
        if client is not None:
            client.destroy()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
