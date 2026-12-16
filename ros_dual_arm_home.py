"""Run the vendor's arm homing sequence inside the robot client container."""

import select
import sys
import time

import rclpy
from protocol.msg import EnumControllerMode, EnumMotionPlannerStatus, ModeControllerEnabledStatus
from protocol.srv import RequestIsAtHome, SwitchControllerMode
from rclpy.qos import qos_profile_sensor_data


MANAGER = '/realtime_controller_manager'
HOME = EnumControllerMode.CONTROLLER_MODE_ROBOT_HOMING
IDLE = EnumControllerMode.CONTROLLER_MODE_IDLE


def main():
    rclpy.init()
    node = rclpy.create_node('quanta_console_dual_arm_home')
    submitted = False
    latest = None
    planner_finished = False
    planner_failed = False

    def receive(message):
        nonlocal latest, planner_finished, planner_failed
        latest = message
        if submitted and message.mode == HOME:
            planner_finished |= message.ready and message.motion_planner_status == EnumMotionPlannerStatus.FINISH
            planner_failed |= message.motion_planner_status == EnumMotionPlannerStatus.ERROR

    def check_stop():
        if select.select([sys.stdin], [], [], 0)[0]:
            raise RuntimeError('双臂回零已中止')

    def spin_until(predicate, seconds, error):
        deadline = time.monotonic() + seconds
        while True:
            check_stop()
            if predicate():
                return
            if time.monotonic() >= deadline:
                raise RuntimeError(error)
            rclpy.spin_once(node, timeout_sec=.05)

    def request(client, message, seconds, error):
        check_stop()
        future = client.call_async(message)
        spin_until(future.done, seconds, error)
        return future.result()

    def switch(mode, seconds):
        response = request(switch_mode, SwitchControllerMode.Request(mode=mode), seconds,
                           f'原厂控制器切换 mode {mode} 超时')
        if response.status != SwitchControllerMode.Response.STATUS_SUCCESS:
            raise RuntimeError(f'原厂控制器拒绝 mode {mode}，状态码 {response.status}')

    def finished():
        if planner_failed:
            raise RuntimeError('原厂回零规划器执行出错')
        return planner_finished and latest.mode == HOME and latest.ready

    try:
        switch_mode = node.create_client(SwitchControllerMode, MANAGER + '/switch_controller_mode')
        at_home = node.create_client(RequestIsAtHome, MANAGER + '/is_robot_at_home')
        node.create_subscription(ModeControllerEnabledStatus, MANAGER + '/mode_controller_enabled_status',
                                 receive, qos_profile_sensor_data)
        spin_until(lambda: switch_mode.service_is_ready() and at_home.service_is_ready() and latest is not None,
                   5, '无法读取原厂回零接口或规划器状态')
        if latest.mode == HOME:
            raise RuntimeError('原厂控制器仍在回零模式，请先核实现场和控制器状态')
        submitted = True
        switch(HOME, 60)
        spin_until(finished, 45, '未收到原厂回零轨迹完成状态')
        if not request(at_home, RequestIsAtHome.Request(), 4, '原厂回零到位检查超时').res:
            raise RuntimeError('原厂到位检查未确认双臂已回零')
        switch(IDLE, 10)
        return 0
    except Exception as exc:
        print(str(exc), file=sys.stderr, flush=True)
        return 2 if submitted else 11
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
