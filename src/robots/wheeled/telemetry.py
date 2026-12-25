"""UI telemetry cache, separate from the 0.2s motion feedback worker."""
import math
import threading
import time
from src.robots.wheeled.native_feedback import Feedback


TOPICS={'lift':'/lift/joint_states','head':'/head/joint_states','odom':'/odom'}
for _side in ('left','right'):
    TOPICS[_side+'_joints']='/'+_side+'_arm/joint_states'
    TOPICS[_side+'_grip']='/'+_side+'_gripper/joint_states'
    TOPICS[_side+'_pose']='/'+_side+'_arm/end_pose'


def convert(name,message):
    if name=='odom' or name.endswith('_pose'):return message
    names=message['name'];positions=message['position']
    if len(names)!=len(positions) or not all(math.isfinite(v) for v in positions):
        raise RuntimeError('原生遥测关节数据无效')
    if name.endswith('_joints'):
        return {key:message[key] for key in ('name','position','velocity','effort')}
    if name=='head':
        return {'pitch':positions[names.index('head_pitch_joint')],
                'yaw':positions[names.index('head_yaw_joint')]}
    joint='lift_joint' if name=='lift' else name.split('_')[0]+'_arm_gripper'
    if name=='lift':return {'position':positions[names.index(joint)]}
    if len(positions)!=1:raise RuntimeError('夹爪遥测关节数量不一致')
    return {'header':message['header'],'position':positions[0]}


class Telemetry:
    def __init__(self):
        self.lock = threading.Lock()
        self.worker = None
        self.closed = False
        self.retry_at = 0.

    def read(self,name):
        with self.lock:
            if self.closed:
                raise RuntimeError('网页遥测已关闭')
            worker = self.worker
            if worker is None or worker.error is not None or worker.process.poll() is not None:
                now = time.monotonic()
                if now < self.retry_at:
                    raise RuntimeError('正在重连 ROS 遥测')
                self.retry_at = now + 2.
                self.worker = None
                if worker is not None:
                    worker.close()
                # UI tolerates 0.5s; motion uses a separate 0.2s cache.
                worker = self.worker = Feedback(source_file='ros_telemetry.py',max_age=.5)
        return convert(name,worker.read(TOPICS[name],wait=.5)['message'])

    def close(self):
        with self.lock:
            self.closed = True
            worker, self.worker = self.worker, None
        if worker is not None:
            worker.close()
