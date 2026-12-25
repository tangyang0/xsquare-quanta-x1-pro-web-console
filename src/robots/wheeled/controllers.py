from src.robots.wheeled.scene_client import query
import threading
import time
_lock=threading.Lock()
_cache=None
_at=0

def controller_snapshot(force=False):
    global _cache,_at
    with _lock:
        if _cache is not None and not force and time.monotonic()-_at<3:return dict(_cache)
        states=query({'kind':'controllers'},timeout=8).get('states')
        if not isinstance(states,dict) or not states:
            raise RuntimeError('无法检查实际控制器')
        _cache=states;_at=time.monotonic()
        return dict(_cache)

def controller_ready(states,mode,sides=('left','right')):
    if mode==1:return all(states.get(side+'_arm_joint_controller')=='active' for side in sides)
    if mode==0:return any(states.get(name)=='active' for name in ('dual_arm_cartesian_controller','full_wbc_controller','wbc_controller'))
    return all(states.get(side+'_gravity_compensate_controller')=='active' for side in sides)
