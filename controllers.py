import json
from pathlib import Path
import subprocess
import threading
import time
_lock=threading.Lock()
_cache=None
_at=0

def controller_snapshot(force=False):
    global _cache,_at
    with _lock:
        if _cache is not None and not force and time.monotonic()-_at<3:return dict(_cache)
        source=Path(__file__).with_name('ros_controllers.py').read_text()
        result=subprocess.run(['docker','exec','ex001-sdk_server-1','/opt/xr/setup_env.sh','python3','-c',source],
                              capture_output=True,text=True,timeout=8)
        rows=[json.loads(s) for s in result.stdout.splitlines() if s.startswith('{')]
        if result.returncode or not rows:raise RuntimeError('无法检查实际控制器：'+result.stderr[-350:])
        _cache=rows[-1];_at=time.monotonic()
        return dict(_cache)

def controller_ready(states,mode,sides=('left','right')):
    if mode==1:return all(states.get(side+'_arm_joint_controller')=='active' for side in sides)
    if mode==0:return any(states.get(name)=='active' for name in ('dual_arm_cartesian_controller','full_wbc_controller','wbc_controller'))
    return all(states.get(side+'_gravity_compensate_controller')=='active' for side in sides)
