"""Independent bridge to per-arm hardware lifecycle; never uses global enable."""
import json
from pathlib import Path
import subprocess
import time


def hardware_operation(side=None, enabled=None, part="arm"):
    args=[]
    if enabled is not None:
        if side not in ('left','right') or type(enabled) is not bool or part not in ('arm','gripper'):
            raise ValueError('机械臂或使能参数无效')
        args=[side,'enable' if enabled else 'disable',part]
    result=subprocess.run(['docker','exec','ex001-sdk_server-1','/opt/xr/setup_env.sh',
        'python3','-c',Path(__file__).with_name('ros_arm_power.py').read_text(),*args],
        capture_output=True,text=True,timeout=18)
    rows=[json.loads(line) for line in result.stdout.splitlines() if line.startswith('{')]
    if result.returncode or not rows or rows[-1].get('error'):
        raise RuntimeError('机械臂使能接口：'+str(rows[-1] if rows else result.stderr[-500:]))
    return rows[-1]


def motor_recovery(recover=False,stop=None,application=False):
    if recover and application:raise ValueError('恢复阶段参数冲突')
    source=Path(__file__).with_name('ros_motor_recovery.py').read_text()
    command=['docker','exec','-i','ex001-sdk_server-1','/opt/xr/setup_env.sh',
        'bash','-c','source /opt/xr/bot/local_setup.bash >/dev/null 2>&1; exec python3 -c "$1" "${@:2}"',
        'quanta-console',source,*(['application-recover'] if application else ['recover'] if recover else [])]
    with subprocess.Popen(command,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True) as process:
        deadline=time.monotonic()+(65 if application else 45)
        cancelled=False
        while process.poll() is None:
            if stop is not None and stop.is_set() and not cancelled:
                try:process.stdin.write('cancel\n');process.stdin.flush()
                except BrokenPipeError:pass
                cancelled=True
            if time.monotonic()>deadline:
                process.stdin.close();process.stdin=None
                try:process.wait(timeout=2)
                except subprocess.TimeoutExpired:process.kill()
                process.communicate()
                raise RuntimeError('原厂电机恢复超时，未确认恢复成功')
            try:process.wait(timeout=.1)
            except subprocess.TimeoutExpired:pass
        stdout,stderr=process.communicate()
        result=subprocess.CompletedProcess(command,process.returncode,stdout,stderr)
    rows=[json.loads(line) for line in result.stdout.splitlines() if line.startswith('{')]
    if result.returncode or not rows or rows[-1].get('error'):
        raise RuntimeError('原厂电机恢复：'+str(rows[-1] if rows else result.stderr[-500:]))
    return rows[-1]
