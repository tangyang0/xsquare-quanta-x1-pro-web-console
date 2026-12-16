"""Explicit bounded right-J6 +1 degree round trip via the same web API; no gripper/home."""
import argparse
import json
import math
from pathlib import Path
import threading
import time
import urllib.request

parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--execute',action='store_true')
parser.add_argument('--check',choices=('follow','precision'),default='follow')
args=parser.parse_args()
root=Path(__file__).resolve().parents[1]
base='http://127.0.0.1:8088';token='';rows=[];done=threading.Event()
report={'robot_commands_enabled':args.execute,'joint':'right J6','delta_deg':1,'speed_deg_s':1,'gripper_commands':0,'homing':False,'check':args.check}
def api(path,data=None):
    request=urllib.request.Request(base+path,data=json.dumps(data).encode() if data is not None else None,
        headers={'Content-Type':'application/json','x-control-token':token})
    try:return json.load(urllib.request.urlopen(request,timeout=15))
    except urllib.error.HTTPError as exc:raise RuntimeError(exc.read().decode()) from exc
state=api('/api/status')
if not args.execute:
    print(json.dumps({'owned':state['owned'],'right_joints':state['readings'].get('right_joints'),'would_run':report},ensure_ascii=False,indent=2));raise SystemExit()
if state['owned']:raise SystemExit('Another browser owns control; no changes made')
token=api('/api/control/acquire',{})['token']
def beat():
    while not done.wait(2):
        try:api('/api/control/heartbeat',{})
        except Exception as exc:report['heartbeat_error']=str(exc);return
thread=threading.Thread(target=beat,daemon=True);thread.start()
def read_q():
    value=api('/api/rpc',{'key':'RightArmController/GetJointStates','data':{}})
    return value['position']
try:
    report['mode_result']=api('/api/mode',{'kind':'manipulator','value':1})
    initial=read_q();target=initial.copy();target[5]+=math.radians(1)
    report['initial_rad']=initial;report['target_rad']=target
    if target[5]>state['limits']['right']['upper'][5]:raise RuntimeError('Target outside joint range')
    for phase,goal in [('out',target),('return',initial)]:
        print(phase,flush=True)
        jobid=api('/api/joints',{'side':'right','targets':[goal],'speed':math.radians(1)})['job_id']
        deadline=time.monotonic()+25
        while True:
            q=read_q();rows.append({'time':time.time(),'phase':phase,'measured':q,'target':goal})
            if max(abs(x-y) for x,y in zip(q,initial))>math.radians(3):
                api('/api/stop',{});raise RuntimeError('Displacement exceeded 3 degree verification bound')
            job=api('/api/status')['job']
            if job.get('id')!=jobid:raise RuntimeError('Job ownership changed')
            if job['state']!='running':
                if job['state']!='succeeded':raise RuntimeError('Motion job '+job['state']+': '+str(job.get('error')))
                break
            if time.monotonic()>deadline:
                api('/api/stop',{});raise RuntimeError('Verification timed out')
            time.sleep(.05)
        for _ in range(12):
            q=read_q();rows.append({'time':time.time(),'phase':phase+'_hold','measured':q,'target':goal});time.sleep(.05)
    final=read_q();peak=max(abs(row['measured'][5]-initial[5]) for row in rows)
    residual=abs(final[5]-initial[5])
    report.update(peak_observed_deg=math.degrees(peak),final_residual_deg=math.degrees(residual),final_rad=final)
    if peak<math.radians(.3):raise RuntimeError('Less than 0.3 degree observed: actual movement not verified')
    if args.check=='precision' and residual>math.radians(.5):raise RuntimeError('Final return residual exceeded 0.5 degree')
    report['result']='passed_bounded_command_following' if args.check=='follow' else 'passed_bounded_round_trip'
except Exception as exc:
    report.update(result='failed',error=str(exc))
    try:api('/api/stop',{})
    except Exception as stop_error:report['stop_error']=str(stop_error)
finally:
    done.set();thread.join(timeout=3)
    try:api('/api/control/release',{})
    except Exception as release_error:report['release_error']=str(release_error)
    (root/'logs/joint_verification_latest.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    (root/'logs/joint_verification_trace.jsonl').write_text(''.join(json.dumps(row)+'\n' for row in rows))
    print(json.dumps(report,ensure_ascii=False,indent=2),flush=True)
if report.get('result') not in ('passed_bounded_round_trip','passed_bounded_command_following'):raise SystemExit(1)
