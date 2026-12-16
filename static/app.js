'use strict';
let armPowerReading=false;
let lastControllerRefresh=0,lastArmPowerRefresh=0;
let camerasEnabled=localStorage.getItem('skydive-cameras-enabled')!=='false';
const $=id=>document.getElementById(id);
const pages=[['arms','双臂 / 夹爪'],['lift-head','升降 / 头部'],['chassis','底盘'],['overview','总览'],['modes','系统'],['sensors','传感器'],['sdk','SDK'],['logs','记录']];
let state={},catalog=[],active='overview',controlToken=sessionStorage.getItem('skydive-token')||'',confirmResolver,driveTimer,driveDirection,driveRequest,lastJobId,lastJobState,armsBuilt=false;
const serviceNames={ChassisController:'底盘',HeadController:'头部',LiftController:'升降柱',LeftArmController:'左臂',RightArmController:'右臂',LeftGripperController:'左夹爪',RightGripperController:'右夹爪',HeadCamera:'头部相机',LeftArmCamera:'左腕相机',RightArmCamera:'右腕相机',Navigation:'建图与导航',System:'系统',State:'状态',RobotControl:'整机控制',RobotStatus:'机器人健康状态',Audio:'音频',Imu:'IMU',RadarService:'激光雷达',Tof:'ToF',Ultrasonic:'超声波',DepthPoints:'深度点云',TfBridge:'坐标变换',MasterLeftArm:'左主臂',MasterRightArm:'右主臂',DataCollection:'数据采集'};
const modeNames=['末端位姿','关节位置','重力补偿'];
const fmt=(n,d=2)=>n!==null&&n!==undefined&&Number.isFinite(Number(n))?Number(n).toFixed(d):'—';
const esc=s=>String(s).replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
const pretty=x=>JSON.stringify(x,null,2);
const rad=x=>Number(x)*Math.PI/180, deg=x=>Number(x)*180/Math.PI;
function toast(message,error=false){const el=document.createElement('div');el.className='toast'+(error?' error':'');el.textContent=message;$('toasts').append(el);setTimeout(()=>el.remove(),error?8500:4500)}
window.addEventListener('unhandledrejection',e=>{e.preventDefault();toast(e.reason?.message||String(e.reason),true)});
async function api(path,body){const options={headers:{'x-control-token':controlToken}};if(body!==undefined){options.method='POST';options.headers['content-type']='application/json';options.body=JSON.stringify(body)}const response=await fetch(path,options);let value;try{value=await response.json()}catch{throw Error('服务器没有返回有效数据')}if(!response.ok)throw Error(typeof value.detail==='string'?value.detail:pretty(value.detail));return value}
const post=(path,data)=>api(path,data);
function confirmAction(title,text){$('confirmTitle').textContent=title;$('confirmText').textContent=text;$('confirmDialog').showModal();return new Promise(resolve=>confirmResolver=resolve)}
function resolveConfirm(yes){$('confirmDialog').close();if(confirmResolver)confirmResolver(yes);confirmResolver=null}
$('confirmDialog').addEventListener('cancel',()=>resolveConfirm(false));
function go(id){if(!pages.some(p=>p[0]===id))id='overview';if(active==='chassis'&&id!==active)driveStop();active=id;history.replaceState(null,'','#'+id);$('panelScroll').scrollTop=0;document.querySelectorAll('.page').forEach(el=>el.classList.toggle('active',el.id===id));document.querySelectorAll('#nav a').forEach(el=>el.classList.toggle('active',el.hash==='#'+id));syncCameras();if(id==='logs')refreshEvents();if(id==='sensors')rawTelemetry();if(['arms','modes'].includes(id)){refreshControllers(true);refreshArmPower(true)}}
$('nav').innerHTML=pages.map(([id,name])=>`<a href="#${id}" onclick="go('${id}');return false"><svg class="icon" aria-hidden="true"><use href="#i-${id}"/></svg>${name}</a>`).join('');
window.addEventListener('hashchange',()=>{const id=location.hash.slice(1);if(id!==active)go(id)});
function syncCameras(){
 $('cameraCard').classList.toggle('video-off',!camerasEnabled);
 $('cameraToggle').textContent=camerasEnabled?'关闭视频':'开启视频';
 $('cameraToggle').setAttribute('aria-pressed',String(camerasEnabled));
 $('cameraStatus').textContent=camerasEnabled?'三路视频已开启':'视频已关闭';
 document.querySelectorAll('[data-camera]').forEach(img=>{
  if(camerasEnabled&&!document.hidden){if(!img.hasAttribute('src'))img.src='/api/camera/'+img.dataset.camera}
  else img.removeAttribute('src');
 });
}
function toggleCameras(){
 camerasEnabled=!camerasEnabled;
 localStorage.setItem('skydive-cameras-enabled',String(camerasEnabled));
 syncCameras();
}
function canWrite(){return !!state.mine&&!state.estopped&&!state.fault&&!state.recovery_only&&!(state.job?.kind==='dual-arm-home'&&state.job?.state==='running')}
function requireMine(){if(!canWrite())throw Error('请先接管控制；急停时需要先恢复')}
function updateWriteButtons(){
 const hardwareStop=state.readings?.health?.safety?.emergency_stop_active===true;
 const reason=state.mine&&state.job?.kind==='motor-recovery'&&state.job?.phase==='restoring_motion_control'&&state.job?.state==='running'?'正在准备双臂、夹爪和升降控制器':!state.mine?'请先点击右上角接管控制':state.estopped?(hardwareStop?'原厂急停已激活，请使用右上角“整机使能 / 恢复”':'控制台软件急停锁定；可先核实原厂状态，再解除软件锁定'):state.recovery_only?'当前控制器尚未就绪，请使用“整机使能 / 恢复”':state.fault?'SDK控制会话异常，请释放后重新接管':'';
 document.querySelectorAll('.write').forEach(b=>{b.disabled=b.classList.contains('recovery')?(!state.mine||!!state.fault||!state.connected||state.job?.state==='running'):!canWrite();b.title=b.disabled?reason:''});
 const recheck=$('recheckButton');recheck.classList.toggle('hidden',!(state.mine&&state.estopped&&!hardwareStop));recheck.disabled=!state.connected||state.job?.state==='running';
 $('readonlyBanner').classList.toggle('locked',Boolean(state.mine&&reason));if(state.mine && state.reclaim_after_recovery && !reason){
  $('readonlyBanner').querySelector('strong').textContent='整机使能成功';
  $('readonlyBanner').querySelector(':scope > div > span').textContent='请先点击「释放控制」，再点击「接管控制」。';
 }
 if(state.mine&&reason){$('readonlyBanner').querySelector('strong').textContent='控制操作已锁定';$('readonlyBanner').querySelector(':scope > div > span').textContent=reason}
}
async function recheckControl(){if(!state.mine)throw Error('请先接管控制');await post('/api/control/recheck',{});toast('原厂工作状态正常，已解除软件锁定；未发送运动指令');await refreshStatus()}
async function toggleControl(){if(state.mine){const button=$('claimButton');button.disabled=true;try{await post('/api/control/release',{});controlToken='';sessionStorage.removeItem('skydive-token');await refreshStatus()}finally{button.disabled=false}}else{await claim()}}
async function toggleDriveMode(){requireMine();const button=$('driveModeButton');button.disabled=true;try{if(state.drive?.enabled){await driveStop();await post('/api/drive/disable',{});toast('速度遥控已结束，已发送零速度')}else{await post('/api/drive/enable',{});toast('速度遥控已启用')}await refreshStatus()}finally{button.disabled=!canWrite()}}
async function claim(){const button=$('claimButton');button.disabled=true;button.textContent='正在准备控制…';try{const r=await post('/api/control/acquire',{});controlToken=r.token;sessionStorage.setItem('skydive-token',controlToken);toast(r.recovery_only?'已接管恢复会话。整机使能成功后，请先释放控制，再接管控制。':'已接管控制，关节、升降与夹爪控制器已就绪');await refreshStatus()}finally{button.disabled=false;button.textContent=state.mine?'释放控制':'接管控制'}}
async function stopAll(){void driveStop();await post('/api/stop',{});toast('已请求停止运动');await refreshStatus()}
async function emergency(){clearDrive();await post('/api/estop',{});toast('原厂急停请求已发送');await refreshStatus()}
async function recover(){if(await confirmAction('恢复急停','确认现场已排除异常。恢复后不会自动重启之前的任务。')){try{await post('/api/recover',{});toast('急停恢复请求已完成，请等待状态更新')}catch(e){throw Error('原厂SDK急停恢复失败：'+e.message+'。可使用本页“原厂整机恢复（双臂 / 升降柱）”，需单独确认，使能成功后请先释放控制，再接管控制。')}finally{await refreshStatus()}}}
async function factoryHome(){requireMine();if(await confirmAction('执行原厂整机 Homing','归位范围由机器人控制器决定，可能带动多个部件。请确认整机活动空间。归位期间按停止会调用急停。')){await post('/api/factory-home',{});toast('原厂归位已开始')}}
async function refreshStatus(){if(document.hidden&&!state.mine)return;try{state=await api('/api/status?page='+encodeURIComponent(active));$('connection').className='connection'+(state.connected?' online':'');$('connection').innerHTML='<i></i> '+(state.telemetry_paused?'正在更新状态':state.connected?'机器人已连接':'SDK 未连接');const r=state.readings||{};const sys=r.system||{},power=sys.power_status||{},runtime=sys.runtime_info||{};const lift=r.lift?.position;
$('battery').innerHTML=fmt(power.value,0)+'<small>%</small>';$('charging').textContent=power.is_charging?'正在充电':power.value==null?'未获取电量':'未充电';$('batteryBar').style.width=(power.value||0)+'%';$('liftMetric').innerHTML=fmt(lift*100,1)+'<small>cm</small>';$('liftBar').style.width=(lift/.78*100)+'%';$('temperature').innerHTML=fmt(runtime.core_temp_celsius,0)+'<small>°C</small>';$('cpu').textContent='CPU '+fmt(runtime.cpu_load_percent,1)+' %';$('cpuBar').style.width=(runtime.cpu_load_percent||0)+'%';$('modeMetric').textContent=modeNames[r.mode?.mode]||'未知';$('armModeText').textContent=modeNames[r.mode?.mode]||'未知';$('sdkState').textContent=state.connected?'在线 · 127.0.0.1:50051':'离线';$('driveState').textContent=state.drive?.enabled?(state.drive.active?'正在遥控':'遥控待命'):'未启用';$('driveModeButton').textContent=state.drive?.enabled?'结束速度遥控':'启用速度遥控';$('driveModeButton').classList.toggle('primary',!state.drive?.enabled);$('driveModeButton').classList.toggle('danger',!!state.drive?.enabled);$('estopState').classList.toggle('alarm',!!state.estopped);$('estopState').textContent=state.estopped?'急停已激活':state.connected&&state.estopped===false?'未激活':'待确认';$('sampleAge').textContent=fmt(Math.max(0,Date.now()/1000-(state.sample_time||0)),1)+' s';$('methodCount').textContent=state.sdk_methods||'—';$('claimButton').textContent=state.mine?'释放控制':'接管控制';$('readonlyBanner').classList.toggle('owned',!!state.mine);$('readonlyBanner').querySelector('strong').textContent=state.mine?'控制会话已建立':state.owned?'其他操作者控制中':'只读监控中';$('readonlyBanner').querySelector(':scope > div > span').textContent=state.mine?'按钮会真实控制机器人。松开底盘按键自动停车，断连后撤销控制权。':'相机与状态可直接查看。接管控制后，可操作机器人。';$('clock').textContent=new Date().toLocaleString('zh-CN',{hour12:false});$('errorSummary').textContent=state.fault?('控制会话异常：'+state.fault):Object.keys(state.errors||{}).length?'部分遥测读取失败：'+Object.keys(state.errors).join('、'):'';
$('liftCurrent').innerHTML=fmt(lift*100,1)+'<small>cm</small>';$('liftFill').style.height=(lift/.78*100)+'%';$('liftMarker').style.bottom=(lift/.78*100)+'%';$('headCurrent').textContent='Yaw '+fmt(deg(r.head?.yaw),2)+'° · Pitch '+fmt(deg(r.head?.pitch),2)+'°';const pos=r.odom?.pose?.pose?.position||{};const q=r.odom?.pose?.pose?.orientation||{};const yaw=Math.atan2(2*((q.w||0)*(q.z||0)+(q.x||0)*(q.y||0)),1-2*((q.y||0)**2+(q.z||0)**2));$('odomX').textContent=fmt(pos.x,3);$('odomY').textContent=fmt(pos.y,3);$('odomYaw').textContent=r.odom?.pose?.pose?.orientation?fmt(deg(yaw),1):'—';const twist=r.odom?.twist?.twist;$('odomVelocity').textContent=twist?`vₓ ${fmt(twist.linear?.x,3)} m/s  ·  ω ${fmt(twist.angular?.z,3)} rad/s`:'未获得里程计速度';if(!armsBuilt&&state.limits)buildArms();updateArmReadings();updateJob(state.job);updateWriteButtons();if(active==='logs')refreshEvents()}catch(e){$('connection').className='connection';$('connection').innerHTML='<i></i> 连接中断';state.mine=false;updateWriteButtons();clearDrive()}}
function updateJob(job){if(!job?.id){$('jobBar').classList.add('hidden');return}const running=job.state==='running';$('jobBar').classList.toggle('hidden',!running);$('jobName').textContent=({'pose-left':'左臂末端','pose-right':'右臂末端',lift:'升降柱移动',joints:'关节运动','factory-home':'原厂归位','dual-arm-home':'原厂双臂回零','arm-power':'机械臂使能切换','gripper-power':'夹爪使能切换',head:'头部转动','motor-recovery':'原厂整机恢复使能'}[job.kind]||job.kind)+' · '+Math.round((job.progress||0)*100)+'%';$('jobDetail').textContent=job.phase==='planning'?'正在求解单臂关节路径':job.phase==='checking_scene'?'正在检查路径和机械臂状态':job.phase==='vendor_homing'?'等待原厂回零完成':job.phase==='restoring_joint_control'?'正在恢复网页关节控制':job.phase==='restoring_motion_control'?'正在准备双臂、夹爪和升降控制器':job.phase==='application_recovery'?'正在解除原厂应用层急停，等待状态确认':job.phase==='checking_feedback'?'核对反馈中；正常残差不判失败':job.kind==='lift'&&job.actual!==undefined?'实测 '+fmt(job.actual*100,1)+' cm':'按设定速度执行，等待反馈';$('jobProgress').style.width=((job.progress||0)*100)+'%';if(!running&&(job.id!==lastJobId||job.state!==lastJobState)&&job.finished>state.time-10)toast(job.state==='failed'?job.error:job.state==='cancelled'?'任务已停止':job.kind==='motor-recovery'?'整机使能成功，请先点击「释放控制」，再点击「接管控制」。':job.kind.startsWith('gripper-')&&job.kind!=='gripper-power'?'夹爪目标已发送':job.kind==='joints'?'指令发送完成，保留最终目标继续跟随':'任务已完成',job.state==='failed');if(job.id===lastJobId&&job.state!==lastJobState&&!running&&['arm-power','gripper-power','motor-recovery','factory-home','dual-arm-home'].includes(job.kind)){refreshControllers(true);refreshArmPower(true)}lastJobId=job.id;lastJobState=job.state}
function clearDrive(){if(driveTimer)clearInterval(driveTimer);driveTimer=null;driveDirection=null;document.querySelectorAll('.drive-button').forEach(b=>b.classList.remove('pressed'))}
async function driveStop(){
 const wasDriving=!!driveDirection||!!driveRequest;
 clearDrive();
 if(!wasDriving||!state.mine)return;
 try{
  if(driveRequest)await driveRequest;
  if(!driveDirection&&state.mine)await post('/api/drive',{x:0,yaw:0});
 }catch(e){toast(e.message,true)}
}
function driveStart(direction){
 try{
  requireMine();
  if(!state.drive?.enabled)throw Error('请先启用底盘速度遥控');
  if(driveDirection===direction)return;
  clearDrive();
  driveDirection=direction;
  const send=()=>{
   if(driveRequest||driveDirection!==direction)return;
   const x=Number($('linearSpeed').value)*(direction==='forward'?1:direction==='back'?-1:0);
   const yaw=Number($('angularSpeed').value)*(direction==='left'?1:direction==='right'?-1:0);
   driveRequest=post('/api/drive',{x,yaw}).catch(e=>{
    if(driveDirection===direction)clearDrive();
    toast(e.message,true);
   }).finally(()=>{driveRequest=null});
  };
  document.querySelector('[data-drive="'+direction+'"]')?.classList.add('pressed');
  send();
  driveTimer=setInterval(send,100);
 }catch(e){toast(e.message,true)}
}
document.querySelectorAll('[data-drive]').forEach(b=>{b.addEventListener('pointerdown',e=>{e.preventDefault();b.setPointerCapture(e.pointerId);driveStart(b.dataset.drive)});b.addEventListener('pointerup',driveStop);b.addEventListener('pointercancel',driveStop);b.addEventListener('lostpointercapture',driveStop);b.addEventListener('contextmenu',e=>e.preventDefault())});
window.addEventListener('blur',driveStop);document.addEventListener('visibilitychange',()=>{if(document.hidden)driveStop();syncCameras();if(!document.hidden)refreshStatus()});
window.addEventListener('keydown',e=>{if(/INPUT|TEXTAREA|SELECT/.test(e.target.tagName)||document.querySelector('dialog[open]'))return;if(e.code==='Escape'){e.preventDefault();stopAll()}else if(e.code==='Space'){if(e.ctrlKey)return;if(e.target.closest('button,a,[role=button],[contenteditable=true]'))return;e.preventDefault();if(!e.repeat)emergency()}else if(active==='chassis'){const d={KeyW:'forward',KeyS:'back',KeyA:'left',KeyD:'right'}[e.code];if(d){e.preventDefault();driveStart(d)}}});window.addEventListener('keyup',e=>{if(['KeyW','KeyS','KeyA','KeyD'].includes(e.code))driveStop()});
async function moveLift(){requireMine();const target=Number($('liftTarget').value)/100;if(await confirmAction('移动升降柱',`从 ${fmt(state.readings?.lift?.position*100,1)} cm 移动到 ${fmt(target*100,1)} cm。请确认双臂和桌面不会阻挡升降路径。`)){await post('/api/lift',{target,speed:Number($('liftSpeed').value)/100});toast('升降任务已启动')}}
async function jogLift(delta){requireMine();const current=state.readings?.lift?.position;if(!Number.isFinite(current))throw Error('升降反馈不可用');await post('/api/lift',{target:Math.max(0,Math.min(.78,current+delta)),speed:Number($('liftSpeed').value)/100})}
function copyLift(){const value=fmt(state.readings?.lift?.position*100,1);$('liftTarget').value=value;$('liftSlider').value=value;$('liftTargetOutput').value=value+' cm'}
async function moveHead(yaw,pitch){requireMine();await post('/api/head',{yaw:yaw??Number($('headYaw').value),pitch:pitch??Number($('headPitch').value),speed_deg_s:Number($('headSpeed').value)});toast('头部任务已提交，等待执行结果')}
function copyHead(){const h=state.readings?.head||{};$('headYaw').value=deg(h.yaw||0);$('headPitch').value=deg(h.pitch||0);$('headYawOutput').value=fmt(deg(h.yaw),2)+'°';$('headPitchOutput').value=fmt(deg(h.pitch),2)+'°'}
// These tabs only change visible fields. Mode switches still require explicit action.
for (const button of document.querySelectorAll('#armTabs button')) {
 button.addEventListener('click', () => {
  $('armCards').dataset.pane = button.dataset.pane;
  for (const tab of $('armTabs').children) tab.setAttribute('aria-pressed',String(tab===button));
  $('panelScroll').scrollTop=0;
 });
}
function buildArms(){armsBuilt=true;$('armCards').innerHTML=['left','right'].map(side=>{const info=state.limits[side];return `<article class="card"><div class="card-heading"><h3>${side==='left'?'左':'右'}臂</h3></div><div class="arm-pane power"><div class="button-row"><span id="${side}PowerState" class="badge">使能状态读取中</span><button class="button write" onclick="setArmPower('${side}',false)">失能</button></div><p class="subtle">失能仅作用于本侧六个关节，请先托住机械臂。使能/恢复请使用右上角统一入口，涉及双臂及升降柱。</p></div><div id="${side}Live" class="arm-live"></div><div class="arm-pane joint"><div class="arm-section-title">关节目标 / °</div><div class="joint-inputs">${Array.from({length:6},(_,i)=>`<div class="joint-row"><span>J${i+1}</span><input id="${side}J${i}Slider" type="range" min="${deg(info.lower[i])}" max="${deg(info.upper[i])}" step=".1" value="0" oninput="document.getElementById('${side}J${i}').value=this.value"><input aria-label="${side==='left'?'左':'右'}臂 J${i+1} 目标角度" id="${side}J${i}" type="number" min="${deg(info.lower[i])}" max="${deg(info.upper[i])}" step="any" value="0" oninput="document.getElementById('${side}J${i}Slider').value=this.value"></div>`).join('')}</div><label>关节速度 / °·s⁻¹<input id="${side}JointSpeed" type="number" value="64.17" min=".2" max="64.17" step="any"></label><div class="button-row"><button class="button primary write" onclick="applyJoints('${side}')"><svg class="icon" aria-hidden="true"><use href="#i-play"/></svg>${side==='left'?'左':'右'}臂执行</button><button class="button ghost" onclick="copyJoints('${side}')"><svg class="icon" aria-hidden="true"><use href="#i-copy"/></svg>填入实测</button><button class="button write" onclick="jointHome('${side}')"><svg class="icon" aria-hidden="true"><use href="#i-zero"/></svg>${side==='left'?'左':'右'}臂归零</button></div></div><div class="arm-pane pose"><div class="arm-section-title">末端目标 · 单臂逆解 / neutral</div><div class="pose-grid">${['X / m','Y / m','Z / m','Roll / °','Pitch / °','Yaw / °'].map((label,i)=>`<label>${label}<input id="${side}P${i}" type="number" value="0" step="any"></label>`).join('')}</div><div class="field-grid"><label>末端平移速度 / cm·s⁻¹<input id="${side}PoseSpeed" type="number" value="30" min=".2" max="30" step="any"></label><label>末端角速度 / °·s⁻¹<input id="${side}AngularSpeed" type="number" value="57.295" min="1" max="57.295" step="any"></label></div><div class="button-row"><button class="button primary write" onclick="applyPose('${side}')">${side==='left'?'左':'右'}臂执行末端目标</button><button class="button ghost" onclick="copyPose('${side}')"><svg class="icon" aria-hidden="true"><use href="#i-copy"/></svg>填入当前位姿</button></div></div><div class="arm-pane power"><div class="arm-section-title">夹爪使能</div><div class="button-row"><span id="${side}GripPowerState" class="badge">使能状态读取中</span><button class="button primary write" onclick="setGripperPower('${side}',true)">夹爪使能</button><button class="button write" onclick="setGripperPower('${side}',false)">夹爪失能</button></div><p class="subtle">仅控制本侧夹爪。失能会失去夹持力，请先取下夹持物。</p></div><div class="arm-pane grip"><div class="arm-section-title">夹爪开度 <span id="${side}GripLabel" class="mono"></span></div><label>夹爪速度 / %·s⁻¹<input id="${side}GripSpeed" type="number" value="45.05" min="1" max="45.05" step="any"></label><div class="gripper-row"><input id="${side}Grip" type="range" min="0" max="100" value="0" oninput="document.getElementById('${side}GripLabel').textContent=this.value+'%'"><button class="button write" onclick="applyGrip('${side}')">应用</button></div><div class="button-row"><button class="button write" onclick="applyGrip('${side}',0)"><svg class="icon" aria-hidden="true"><use href="#i-close"/></svg>${side==='left'?'左':'右'}爪闭合</button><button class="button write" onclick="applyGrip('${side}',100)"><svg class="icon" aria-hidden="true"><use href="#i-open"/></svg>${side==='left'?'左':'右'}爪张开</button></div><p class="subtle">百分比按本机URDF范围换算，未重新标定实物行程。不会因填入当前值而自动发送。</p></div></article>`}).join('');for(const side of ['left','right']){try{copyJoints(side);copyPose(side);const lim=state.limits[side];const g=state.readings?.[side+'_grip']?.position;const percent=Math.max(0,Math.min(100,100*(g-lim.gripper_closed_rad)/(lim.gripper_open_rad-lim.gripper_closed_rad)));$(side+'Grip').value=percent;$(side+'GripLabel').textContent=fmt(percent,0)+'%'}catch{}}updateWriteButtons()}
function updateArmReadings(){if(!armsBuilt)return;for(const side of ['left','right']){const r=state.readings||{},j=r[side+'_joints'];const grip=r[side+'_grip']?.position;$(side+'Live').textContent=j?'实测关节 °  '+j.position.map(x=>fmt(deg(x),1)).join('  ')+'\n夹爪原始开度 '+fmt(grip,3):'关节反馈不可用'}}
function copyJoints(side){const q=state.readings?.[side+'_joints']?.position;if(!q)throw Error('关节反馈不可用');q.forEach((v,i)=>{$(side+'J'+i).value=fmt(deg(v),2);$(side+'J'+i+'Slider').value=deg(v)})}
function qToEuler(q){const x=q.x||0,y=q.y||0,z=q.z||0,w=q.w||0;return [Math.atan2(2*(w*x+y*z),1-2*(x*x+y*y)),Math.asin(Math.max(-1,Math.min(1,2*(w*y-z*x)))),Math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))]}
function copyPose(side){const p=state.readings?.[side+'_pose']?.pose;if(!p)throw Error('末端反馈不可用');const values=[p.position.x,p.position.y,p.position.z,...qToEuler(p.orientation).map(deg)];values.forEach((v,i)=>$(side+'P'+i).value=fmt(v,i<3?5:2))}
async function applyPose(side){
 requireMine();
 if(state.readings?.mode?.mode!==1)throw Error('请先切换到关节模式，单臂末端控制使用关节逆解');
 const inputs=Array.from({length:6},(_,i)=>$(side+'P'+i));
 if(inputs.some(el=>!Number.isFinite(el.valueAsNumber)))throw Error('请完整填写末端目标');
 const values=inputs.map(el=>el.valueAsNumber);
 const name=side==='right'?'右臂':'左臂';
 const body={side,frame:side+'_arm_neutral',execution:'single_arm_ik',xyz:values.slice(0,3),
  rpy:values.slice(3).map(rad),speed:Number($(side+'PoseSpeed').value)/100,
  angular_speed:rad($(side+'AngularSpeed').value),profile:'skydive'};
 if(await confirmAction(name+' · 单臂末端运动',`仅向${name}发送关节目标，坐标系 ${body.frame}。XYZ（米） ${body.xyz.join(' / ')}，RPY（度） ${values.slice(3).join(' / ')}。请确认两臂已静止，路径无障碍，现场可立即急停。`))
  await post('/api/pose',body);
}
async function applyJoints(side){requireMine();if(await confirmAction('执行关节运动','将按设定的6个关节角移动所选机械臂，速度按面板设置；请确认活动空间。'))await post('/api/joints',{profile:'skydive',side,targets:[Array.from({length:6},(_,i)=>rad($(side+'J'+i).value))],speed:rad($(side+'JointSpeed').value)})}
async function homeDualArms(){
 requireMine();
 if(await confirmAction('双臂回零','按原厂轨迹让双臂回零，速度由原厂控制器决定。请确认双臂活动空间。回零期间点击停止会触发急停。')){
  await post('/api/arms/home',{confirmed:true});
  await refreshStatus();
 }
}
async function jointHome(side){
 requireMine();
 const speed=Number($(side+'JointSpeed').value);
 if(!Number.isFinite(speed)||speed<.2||speed>64.17)throw Error('回0速度需为0.2至64.17°/秒');
 if(await confirmAction('机械臂关节归零',`将所选机械臂的6个关节移动到0 rad，速度${speed}°/秒，不写夹爪。请确认运动空间，并先切换到关节位置模式。`)){
  await post('/api/joints',{profile:'skydive',sides:[side],targets:[[0,0,0,0,0,0]],speed:rad(speed)});
 }
}
async function applyGrip(side,percent){requireMine();const p=percent??Number($(side+'Grip').value);const lim=state.limits[side];await post('/api/gripper',{profile:'skydive',side,target:lim.gripper_closed_rad+(lim.gripper_open_rad-lim.gripper_closed_rad)*p/100,speed:(lim.gripper_open_rad-lim.gripper_closed_rad)*Number($(side+'GripSpeed').value)/100})}
async function setMode(kind,value){requireMine();if(await confirmAction('切换机器人模式','模式将立即应用到机器人。重力补偿可能改变机械臂保持力，请确认现场条件。')){await post('/api/mode',{kind,value:Number(value)});toast('模式已应用');await refreshStatus();refreshControllers(true)}}
async function rpcCall(key,data,confirmWrite=false){const item=catalog.find(x=>x.key===key);if(!item)throw Error('当前SDK未提供 '+key);if(!item.readonly){requireMine();if(confirmWrite&&!await confirmAction('执行 SDK 操作',key+' 将直接作用于机器人。'))return}const r=await post('/api/rpc',{key,data});toast('调用成功：'+key.split('/')[1]);return r}
async function navigatePosition(global){requireMine();if(!await confirmAction('开始底盘位置导航','机器人会移动到设定位置，请确认路线与障碍物。'))return;await post('/api/mode',{kind:'navigation',value:0});await post('/api/mode',{kind:'chassis',value:global?0:1});await rpcCall('ChassisController/'+(global?'MoveToGlobalPosition':'MoveToRelativePosition'),{x:Number($('navX').value),y:Number($('navY').value),yaw:rad($('navYaw').value)})}
async function setVirtualZero(){const p=await rpcCall('ChassisController/GetGlobalPosition',{});if(await confirmAction('设定虚拟零点','把当前位置设为后续相对导航的坐标零点。'))await rpcCall('ChassisController/SetVirtualZeroPoint',p)}
async function listMaps(){$('mapOutput').textContent=pretty(await rpcCall('Navigation/GetMapList',{}))}
async function localize(){await rpcCall('Navigation/StartLocalization',{map_name:$('mapId').value,use_init_pose:false},true)}
async function systemInfo(){const out={};for(const key of ['System/GetStaticInfo','System/GetDynamicInfo','RobotStatus/GetRobotStatus']){try{out[key]=await post('/api/rpc',{key,data:{}})}catch(e){out[key]={error:e.message}}}$('systemInfo').textContent=pretty(out)}
function rawTelemetry(){$('rawTelemetry').textContent=pretty(state)}
function makeSensorButtons(){const candidates=catalog.filter(m=>m.readonly&&!m.client_stream&&(/^(Imu|RadarService|Tof|Ultrasonic|DepthPoints|TfBridge)\//.test(m.key)||/Get(MotorStatus|WrenchExtWorld|WrenchExtLocal|AllJointStates)$/.test(m.method)));$('sensorButtons').innerHTML=candidates.map(m=>`<button class="sensor-button" data-key="${esc(m.key)}" onclick="sampleSensor(this.dataset.key)">${esc(serviceNames[m.service]||m.service)} · ${esc(m.method.replace(/^Get/,''))}<small>${esc(m.key)}</small></button>`).join('')||'<p>没有可映射的传感器接口</p>'}
async function sampleSensor(key){$('sensorTitle').textContent=key;$('sensorOutput').textContent='正在读取…';try{$('sensorOutput').textContent=pretty(await post('/api/rpc',{key,data:{}})).slice(0,80000)}catch(e){$('sensorOutput').textContent=e.message;toast(e.message,true)}}
function initSdk(){const services=[...new Set(catalog.map(x=>x.service))].sort();$('sdkService').innerHTML=services.map(s=>`<option value="${esc(s)}">${esc(serviceNames[s]||s)} · ${esc(s)}</option>`).join('');filterMethods();makeSensorButtons()}
function filterMethods(){const methods=catalog.filter(x=>x.service===$('sdkService').value);$('sdkMethod').innerHTML=methods.map(x=>`<option value="${esc(x.key)}">${esc(x.method)}${x.stream?' · 流采样':''}</option>`).join('');selectMethod()}
function method(){return catalog.find(x=>x.key===$('sdkMethod').value)}
function fieldTemplate(f){if(f.repeated)return [];if(f.fields)return Object.fromEntries(f.fields.map(v=>[v.name,fieldTemplate(v)]));if(f.enum)return Object.values(f.enum)[0];if(f.type===9||f.type===12)return '';if(f.type===8)return false;return 0}
function selectMethod(){const m=method();if(!m)return;$('sdkMethodMeta').textContent=(m.readonly?'只读':'写入 · 需要控制权')+(m.stream?' / 单条流采样':' / 单次请求')+' · '+m.input.split('.').pop();$('sdkJson').value=pretty(Object.fromEntries(m.fields.map(f=>[f.name,fieldTemplate(f)])));$('sdkForm').innerHTML=m.fields.length?'<p class="subtle">填写表单或展开下方JSON编辑器。</p>':'<p class="subtle">此接口不需要请求参数。</p>';function render(fields,path='',depth=0){let text='';for(const f of fields){const key=path?path+'.'+f.name:f.name;if(f.fields&&!f.repeated){text+=`<div class="schema-group"><p class="subtle">${esc(f.name)}</p>${render(f.fields,key,depth+1)}</div>`;continue}text+=`<label>${esc(f.name)}${f.repeated?' · JSON数组':''}`;if(f.enum){text+=`<select data-field="${key}" data-type="enum">${Object.entries(f.enum).map(([k,v])=>`<option value="${v}">${esc(k)} (${v})</option>`).join('')}</select>`}else if(f.type===8&&!f.repeated){text+=`<select data-field="${key}" data-type="bool"><option value="false">false</option><option value="true">true</option></select>`}else{text+=`<input data-field="${key}" data-type="${f.repeated?'array':(f.type===9||f.type===12)?'string':'number'}" value="${f.repeated?'[]':(f.type===9||f.type===12)?'':'0'}">`}text+='</label>'}return text}$('sdkForm').innerHTML+=render(m.fields);$('sdkForm').querySelectorAll('[data-field]').forEach(el=>el.addEventListener('input',()=>{try{let data={};for(const e of $('sdkForm').querySelectorAll('[data-field]')){let target=data,parts=e.dataset.field.split('.');for(const k of parts.slice(0,-1))target=target[k]||(target[k]={});let v=e.value;if(e.dataset.type==='number'||e.dataset.type==='enum')v=Number(v);if(e.dataset.type==='bool')v=v==='true';if(e.dataset.type==='array')v=JSON.parse(v);target[parts.at(-1)]=v}$('sdkJson').value=pretty(data)}catch{}}))}
async function executeSdk(){const m=method();if(!m)return;if(m.client_stream)throw Error('此接口需要上传流，当前工作台不支持客户端流调用');let data;try{data=JSON.parse($('sdkJson').value)}catch{throw Error('请求JSON格式无效')}if(!m.readonly){requireMine();if(!await confirmAction('调用写入接口',m.key+' 将直接作用于机器人，请核对请求参数。'))return}$('sdkOutput').textContent='调用中…';try{$('sdkOutput').textContent=pretty(await post('/api/rpc',{key:m.key,data})).slice(0,100000)}catch(e){$('sdkOutput').textContent=e.message;throw e}}
async function refreshEvents(){try{const events=await api('/api/events');$('eventLog').innerHTML=events.slice().reverse().map(e=>`<div class="event ${e.error||e.kind.includes('failed')||e.kind.includes('error')?'error':''}"><time>${new Date(e.time*1000).toLocaleTimeString('zh-CN',{hour12:false})}</time><strong>${esc(e.kind)}</strong><span>${esc(pretty(Object.fromEntries(Object.entries(e).filter(([k])=>!['id','time','kind'].includes(k)))))}</span></div>`).join('')||'<p class="subtle">暂无操作记录，连接网页不会自动移动机器人。</p>'}catch{}}
async function copyText(text){try{await navigator.clipboard.writeText(text);toast('已复制')}catch{toast('此浏览器环境不支持剪贴板，请手动选择文本复制',true)}}
function showHelp(){confirmAction('控制说明','无需PIN，点击接管控制即可建立独占会话。底盘按住移动、松开停止，网络中断会自动停车。关节、末端、升降目标需要点击执行才发送。急停调用原厂接口，不等于物理急停开关。')}
async function refreshControllers(force=false){if(document.hidden||!['arms','modes'].includes(active))return;const now=Date.now();if(!force&&now-lastControllerRefresh<(state.mine?5000:15000))return;lastControllerRefresh=now;try{const c=await api('/api/controllers');const activeNames=Object.entries(c).filter(([k,v])=>v==='active'&&(/arm_joint_controller|cartesian_controller|wbc_controller|trajectory_controller/.test(k))).map(([k])=>k);$('controllerStatus').textContent='实际激活：'+(activeNames.join('、')||'无机械臂运动控制器')}catch(e){$('controllerStatus').textContent=e.message}}
async function init(){go(location.hash.slice(1)||'arms');await refreshStatus();try{catalog=await api('/api/catalog');initSdk()}catch(e){toast(e.message,true)}setInterval(refreshStatus,750);setInterval(refreshControllers,5000);setInterval(refreshArmPower,5000);refreshControllers();refreshArmPower();setInterval(()=>{if(controlToken&&state.mine)post('/api/control/heartbeat',{}).catch(e=>{driveStop();toast(e.message,true)})},3000)}
init();

async function playAudio(){requireMine();const file=$('audioFile').files[0];if(!file)throw Error('请选择音频文件');if(file.size>4*1024*1024)throw Error('文件不能超过4MB');const content=await new Promise((resolve,reject)=>{const r=new FileReader();r.onload=()=>resolve(r.result.split(',')[1]);r.onerror=reject;r.readAsDataURL(file)});await rpcCall('Audio/PlayAudio',{audio_bytes:content,file_name:file.name,format:file.name.split('.').pop(),volume:Number($('audioVolume').value),block:false,priority:2,cache:false,timeout_s:30});}

async function refreshArmPower(force=false){
 if(document.hidden||active!=='arms'||!armsBuilt||armPowerReading)return;
 const now=Date.now();if(!force&&now-lastArmPowerRefresh<(state.mine?5000:15000))return;lastArmPowerRefresh=now;
 armPowerReading=true;
 try{const data=await api('/api/arms/power');for(const side of ['left','right']){
 for(const [component,id] of [[side+'_arm',side+'PowerState'],[side+'_arm_gripper',side+'GripPowerState']]){const c=data.components[component];$(id).textContent=c?.id===3?'组件已激活 · 电机未核实':c?.id===2?'组件已失能':'状态：'+(c?.label||'未知')}
 }try{const native=await api('/api/motors/status');$('motorSafetyStatus').textContent=native.safety.state===0?'原厂安全控制器：工作状态':('原厂安全状态 '+native.safety.state+'：'+(native.safety.error||'尚未进入工作状态'))}catch(e){$('motorSafetyStatus').textContent='原厂电机状态读取失败：'+e.message}
 }catch(e){for(const side of ['left','right'])for(const suffix of ['PowerState','GripPowerState'])if($(side+suffix))$(side+suffix).textContent='使能状态读取失败'}finally{armPowerReading=false}
}
async function setArmPower(side,enabled){
 requireMine();const name=side==='left'?'左臂':'右臂';
 if(!await confirmAction(name+(enabled?'使能':'失能'),enabled?'确认机械臂周围空间安全。使能后请重新应用所需控制模式，再执行目标。':'确认已托住空载机械臂，失能后六个关节会失去保持力。夹爪不会随之松开。'))return;
 await post('/api/arms/power',{side,enabled,confirmed:true});toast(name+'切换请求已提交');
 setTimeout(()=>refreshArmPower(true),2000);
}

async function setGripperPower(side,enabled){
 requireMine();const name=side==='left'?'左夹爪':'右夹爪';
 if(!await confirmAction(name+(enabled?'使能':'失能'),enabled?'确认夹爪活动范围内无人手或障碍物。仅使能本侧夹爪。':'确认已取下夹持物，失能后夹爪会失去夹持力，物体可能掉落。机械臂保持原状态。'))return;
 await post('/api/grippers/power',{side,enabled,confirmed:true});toast(name+'切换请求已提交');
 setTimeout(()=>refreshArmPower(true),2000);
}

async function recoverMotors(){
 if(!state.mine)throw Error('请先接管控制');
 if(state.fault||!state.connected)throw Error('SDK控制会话异常或机器人离线，请先检查连接');
 if(state.job?.state==='running')throw Error('请先停止当前任务');
 if(!await confirmAction('原厂整机恢复使能','使能涉及双臂和升降柱，控制台不会发送回零指令。恢复保持力或初始化时仍可能发生移动，请清空活动范围。恢复中按停止将触发急停。成功后请先点击「释放控制」，再点击「接管控制」。'))return;
 await post('/api/motors/recover',{confirmed_scope:'whole_robot'});toast('整机恢复已提交，等待原厂及应用层状态确认');
}
