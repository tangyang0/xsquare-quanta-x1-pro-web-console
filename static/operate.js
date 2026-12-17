'use strict'

const groups = [
 {name:'末端平移',hint:'基座坐标系',steps:['2 mm','10 mm','30 mm'],actions:[
 ['向前','X+'],['向后','X−'],['向左','Y+'],['向右','Y−'],['上升','Z+'],['下降','Z−']]},
 {name:'姿态旋转',hint:'末端坐标系',steps:['1°','5°','15°'],actions:[
 ['滚转','Rx−'],['滚转','Rx+'],['俯仰','Ry−'],['俯仰','Ry+'],['偏航','Rz−'],['偏航','Rz+']]},
 {name:'夹爪控制',hint:'',actions:[['张开',''],['闭合','']]}
]
const output=document.querySelector('output')
for(const {name,hint,steps,actions} of groups){
 const group=document.createElement('div')
 group.className='group'
 group.innerHTML='<div class="toolbar"><h2>'+name+'<small>'+hint+'</small></h2></div><div class="columns"></div>'
 document.querySelector('section').append(group)
 let step=steps?.[1]||''
 if(steps){
  const nav=document.createElement('nav')
  nav.setAttribute('aria-label',name+'步长')
  group.firstChild.append(nav)
  for(const value of steps){
   const b=document.createElement('button')
   b.textContent=value
   b.setAttribute('aria-pressed',value===step)
   b.onclick=()=>{
    step=value
    for(const option of nav.children)option.setAttribute('aria-pressed',option===b)
    output.textContent=name+'步长　'+step+'　·　左右臂共用'
   }
   nav.append(b)
  }
 }
 for(const side of ['左臂','右臂']){
  const panel=document.createElement('div')
  panel.className=steps?'actions':'actions grip'
  group.lastChild.append(panel)
  for(const [label,axis] of actions){
   const b=document.createElement('button')
   b.innerHTML=label+(axis?'<em>'+axis+'</em>':'')
   b.setAttribute('aria-label',[side,name,label,axis].join(' ').trim())
   b.onclick=()=>selectAction({
    side:side==='左臂'?'left':'right',axis,label,step:parseFloat(step),
    text:[side,label,axis,step].filter(Boolean).join(' ')
   })
   panel.append(b)
  }
 }
}

const $=id=>document.getElementById(id)
const keys=['x','y','z']
function target({side,axis,step,label},s){
 const body={profile:'skydive',side}
 if(!axis){
  const {gripper_closed_rad:lo,gripper_open_rad:hi}=s.limits[side]
  if(!Number.isFinite(lo)||!Number.isFinite(hi)||hi<=lo)throw Error('夹爪行程不可用')
  return ['/api/gripper',{...body,target:label==='张开'?hi:lo,speed:(hi-lo)*.4505}]
 }
 const reading=s.readings[side+'_pose'], frame=side+'_arm_neutral'
 const stamp=reading?.header?.stamp
 const time=Number(stamp?.sec)+Number(stamp?.nanosec??0)*1e-9
 if(reading?.header?.frame_id!==frame||!(s.time-time>=-.1&&s.time-time<1.4)||
    time<=(s.job?.finished||0))throw Error('等待本侧最新位姿，未发送指令')
 const {orientation,position}=reading.pose
 const xyz=keys.map(k=>position[k])
 let {x,y,z,w}=orientation
 const norm=Math.hypot(x,y,z,w)
 if(!xyz.every(Number.isFinite)||!(Math.abs(norm-1)<.005))throw Error('位姿数据无效')
 x/=norm;y/=norm;z/=norm;w/=norm
 const index='xyz'.indexOf(axis.at(-2).toLowerCase())
 const delta=step*(axis.endsWith('+')?1:-1)
 if(axis.startsWith('R')){
  // Post-multiplication rotates about the current link6 axes.
  const half=delta*Math.PI/360, c=Math.cos(half), v=[0,0,0]
  v[index]=Math.sin(half)
  const [i,j,k]=v
  ;[x,y,z,w]=[x*c+w*i+y*k-z*j,y*c+w*j+z*i-x*k,z*c+w*k+x*j-y*i,w*c-x*i-y*j-z*k]
 }else xyz[index]+=delta/1000
 const pitch=2*(w*y-z*x)
 // At gimbal lock choose yaw=0 and preserve the equivalent rotation.
 const rpy=Math.abs(pitch)>1-1e-12
  ?[2*Math.atan2(x,w),Math.sign(pitch)*Math.PI/2,0]
  :[Math.atan2(2*(w*x+y*z),1-2*(x*x+y*y)),Math.asin(pitch),
    Math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))]
 if(Math.abs(rpy[0])>Math.PI)rpy[0]-=Math.sign(rpy[0])*2*Math.PI
 if(![...xyz,...rpy].every(Number.isFinite))throw Error('目标位姿无效')
 return ['/api/pose',{...body,frame,execution:'single_arm_ik',xyz,rpy,speed:.30,angular_speed:1}]
}

let token=sessionStorage.getItem('skydive-token')||'', state={}, busy=false, pending=null
let sequence=0, generation=0, tracking='', polling=false
function message(text,error=false){
 output.textContent=text
 output.classList.toggle('warn',error)
}
async function api(path,body){
 const options={headers:{'x-control-token':token},cache:'no-store',signal:AbortSignal.timeout(body===undefined?2500:60000)}
 if(body!==undefined){
  options.method='POST'
  options.headers['Content-Type']='application/json'
  options.body=JSON.stringify(body)
 }
 const r=await fetch(path,options)
 const result=await r.json()
 if(!r.ok)throw Error(result.detail||'请求失败，请核实机器人状态')
 return result
}
function blocked(s,action){
 if(!s.connected||!s.mine||!token||s.lease_seconds<=0)return '未取得控制权或连接已断开'
 if(s.fault)return '会话异常，请释放并重新接管'
 if(s.job?.state==='running'||s.drive?.active)return '已有任务运行中'
 if(s.estopped||s.recovery_only)return '请在 8088 恢复使能'
 if(action.axis&&s.readings?.mode?.mode!==1)return '末端操作需要关节位置模式'
 return ''
}
function render(){
 const s=state
 $('status').textContent=!s.connected?'连接中断':s.estopped?'急停中':s.fault?'会话异常':s.recovery_only?'仅可恢复':s.mine?'机器人已连接 · 已接管':s.owned?'其他用户控制中':'机器人已连接 · 只读'
 $('status').classList.toggle('warn',!s.connected||!!s.estopped||!!s.fault||!!s.recovery_only)
 $('claim').textContent=s.mine?'释放控制':'接管控制'
 $('claim').disabled=busy||!!pending||(!s.mine&&(!s.connected||s.owned))
 $('home').disabled=busy||!!pending||!!blocked(s,{home:true})
 for(const b of document.querySelectorAll('.actions button')){
  const reason=blocked(s,{axis:!b.closest('.grip')})
  b.disabled=busy||!!pending||!!reason
  b.title=reason
 }
 for(const b of document.querySelectorAll('nav button'))b.disabled=!!pending||busy||s.job?.state==='running'
 if(pending&&blocked(s,pending))cancelAction()
}
function update(s){
 state=s
 const j=s.job
 if(j?.state==='running'){
  const phase={planning:'正在规划',checking_scene:'正在检查路径',moving:'正在移动',checking_feedback:'正在核对反馈'}[j.phase]||'执行中'
  message(phase+' · '+Math.round((j.progress||0)*100)+'%')
 }else if(tracking&&j?.id===tracking){
  tracking=''
  message(j.error||({succeeded:'指令执行结束，请核对画面',cancelled:'任务已停止'}[j.state]||'任务失败'),j.state==='failed')
 }else if(!s.connected)message('机器人连接不可用',true)
 else if(!s.mine)message(s.owned?'其他会话正在控制机器人':'只读监控')
 else if(!tracking&&!busy&&(s.recovery_only||s.estopped))message('运动已锁定，请检查现场状态后在 8088 恢复',true)
 else if(!busy&&!tracking&&s.readings?.mode?.mode!==1)message('末端操作需要关节位置模式',true)
 render()
}
const statusPath='/api/status?page=arms'
async function poll(){
 if(polling||busy||document.hidden)return
 polling=true
 const id=++sequence
 try{
  const s=await api(statusPath)
  if(id===sequence)update(s)
 }catch(e){if(id===sequence)update({connected:false})}
 finally{polling=false}
}
function cancelAction(){
 pending=null
 $('confirm').hidden=true
 render()
}
function selectAction(a){
 if(busy||pending||blocked(state,a))return
 pending=a
 $('prompt').textContent=a.text
 $('notice').textContent=a.home
  ?'现场机器人按原厂轨迹和速度回零，请清空双臂活动范围。Esc 将触发急停。'
  :'将驱动现场机器人，请确认双臂已静止、路径无障碍。'
 $('confirm').hidden=false
 $('cancel').focus()
 render()
}
$('cancel').onclick=cancelAction
$('home').onclick=()=>selectAction({home:true,text:'双臂回零'})
async function run(fn){
 if(busy)return
 busy=true
 sequence++
 render()
 try{await fn(generation)}
 catch(e){message(e.message,true)}
 finally{busy=false;render();void poll()}
}
$('execute').onclick=()=>{
 const action=pending
 if(!action)return
 cancelAction()
 run(async id=>{
  message('正在核对控制状态…')
  const start=performance.now()
  const s=await api(statusPath)
  if(id!==generation||document.hidden)return
  if(s.job?.id!==state.job?.id)throw Error('任务已变化，请重新核对目标')
  if(performance.now()-start>800)throw Error('状态读取延迟过高，未发送指令')
  const reason=blocked(s,action)
  if(reason)throw Error(reason)
  const [path,data]=action.home?['/api/arms/home',{confirmed:true}]
   :target(action,s)
  const result=await api(path,data)
  tracking=result.job_id
  state={...s,job:{id:tracking,state:'running'}}
  message(action.text+' · 等待执行反馈')
 })
}
$('claim').onclick=()=>run(async()=>{
 if(state.mine){
  await api('/api/control/release',{})
  token=''
  sessionStorage.removeItem('skydive-token')
 }else{
  message('正在准备控制…')
  const result=await api('/api/control/acquire',{})
  token=result.token
  sessionStorage.setItem('skydive-token',token)
  message(result.recovery_only?'请在 8088 恢复使能':'已接管 · 点击动作后核对并确认')
 }
 state={}
})
async function halt(emergency){
 generation++
 cancelAction()
 try{
  await api(emergency?'/api/estop':'/api/stop',{})
  if(emergency)state.estopped=true
  message(emergency?'已请求急停':'已请求停止运动',true)
 }catch(e){message('停止请求失败，请立即使用现场急停',true)}
 render()
 void poll()
}
$('estop').onclick=()=>halt(true)
window.addEventListener('keydown',e=>{
 if(e.code==='Space'&&e.ctrlKey)return
 if(e.code==='Space'||e.key==='Escape'){
  e.preventDefault()
  if(!e.repeat)void halt(e.code==='Space')
 }
})
function cameras(){
 for(const img of document.images){
  const note=img.nextElementSibling
  img.onload=()=>note.textContent=''
  img.onerror=()=>{if(img.hasAttribute('src'))note.textContent='视频不可用，请刷新页面'}
  if(document.hidden){img.removeAttribute('src');note.textContent='视频已暂停'}
  else if(!img.hasAttribute('src')){note.textContent='正在连接相机';img.src='/api/camera/'+img.dataset.camera}
 }
}
document.addEventListener('visibilitychange',()=>{
 generation++
 cancelAction()
 cameras()
 if(!document.hidden)void poll()
})
setInterval(()=>{if(token&&state.mine&&!document.hidden)api('/api/control/heartbeat',{}).catch(()=>update({connected:false}))},3000)
setInterval(poll,500)
render()
cameras()
void poll()
