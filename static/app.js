'use strict';
const $ = id => document.getElementById(id);
const canvas = $('map'), stage = $('map-stage'), ctx = canvas.getContext('2d');
const owner = sessionStorage.hongtuOwner || (sessionStorage.hongtuOwner = crypto.randomUUID ? crypto.randomUUID() : `web-${Date.now()}-${Math.random()}`);
let state = null, connected = false, mode = 'browse', selected = null, image = null, imageVersion = -1;
let zoom = 1, pan = {x:0,y:0}, viewport = {w:0,h:0}, pointer = null, fitted = false, loadingMap = false;
let toastTimer, busy = false, lastGood = 0, heartbeatBlocked = false, heartbeatEpoch = 0;
let staticObstacles=null,obstacleVersion=-1,obstacleLoading=false;
let showStaticObstacles=true,showLocalObstacles=true,showLive3DObstacles=true;
let liveVersion=-1,loadingLive=false,liveRequest=0;
let render3D=true, viewer=null, cloudVersion=-1, loadingCloud=false, cloudError=null;
try { viewer=new Hongtu3D.Viewer($('cloud3d')); viewer.onLost=()=>{cloudError='WebGL 上下文已丢失，请刷新页面';setView('2d');}; }
catch(e) {render3D=false;cloudError='当前浏览器无法启用 WebGL 三维显示';$('cloud3d').style.display='none';}
const labels = [['ros','ROS 核心'],['lidar','激光雷达'],['map','导航地图'],['localization','实时定位'],['planner','路径规划'],['adapter','运动控制'],['collision_map','实时避障地图']];
for (const [key,label] of labels) {
  const div = document.createElement('div'); div.className='check'; div.id=`check-${key}`;
  const icon=document.createElement('i'), text=document.createElement('span');text.textContent=label;div.append(icon,text);$('checks').append(div);
}
function toast(text,error=false) { $('toast').textContent=text;$('toast').className=`toast${error?' error':''}`;clearTimeout(toastTimer);toastTimer=setTimeout(()=>$('toast').classList.add('hidden'),4500); }
async function api(route,body={},timeout=4000) {
  const requestEpoch=heartbeatEpoch;
  const response = await fetch(`/api/${route}`,{method:'POST',headers:{'Content-Type':'application/json','X-Hongtu-Client':'web-v1'},body:JSON.stringify({owner,...body}),signal:AbortSignal.timeout(timeout)});
  let result;try{result=await response.json();}catch(e){if(response.ok)throw e;result={};}if(!response.ok){const error=new Error(result.error||'请求失败');error.status=response.status;throw error;}if(route==='arm'&&requestEpoch===heartbeatEpoch){heartbeatEpoch++;heartbeatBlocked=false;syncHeartbeat(true);}return result;
}
function number(value,digits=2){return Number.isFinite(value)?value.toFixed(digits):'—';}
function setMode(next){mode=next;selected=null;document.querySelectorAll('[data-mode]').forEach(b=>b.classList.toggle('active',b.dataset.mode===mode));canvas.classList.toggle('selecting',mode!=='browse');$('task-title').textContent=mode==='zone'?'区域标注':mode==='edit'?'点云编辑':mode==='relocate'?'手动定位':'导航任务';$('task-help').textContent=mode==='relocate'?'选择机器人实际位置，拖动设置实际朝向。':'选择目标位置，拖动设置到达后的朝向。机器人先原地转向，再朝前行走。';updateHint();$('submit').textContent=mode==='relocate'?'提交定位姿态':mode==='zone'||mode==='edit'?'请在地图工作台完成操作':'下发导航目标';$('input-x').value='';$('input-y').value='';updateButtons();draw();}
function getArrivalRadius(){const value=$('arrival-radius').value;if(value==='')return NaN;const radius=Number(value);return Number.isFinite(radius)&&radius>=.15&&radius<=.5?radius:NaN;}
try{const saved=Number(sessionStorage.hongtuArrivalRadius);if(saved>=.15&&saved<=.5)$('arrival-radius').value=saved;}catch(e){}
function getSelection(){const x=$('input-x').value,y=$('input-y').value,h=$('input-yaw').value;if(x===''||y===''||h==='')return null;const p={x:Number(x),y:Number(y),yaw:Number(h)*Math.PI/180};return Object.values(p).every(Number.isFinite)?p:null;}
function updateSelection(p){selected=p;$('input-x').value=p.x.toFixed(2);$('input-y').value=p.y.toFixed(2);$('input-yaw').value=Math.round(p.yaw*180/Math.PI);updateButtons();draw();}
function updateButtons(){const viewMismatch=Boolean(state?.workspace&&!state.workspace.control_view_matches);const mine=Boolean(!heartbeatBlocked&&state?.control.enabled&&state.control.owner===owner),demo=Boolean(state?.demo);selected=getSelection();$('submit').disabled=Boolean(state?.workspace?.job?.status==='running')||viewMismatch||!['goal','relocate'].includes(mode)||(mode==='goal'&&!Number.isFinite(getArrivalRadius()))||busy||!connected||!selected||mode==='browse'||demo||(mode==='goal'&&(!mine||!state?.navigation_ready||state.control.active_goal))||(mode==='relocate'&&(!state?.checks.ros||state.map?.frame!=='map'||state.relocating||state.control.active_goal));$('cancel').disabled=!connected||!mine||!state?.control.active_goal||demo;$('arm').disabled=viewMismatch||!connected||!state?.navigation_ready||Boolean(state?.control.enabled)||demo;$('ros-start').disabled=!connected||Boolean(state?.checks.ros)||demo;$('adapter-start').disabled=!connected||!state?.checks.ros||Boolean(state?.checks.adapter)||Boolean(state?.checks.legacy_controller)||demo;$('stop').disabled=demo;$('selection-detail').textContent=selected?`${mode==='relocate'?'定位':'目标'}：${selected.x.toFixed(2)}, ${selected.y.toFixed(2)} · ${Math.round(selected.yaw*180/Math.PI)}°`:'尚未选择位置';}
function worldPixel(p){const m=state?.map;if(!m)return{x:0,y:0};const d={x:p.x-m.origin.x,y:p.y-m.origin.y},c=Math.cos(m.origin.yaw),s=Math.sin(m.origin.yaw);return{x:(c*d.x+s*d.y)/m.resolution,y:m.height-(-s*d.x+c*d.y)/m.resolution};}
function worldScreen(p){if(render3D&&viewer)return viewer.camera.project({...p,z:p.z??viewer.plane});const a=worldPixel(p);return{x:a.x*zoom+pan.x,y:a.y*zoom+pan.y};}
function screenWorld(p){if(render3D&&viewer){const result=viewer.camera.unproject(p,viewer.plane);return result?{...result,yaw:Number($('input-yaw').value||0)*Math.PI/180}:null;}const m=state?.map;if(!m)return null;const x=(p.x-pan.x)/zoom*m.resolution,y=(m.height-(p.y-pan.y)/zoom)*m.resolution,c=Math.cos(m.origin.yaw),s=Math.sin(m.origin.yaw);return{x:m.origin.x+c*x-s*y,y:m.origin.y+s*x+c*y,yaw:Number($('input-yaw').value||0)*Math.PI/180};}
function fit(){if(render3D&&viewer){viewer.fit();draw();return;}const m=state?.map;if(!m)return;zoom=Math.min((viewport.w-65)/m.width,(viewport.h-95)/m.height);pan={x:(viewport.w-m.width*zoom)/2,y:(viewport.h-m.height*zoom)/2+12};fitted=true;draw();}
function changeZoom(factor,point={x:viewport.w/2,y:viewport.h/2}){if(render3D&&viewer){viewer.camera.zoom(factor);draw();return;}const next=Math.max(.02,Math.min(80,zoom*factor));pan={x:point.x-(point.x-pan.x)*next/zoom,y:point.y-(point.y-pan.y)*next/zoom};zoom=next;draw();}
function arrow(p,color,robot=false){const a=worldScreen(p),end=worldScreen({...p,x:p.x+Math.cos(p.yaw)*.3,y:p.y+Math.sin(p.yaw)*.3});ctx.save();ctx.translate(a.x,a.y);if(robot){ctx.beginPath();ctx.arc(0,0,22,0,Math.PI*2);ctx.fillStyle=color+'1b';ctx.fill();}ctx.rotate(Math.atan2(end.y-a.y,end.x-a.x));ctx.beginPath();ctx.moveTo(14,0);ctx.lineTo(-9,-8);ctx.lineTo(-4,0);ctx.lineTo(-9,8);ctx.closePath();ctx.fillStyle=color;ctx.fill();ctx.strokeStyle='#fff';ctx.lineWidth=2;ctx.stroke();ctx.restore();}
function robotBody(p,blocked=false){
  const color=blocked?'#d83f39':'#2b6bdb',accent=blocked?'#ff776a':'#63b5ff';
  arrivalCircle(p,.28,color);
  const polygon=(points,fill)=>{ctx.beginPath();points.forEach((q,i)=>i?ctx.lineTo(q.x,q.y):ctx.moveTo(q.x,q.y));ctx.closePath();ctx.fillStyle=fill;ctx.fill();ctx.stroke();};
  ctx.save();ctx.strokeStyle=color;ctx.lineWidth=1.5;
  let bottom;
  if(render3D&&viewer){
    const box=viewer.camera.projectBox(p.x,p.y,p.yaw,viewer.plane,viewer.plane+1.32,.20,.45);
    bottom=box.bottom;const v=[...bottom,...box.top];
    const faces=[[0,3,2,1],[4,5,6,7],[0,1,5,4],[1,2,6,5],[2,3,7,6],[3,0,4,7]];
    faces.map((indices,i)=>({indices,i,depth:indices.reduce((d,j)=>d+v[j].depth,0)/4}))
      .sort((a,b)=>a.depth-b.depth).forEach(({indices,i})=>polygon(indices.map(j=>v[j]),(i===3?accent:color)+(i===1?'70':'45')));
    ctx.strokeStyle=color;ctx.lineWidth=1.7;
    for(const [a,b] of [[0,1],[1,2],[2,3],[3,0],[4,5],[5,6],[6,7],[7,4],[0,4],[1,5],[2,6],[3,7]]){
      ctx.beginPath();ctx.moveTo(v[a].x,v[a].y);ctx.lineTo(v[b].x,v[b].y);ctx.stroke();
    }
  }else{
    const c=Math.cos(p.yaw),s=Math.sin(p.yaw);
    bottom=[[-.10,-.225],[.10,-.225],[.10,.225],[-.10,.225]].map(([x,y])=>worldScreen({x:p.x+c*x-s*y,y:p.y+s*x+c*y}));
    polygon(bottom,color+'80');
  }
  ctx.strokeStyle=accent;ctx.lineWidth=3;ctx.beginPath();ctx.moveTo(bottom[1].x,bottom[1].y);ctx.lineTo(bottom[2].x,bottom[2].y);ctx.stroke();
  // World-scaled heading arrow starts at the physical front edge.
  const point=(x,y)=>worldScreen({x:p.x+Math.cos(p.yaw)*x-Math.sin(p.yaw)*y,y:p.y+Math.sin(p.yaw)*x+Math.cos(p.yaw)*y});
  const a=point(.10,0),b=point(.40,0),l=point(.30,.065),r=point(.30,-.065);
  ctx.strokeStyle=accent;ctx.lineWidth=2.5;ctx.beginPath();ctx.moveTo(a.x,a.y);ctx.lineTo(b.x,b.y);ctx.moveTo(l.x,l.y);ctx.lineTo(b.x,b.y);ctx.lineTo(r.x,r.y);ctx.stroke();ctx.restore();
}
function arrivalCircle(p,radius,color){if(!Number.isFinite(radius))return;ctx.save();ctx.beginPath();for(let i=0;i<=48;i++){const t=i*Math.PI/24,a=worldScreen({x:p.x+radius*Math.cos(t),y:p.y+radius*Math.sin(t)});if(i===0)ctx.moveTo(a.x,a.y);else ctx.lineTo(a.x,a.y);}ctx.fillStyle=color+'16';ctx.fill();ctx.strokeStyle=color;ctx.lineWidth=1.5;ctx.setLineDash([4,4]);ctx.stroke();ctx.restore();}
function pathLine(points,color,width,dash=[]){if(!points?.length)return;ctx.save();ctx.beginPath();ctx.lineWidth=width;ctx.strokeStyle=color;ctx.lineJoin='round';ctx.setLineDash(dash);points.forEach((p,i)=>{const a=worldScreen({x:p[0],y:p[1]});if(i===0)ctx.moveTo(a.x,a.y);else ctx.lineTo(a.x,a.y);});ctx.stroke();ctx.restore();}
async function loadObstacles(version){
  if(obstacleLoading)return;obstacleLoading=true;
  try{
    const response=await fetch(`/api/obstacles.json?v=${version}`,{cache:'no-store',signal:AbortSignal.timeout(2500)});
    if(!response.ok){if(response.status===404){staticObstacles=null;obstacleVersion=version;}return;}
    const data=await response.json();
    if(state?.map_version===version&&data.version===version){staticObstacles=data;obstacleVersion=version;draw();}
  }catch(e){}finally{obstacleLoading=false;}
}
function obstacleOverlay(data,color){
  if(!data||data.frame!=='map'||!Array.isArray(data.cells))return;
  const points=render3D&&viewer?viewer.camera.projectCells(data.cells,viewer.plane):data.cells.map(p=>worldScreen({x:p[0],y:p[1]}));
  const scale=render3D?viewer.camera.scale:zoom/state.map.resolution;
  const size=Math.max(2,Math.min(8,data.resolution*scale*.65));
  ctx.save();ctx.fillStyle=color;ctx.beginPath();
  for(const p of points)ctx.rect(p.x-size/2,p.y-size/2,size,size);
  ctx.fill();ctx.restore();
}
function collisionOverlay(status){
  if(!status||status.clear)return;
  ctx.save();ctx.strokeStyle='#d83f39';ctx.lineWidth=3;
  for(const issue of [status.static_issue,status.local_issue]){
    if(!issue)continue;
    if(render3D&&viewer){
      const column=viewer.camera.projectColumn(issue.x,issue.y,viewer.plane,viewer.plane+1.32);
      ctx.beginPath();
      for(const face of [column.bottom,column.top]){
        ctx.moveTo(face[0].x,face[0].y);
        for(const p of face.slice(1))ctx.lineTo(p.x,p.y);
        ctx.closePath();
      }
      for(let i=0;i<4;i++){ctx.moveTo(column.bottom[i].x,column.bottom[i].y);ctx.lineTo(column.top[i].x,column.top[i].y);}
      ctx.stroke();ctx.beginPath();ctx.arc(column.cap.x,column.cap.y,6,0,Math.PI*2);ctx.stroke();
      continue;
    }
    const p=worldScreen({x:issue.x,y:issue.y});
    ctx.strokeRect(p.x-7,p.y-7,14,14);ctx.beginPath();ctx.arc(p.x,p.y,12,0,Math.PI*2);ctx.stroke();
  }
  ctx.restore();
}
function dynamicObstacleOverlay(actors){
  for(const actor of actors||[]){
    if(!actor.moving||actor.age>=.55||![actor.x,actor.y,actor.vx,actor.vy,actor.radius].every(Number.isFinite))continue;
    ctx.save();ctx.strokeStyle='#d58a16';ctx.fillStyle='#d58a1625';ctx.lineWidth=2;ctx.setLineDash([]);
    if(render3D&&viewer){
      const shape=viewer.camera.projectActor(actor,viewer.plane);
      for(const ring of [shape.bottom,shape.top]){ctx.beginPath();ring.forEach((p,i)=>i?ctx.lineTo(p.x,p.y):ctx.moveTo(p.x,p.y));ctx.fill();ctx.stroke();}
      ctx.beginPath();for(let i=0;i<32;i+=8){ctx.moveTo(shape.bottom[i].x,shape.bottom[i].y);ctx.lineTo(shape.top[i].x,shape.top[i].y);}ctx.stroke();
    }else arrivalCircle(actor,actor.radius,'#d58a16');
    const a=worldScreen(actor),b=worldScreen({x:actor.x+actor.vx,y:actor.y+actor.vy});
    const heading=Math.atan2(b.y-a.y,b.x-a.x);
    ctx.strokeStyle='#c03a99';ctx.lineWidth=2.5;ctx.beginPath();ctx.moveTo(a.x,a.y);ctx.lineTo(b.x,b.y);
    for(const offset of [-.5,.5]){ctx.moveTo(b.x,b.y);ctx.lineTo(b.x-9*Math.cos(heading+offset),b.y-9*Math.sin(heading+offset));}ctx.stroke();ctx.restore();
  }
}
function draw(){
  const ratio=window.devicePixelRatio||1;ctx.setTransform(ratio,0,0,ratio,0,0);ctx.clearRect(0,0,viewport.w,viewport.h);
  if(render3D&&viewer){viewer.draw();if(!viewer.meta)return;}
  else{ctx.fillStyle='#f1f5f8';ctx.fillRect(0,0,viewport.w,viewport.h);ctx.beginPath();ctx.strokeStyle='#e5ecf1';ctx.lineWidth=1;for(let x=pan.x%40;x<viewport.w;x+=40){ctx.moveTo(x,0);ctx.lineTo(x,viewport.h);}for(let y=pan.y%40;y<viewport.h;y+=40){ctx.moveTo(0,y);ctx.lineTo(viewport.w,y);}ctx.stroke();if(!state?.map||!image)return;ctx.save();ctx.imageSmoothingEnabled=false;ctx.shadowColor='#29445b12';ctx.shadowBlur=18;ctx.drawImage(image,pan.x,pan.y,state.map.width*zoom,state.map.height*zoom);ctx.restore();}
  const frame=render3D?viewer.meta.frame:state.map.frame;
  if(frame==='map'&&(!state.workspace||state.workspace.control_view_matches)){
    if(showStaticObstacles&&obstacleVersion===state.map_version)obstacleOverlay(staticObstacles,'#456d8070');
    if(showLocalObstacles)obstacleOverlay(state.navigation?.local_obstacles,render3D&&showLive3DObstacles&&viewer?.liveCount?'#e76b3540':'#e76b35c0');
    dynamicObstacleOverlay(state.navigation?.dynamic_obstacles);
    collisionOverlay(state.navigation?.footprint_status);
  }
  if(frame==='map'&&(!state.workspace?.active||state.workspace.matches_active)){pathLine(state.path,'#3279e5',3);pathLine(state.local_path,'#30aa99',3);if(state.target&&state.control.active_goal){arrivalCircle(state.target,state.target.arrival_radius??.2,'#eda344');const p=worldScreen(state.target);ctx.save();ctx.beginPath();ctx.arc(p.x,p.y,13,0,Math.PI*2);ctx.strokeStyle='#e7a043';ctx.setLineDash([3,3]);ctx.stroke();ctx.restore();arrow(state.target,'#eda344');}}
  if(state.pose&&state.pose.frame===frame&&(!state.workspace||state.workspace.mode==='mapping'||state.workspace.control_view_matches)){const space=state.navigation?.rotation_space;if(space?.boundary)arrivalCircle(state.pose,space.required,space.allowed?'#7d96af':'#d27a20');robotBody(state.pose,state.navigation?.footprint_status?.clear===false);}
  if(selected){if(mode==='goal')arrivalCircle(selected,getArrivalRadius(),'#eda344');const a=worldScreen(selected);ctx.save();ctx.beginPath();ctx.arc(a.x,a.y,23,0,Math.PI*2);ctx.setLineDash([4,4]);ctx.strokeStyle=mode==='relocate'?'#25a28e':'#eda344';ctx.stroke();ctx.restore();arrow(selected,mode==='relocate'?'#25a28e':'#eda344');}
  if(window.HongtuManager)window.HongtuManager.draw(ctx);
  const metersPerPixel=render3D?1/viewer.camera.scale:state.map.resolution/zoom;const lengths=[.05,.1,.2,.5,1,2,5,10,20,50,100],len=lengths.find(v=>v/metersPerPixel>=45)||100;$('scale-line').style.width=`${len/metersPerPixel}px`;$('scale-label').textContent=`${len} m`;
}
function resize(){viewport={w:stage.clientWidth,h:stage.clientHeight};const ratio=window.devicePixelRatio||1;canvas.width=viewport.w*ratio;canvas.height=viewport.h*ratio;if(viewer)viewer.resize(viewport.w,viewport.h,ratio);if(!render3D&&!fitted&&state?.map)fit();else draw();}
new ResizeObserver(resize).observe(stage);
function eventPoint(e){const r=canvas.getBoundingClientRect();return{x:e.clientX-r.left,y:e.clientY-r.top};}
const touches=new Map();let pinch=null;
canvas.addEventListener('pointerdown',e=>{
  if(window.HongtuManager?.pointerDown(e,eventPoint(e)))return;
  if(!(render3D?viewer?.meta:state?.map))return;
  canvas.setPointerCapture(e.pointerId);const p=eventPoint(e);touches.set(e.pointerId,p);
  if(touches.size===2){const [a,b]=[...touches.values()];pinch={distance:Math.hypot(a.x-b.x,a.y-b.y),center:{x:(a.x+b.x)/2,y:(a.y+b.y)/2}};pointer=null;return;}
  const w=screenWorld(p),dragPan=mode==='browse'||e.button!==0||e.shiftKey;
  pointer={id:e.pointerId,start:p,last:p,pan:{...pan},world:w,dragPan,orbit:render3D&&mode==='browse'&&e.button===0&&!e.shiftKey};
  if(!dragPan){if(!w){pointer=null;toast('当前视角无法在选点平面上取点，请切换俯视或立体视角',true);return;}updateSelection(w);}
});
canvas.addEventListener('pointermove',e=>{
  if(window.HongtuManager?.pointerMove(e,eventPoint(e)))return;
  const p=eventPoint(e),w=screenWorld(p);if(touches.has(e.pointerId))touches.set(e.pointerId,p);
  if(pinch&&touches.size===2){const [a,b]=[...touches.values()],center={x:(a.x+b.x)/2,y:(a.y+b.y)/2},distance=Math.hypot(a.x-b.x,a.y-b.y);if(render3D&&viewer){viewer.camera.pan(center.x-pinch.center.x,center.y-pinch.center.y);if(pinch.distance>0)viewer.camera.zoom(distance/pinch.distance);draw();}else changeZoom(distance/Math.max(pinch.distance,1),center);pinch={center,distance};return;}
  if(w)$('cursor').textContent=`X ${w.x.toFixed(2)}  Y ${w.y.toFixed(2)}${render3D?'  Z '+viewer.plane.toFixed(2):''}`;
  if(!pointer||e.pointerId!==pointer.id)return;
  if(pointer.dragPan){if(render3D&&viewer){const dx=p.x-pointer.last.x,dy=p.y-pointer.last.y;if(pointer.orbit)viewer.camera.orbit(dx,dy);else viewer.camera.pan(dx,dy);pointer.last=p;}else pan={x:pointer.pan.x+p.x-pointer.start.x,y:pointer.pan.y+p.y-pointer.start.y};draw();}
  else if(w&&pointer.world){const d=Math.hypot(p.x-pointer.start.x,p.y-pointer.start.y);updateSelection({...pointer.world,yaw:d>8?Math.atan2(w.y-pointer.world.y,w.x-pointer.world.x):pointer.world.yaw});}
});
function pointerEnd(e){if(window.HongtuManager)window.HongtuManager.pointerUp(e);touches.delete(e.pointerId);pointer=null;if(touches.size<2)pinch=null;}
canvas.addEventListener('pointerup',pointerEnd);canvas.addEventListener('pointercancel',pointerEnd);canvas.addEventListener('contextmenu',e=>e.preventDefault());canvas.addEventListener('wheel',e=>{e.preventDefault();changeZoom(Math.exp(-e.deltaY*.001),eventPoint(e));},{passive:false});canvas.addEventListener('keydown',e=>{if(e.key==='Escape')setMode('browse');});
$('fit').onclick=fit;$('zoom-in').onclick=()=>changeZoom(1.3);$('zoom-out').onclick=()=>changeZoom(1/1.3);
document.querySelectorAll('[data-mode]').forEach(b=>b.onclick=()=>setMode(b.dataset.mode));for(const id of ['input-x','input-y','input-yaw'])$(id).oninput=()=>{selected=getSelection();updateButtons();draw();};
async function action(name,body={},success='操作已提交'){try{await api(name,body);toast(success);await poll();}catch(e){toast(e.message,true);}}
$('ros-start').onclick=()=>action('ros/start',{},'正在连接 ROS，稍后自动更新状态');
$('adapter-start').onclick=()=>action('adapter/start',{},'运动适配器启动中，行走仍保持关闭');
$('arm').onclick=()=>$('arm-dialog').showModal();$('arm-dialog').addEventListener('close',()=>{if($('arm-dialog').returnValue==='confirm')action('arm',{confirmed:true},'网页导航已启用，请在地图上选择目标');});
$('stop').onclick=()=>{stopHeartbeat();updateButtons();return action('stop',{},'已请求停止，并关闭网页导航');};$('cancel').onclick=()=>action('cancel',{},'已请求取消当前导航');
$('arrival-radius').oninput=()=>{const radius=getArrivalRadius();if(Number.isFinite(radius)){try{sessionStorage.hongtuArrivalRadius=radius;}catch(e){}}updateButtons();draw();};
$('submit').onclick=async()=>{if(!selected)return;const radius=getArrivalRadius();if(mode==='goal'&&!Number.isFinite(radius)){toast('到点半径须为 0.15～0.50 米',true);return;}busy=true;updateButtons();await action(mode==='relocate'?'relocate':'goal',{...selected,map_version:state.map_version,...(mode==='goal'?{arrival_radius:radius}:{})},mode==='relocate'?'已提交定位姿态，请观察定位状态':'导航目标已提交');busy=false;updateButtons();};
function render(s){state=s;syncLiveCloud();if(s.map_version!==obstacleVersion)loadObstacles(s.map_version);$('arrival-radius').disabled=Boolean(s.control.active_goal);if(s.control.active_goal&&Number.isFinite(s.target?.arrival_radius))$('arrival-radius').value=s.target.arrival_radius;$('demo-tag').classList.toggle('hidden',!s.demo);labels.forEach(([k])=>{const c=$(`check-${k}`);c.classList.toggle('ok',s.checks[k]);c.firstChild.textContent=s.checks[k]?'✓':'';});const footprintBlocked=s.navigation?.footprint_status?.blocking??(s.navigation?.footprint_status?.clear===false);$('readiness').textContent=footprintBlocked?'足迹受阻':s.navigation_ready?'导航就绪':'待准备';$('readiness').className=`chip ${footprintBlocked?'warn':s.navigation_ready?'good':'warn'}`;$('pos-x').textContent=number(s.pose?.x);$('pos-y').textContent=number(s.pose?.y);$('pos-yaw').textContent=number(s.pose?.yaw*180/Math.PI,0);$('pose-frame').textContent=s.pose?.frame||'无实时位姿';$('task-state').textContent=s.navigation.text;$('control-reason').textContent=s.control.enabled?(s.control.owner===owner?'当前页面持有控制权':'其他页面正在控制'):s.control.reason;$('arm').textContent=s.control.enabled?'网页导航已启用':'启用网页导航';$('map-empty').classList.toggle('hidden',Boolean(render3D?s.cloud:s.map));const preview=s.map?.source==='pcd_preview';$('map-kind').textContent=render3D?'三维点云':preview?'已保存点云':s.map?'二维栅格':'等待数据';$('frame').textContent=(render3D?s.cloud:s.map)?`FRAME ${(render3D?s.cloud.frame:s.map.frame).toUpperCase()}`:'FRAME —';$('map-subtitle').textContent=render3D?(s.cloud?`${s.cloud.count.toLocaleString()} 个 XYZ 点 · ${s.cloud.source==='demo'?'演示':s.cloud.source==='live_mapping'?'实时建图':'已保存地图'} · 高度着色`:'等待三维点云数据'):s.map?`${s.map.width} × ${s.map.height} px · ${s.map.resolution.toFixed(3)} m/px${s.map.topic?' · '+s.map.topic:''}`:'地图、位置与规划路径实时同步';let banner='';if(s.workspace?.mode==='mapping'){banner='实时建图中；手动遍历环境后保存，行走保持关闭。';}else if(s.workspace&&!s.workspace.control_view_matches){banner='当前为预览地图，请应用此地图后再恢复定位或导航。';}else if(preview)banner='已保存点云。导航仍需二维通行地图、有效定位与规划服务。';else if(s.map&&!s.map.navigable)banner='当前是建图栅格，仅供查看。导航需要加载 map 坐标系下的地图。';else if(s.checks.legacy_controller)banner='检测到原有运控程序，请先退出 g1_control.py，避免重复控制。';else if(s.checks.planner&&!s.checks.collision_map)banner='原生局部避障地图缺失或更新中断，暂不能导航。';else if(s.relocating)banner='正在恢复定位，请等待底层确认。';else if(!s.checks.localization&&s.map)banner='尚无有效实时定位。启动 HongTu 定位后，使用“设置定位”指定机器人位置。';if(!banner&&s.navigation?.rotation_space&&!s.navigation.rotation_space.allowed)banner=s.navigation.rotation_space.text;if(footprintBlocked&&(!s.workspace||(s.workspace.mode!=='mapping'&&s.workspace.control_view_matches)))banner=s.navigation.footprint_status.text;$('map-banner').textContent=banner;$('map-banner').classList.toggle('hidden',!banner);$('footer-status').textContent=s.demo?'演示数据 · 不连接机器人':s.checks.ros?'ROS Noetic · 状态每 0.5 秒更新':'本地部署 · 等待 ROS';$('events').replaceChildren(...s.events.slice(0,10).map(ev=>{const li=document.createElement('li');li.className=ev.level;const t=document.createElement('time');t.textContent=new Date(ev.time*1000).toLocaleTimeString('zh-CN',{hour12:false});const text=document.createElement('span');text.textContent=ev.text;li.append(t,text);return li;}));if(s.map&&s.map_version!==imageVersion&&!loadingMap){loadingMap=true;const version=s.map_version;const img=new Image();img.onload=()=>{image=img;imageVersion=version;loadingMap=false;if(!fitted)fit();else draw();};img.onerror=()=>{loadingMap=false;};img.src=`/api/map.png?v=${version}`;}if(window.HongtuManager)window.HongtuManager.render(s);if(s.cloud&&s.cloud.version!==cloudVersion&&!loadingCloud&&viewer)loadCloud(s.cloud);updateCloudStatus();updateButtons();draw();}
function updateHint(){ $('map-hint').textContent=mode==='browse'?(render3D?'左键旋转 · 右键 / Shift 拖动平移 · 滚轮缩放':'拖动平移 · 滚轮缩放'):(render3D?'在选点平面上点击 · 拖动设置朝向 · 右键平移':'点击选择位置 · 按住拖动设置朝向'); }
function syncLiveCloud(){
  if(!viewer)return;
  viewer.showLiveCloud=showLive3DObstacles;
  const meta=state?.navigation?.live_obstacles_3d;
  if(!meta||!showLive3DObstacles){liveRequest++;liveVersion=-1;viewer.clearLiveCloud();return;}
  if(render3D&&meta.version!==liveVersion&&!loadingLive)loadLiveCloud(meta);
}
async function loadLiveCloud(meta){
  loadingLive=true;const request=++liveRequest;
  try{
    const response=await fetch(`/api/live_obstacles.bin`,{cache:'no-store',signal:AbortSignal.timeout(2500)});
    if(!response.ok)throw new Error('实时点云更新中');
    const version=Number(response.headers.get('X-Live-Version'));
    const buffer=await response.arrayBuffer();
    if(request===liveRequest&&showLive3DObstacles&&state?.navigation?.live_obstacles_3d){
      viewer.setLiveCloud(new Float32Array(buffer),{...meta,version,count:buffer.byteLength/12});liveVersion=version;draw();
    }
  }catch(e){if(request===liveRequest){viewer.clearLiveCloud();liveVersion=-1;}}
  finally{loadingLive=false;}
}
function updateCloudStatus(){const meta=state?.cloud;$('cloud-status').classList.toggle('hidden',!render3D);$('cloud-status').textContent=cloudError||(!meta?'等待三维点云':loadingCloud?'正在加载三维点云…':`${(viewer?.count||meta.count).toLocaleString()} 点 · Z ${meta.bounds.min[2].toFixed(2)} 至 ${meta.bounds.max[2].toFixed(2)} m · ${meta.source==='live_mapping'?'实时建图':'已保存地图'}`);}
async function loadCloud(meta){loadingCloud=true;updateCloudStatus();try{const response=await fetch(`/api/cloud.bin?v=${meta.version}`,{signal:AbortSignal.timeout(12000)});if(!response.ok)throw new Error('三维点云加载失败，正在重试');const buffer=await response.arrayBuffer();const changed=viewer.meta?.map_id!==meta.map_id||viewer.meta?.source!==meta.source;viewer.setCloud(new Float32Array(buffer),meta);if(changed){const plane=Number.isFinite(meta.ground_z)?meta.ground_z:0;viewer.plane=plane;$('plane-z').value=plane.toFixed(2);viewer.fit();}cloudVersion=meta.version;cloudError=null;$('height-min').value=meta.bounds.min[2].toFixed(2);$('height-max').value=meta.bounds.max[2].toFixed(2);draw();}catch(e){cloudError=e.message;}finally{loadingCloud=false;updateCloudStatus();if(window.HongtuManager&&state)window.HongtuManager.render(state);}}
function setView(view){if(view!=='2d'&&(!viewer||viewer.lost)){toast(cloudError||'三维显示不可用',true);return;}render3D=view!=='2d';$('cloud3d').style.display=render3D?'block':'none';for(const name of ['iso','top','front','side','2d'])$('view-'+name).classList.toggle('active',view===name);if(render3D)viewer.preset(view);else if(!fitted)fit();updateHint();if(state)render(state);draw();}
for(const view of ['iso','top','front','side','2d'])$('view-'+view).onclick=()=>setView(view);
$('display-toggle').onclick=()=>{const panel=$('display-settings');const opening=$('display-toggle').getAttribute('aria-expanded')!=='true';panel.classList.toggle('hidden',!opening);$('display-toggle').setAttribute('aria-expanded',String(opening));resize();};
for(const [id,type] of [['show-static-obstacles','static'],['show-local-obstacles','local']]){
  $(id).checked=true;$(id).onchange=()=>{if(type==='static')showStaticObstacles=$(id).checked;else showLocalObstacles=$(id).checked;draw();};
}
$('point-size').oninput=()=>{if(viewer){viewer.pointSize=Number($('point-size').value);$('point-size-value').textContent=viewer.pointSize+' px';draw();}};
$('show-live-3d-obstacles').checked=true;
$('show-live-3d-obstacles').onchange=()=>{showLive3DObstacles=$('show-live-3d-obstacles').checked;syncLiveCloud();draw();};
$('point-density').oninput=()=>{if(viewer){viewer.setDensity(Number($('point-density').value));$('point-density-value').textContent=viewer.density+'%';updateCloudStatus();draw();}};
for(const id of ['height-min','height-max'])$(id).oninput=()=>{if(!viewer)return;const min=Number($('height-min').value),max=Number($('height-max').value);if(Number.isFinite(min)&&Number.isFinite(max)&&min<=max){viewer.heightMin=min;viewer.heightMax=max;draw();}};
$('plane-z').oninput=()=>{if(!viewer)return;const z=Number($('plane-z').value);if(Number.isFinite(z)&&Math.abs(z)<10000){viewer.plane=z;draw();}};
updateHint();if(!viewer)setView('2d');
let polling=false;async function poll(){if(polling)return;polling=true;try{const r=await fetch('/api/state',{cache:'no-store',signal:AbortSignal.timeout(2500)});if(!r.ok)throw new Error();const snapshot=await r.json();lastGood=Date.now();syncHeartbeat(false,snapshot);render(snapshot);connected=true;$('connection').textContent='控制台已连接';$('connection').className='chip good';updateButtons();}catch(e){connected=false;$('connection').textContent='状态更新中断，正在重试；仍可请求停止';$('connection').className='chip bad';updateButtons();}finally{polling=false;}}
// A failed state GET must not suppress a healthy heartbeat POST. Retry a stalled
// heartbeat within the unchanged 1.5 s server lease; never revive a rejected lease.
// Stop renewing if state feedback has been absent for 3 s, even if POST still works.
let beating=false,heartbeatTimer=null,heartbeatWorker=null;
const heartbeatDiagnostics={sent:0,ended:0,timeouts:0,retries:0,maxGap:0,rtt:0};
function stopHeartbeat(){heartbeatEpoch++;heartbeatBlocked=true;clearTimeout(heartbeatTimer);heartbeatWorker?.postMessage({stop:true,epoch:heartbeatEpoch});}
function syncHeartbeat(reset=false,snapshot=state){
  heartbeatWorker?.postMessage({owner,epoch:heartbeatEpoch,enabled:!heartbeatBlocked&&snapshot?.control.enabled&&snapshot.control.owner===owner,lastGood,reset});
  if(!heartbeatWorker&&!beating){clearTimeout(heartbeatTimer);heartbeatTimer=setTimeout(heartbeat,0);}
}
function startHeartbeatWorker(){
  if(typeof Worker==='undefined')return;
  try{
    heartbeatWorker=new Worker('/heartbeat-worker.js');
    heartbeatWorker.onmessage=({data})=>{
      if(data.epoch!==heartbeatEpoch)return;
      Object.assign(heartbeatDiagnostics,data.diagnostics);
      if(!data.ok||data.blocked)heartbeatFailed(data.blocked);
    };
    heartbeatWorker.onerror=()=>{heartbeatWorker.terminate();heartbeatWorker=null;syncHeartbeat();};
  }catch(e){heartbeatWorker=null;}
}
function heartbeatFailed(blocked=false){
  if(blocked)heartbeatBlocked=true;
  connected=false;$('connection').textContent=heartbeatBlocked?'控制权已失效，请重新启用':'心跳请求失败，正在重试；失联将自动停止';$('connection').className='chip bad';updateButtons();
}
async function heartbeat(){
  if(heartbeatWorker)return;
  clearTimeout(heartbeatTimer);
  if(beating)return;
  if(heartbeatBlocked||Date.now()-lastGood>=3000||!state?.control.enabled||state.control.owner!==owner)return;
  beating=true;let delay=250;
  const sent=Date.now();if(heartbeatDiagnostics.sent)heartbeatDiagnostics.maxGap=Math.max(heartbeatDiagnostics.maxGap,sent-heartbeatDiagnostics.sent);heartbeatDiagnostics.sent=sent;
  try{await api('heartbeat',{diagnostics:heartbeatDiagnostics},450);}
  catch(e){
    if(e.name==='TimeoutError'||e.name==='AbortError')heartbeatDiagnostics.timeouts++;
    if(e.status>=400&&e.status<500)stopHeartbeat();
    else{heartbeatDiagnostics.retries++;delay=30;}
    heartbeatFailed();
  }
  finally{beating=false;heartbeatDiagnostics.ended=Date.now();heartbeatDiagnostics.rtt=heartbeatDiagnostics.ended-sent;if(!heartbeatBlocked)heartbeatTimer=setTimeout(heartbeat,delay);}
}
startHeartbeatWorker();
// Stopping on navigation away is best effort; the server and adapter leases are authoritative.
window.addEventListener('pagehide',()=>{stopHeartbeat();if(state?.control.enabled&&state.control.owner===owner)fetch('/api/stop',{method:'POST',headers:{'Content-Type':'application/json','X-Hongtu-Client':'web-v1'},body:'{}',keepalive:true}).catch(()=>{});});
setInterval(()=>{$('clock').textContent=new Date().toLocaleTimeString('zh-CN',{hour12:false});},1000);setInterval(poll,500);poll();resize();
