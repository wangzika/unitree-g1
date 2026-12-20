'use strict';
// Run the actual browser script in a minimal DOM harness; no robot or browser.
const fs=require('node:fs'),vm=require('node:vm'),assert=require('node:assert/strict');
const nodes=new Map(),canvasCalls=[];
const use3D=process.argv.includes('--3d');
const useManager=process.argv.includes('--manager');
const {Camera}=require('../static/pointcloud3d.js');
class TestViewer{setLiveCloud(points,meta){this.liveCount=meta.count;this.livePoints=points;this.liveMeta=meta;}clearLiveCloud(){this.liveCount=0;}constructor(){this.camera=new Camera();this.plane=0;this.count=0;this.meta=null;}resize(w,h){this.camera.width=w;this.camera.height=h;}setCloud(points,meta){this.meta=meta;this.count=meta.count;this.camera.fit(meta.bounds);}draw(){}fit(){if(this.meta)this.camera.fit(this.meta.bounds);}preset(view){this.camera.preset(view);this.fit();}setDensity(v){this.density=v;}}
function node(id){if(nodes.has(id))return nodes.get(id);const classes=new Set();const el={id,value:id==='input-yaw'?'0':id==='arrival-radius'?'0.20':'',textContent:'',style:{},dataset:{},children:[],clientWidth:900,clientHeight:600,width:900,height:600,events:{},disabled:false,className:'',classList:{toggle(k,v){if(v)classes.add(k);else classes.delete(k);},add(k){classes.add(k);}},append(...x){this.children.push(...x);this.firstChild=this.children[0];},replaceChildren(...x){this.children=x;},addEventListener(k,fn){this.events[k]=fn;},getContext(){return new Proxy({},{get:(o,k)=>o[k]||((...args)=>{canvasCalls.push({method:k,args,fillStyle:o.fillStyle,strokeStyle:o.strokeStyle});})});},getBoundingClientRect(){return{left:0,top:0};},setPointerCapture(){},showModal(){},close(){}};nodes.set(id,el);return el;}
const tools=['browse','relocate','goal'].map(mode=>{const el=node('mode-'+mode);el.dataset.mode=mode;return el;});
const fixture={demo:false,map:{width:100,height:80,resolution:.1,origin:{x:-3,y:-2,yaw:.4},frame:'map',source:'pcd_preview',navigable:false},map_version:1,pose:null,path:[],local_path:[],checks:{ros:false,lidar:false,map:false,localization:false,planner:false,adapter:false},control:{enabled:false,owner:null,active_goal:false,reason:'未启用'},navigation:{text:'等待导航'},events:[],navigation_ready:false,relocating:false};
if(use3D)fixture.cloud={count:3,version:1,source:'saved_pcd',frame:'map',bounds:{min:[-3,-2,-1],max:[3,2,2]}};
const initialRequests=[];
const sandbox={console,Math,Number,Date,JSON,Promise,Error,sessionStorage:{},crypto:{},AbortSignal,window:{devicePixelRatio:1,addEventListener(){}},document:{getElementById:id=>[...nodes.values()].find(el=>el.id===id)||node(id),createElement:()=>node('new-'+Math.random()),querySelectorAll:()=>tools},ResizeObserver:class{observe(){}},Image:class{set src(x){if(this.onload)this.onload();}},fetch:async(url)=>(initialRequests.push(url),{ok:true,json:async()=>url.startsWith('/api/obstacles.json')?{version:1,frame:'map',resolution:.1,cells:[[0,0]]}:structuredClone(fixture),arrayBuffer:async()=>new Float32Array([0,0,0,1,2,3,-1,-2,-.5]).buffer}),setInterval:()=>0,setTimeout:()=>0,clearTimeout(){}};
if(use3D)sandbox.Hongtu3D={Viewer:TestViewer};
if(useManager){fixture.workspace={mode:'idle',job:null,active:null,matches_active:false,maps:[{id:'a'.repeat(32),name:'测试地图',version:1,points:3,has_grid:true}],selected:{manifest:{id:'a'.repeat(32),name:'测试地图',version:1,points:3,has_grid:true},version:1,annotations:{points:[],zones:[]},versions:[{version:1,reason:'创建地图'}]}};fixture.cloud.map_id='a'.repeat(32);fixture.cloud.map_version=1;fixture.quality={score:.94,fitness:.01,valid:true,auto_watch:false};node('zone-shape').value=node('edit-shape').value='rectangle';node('edit-min').value=-1;node('edit-max').value=2;node('edit-mode').value='erase';}
vm.createContext(sandbox);vm.runInContext(fs.readFileSync(require('node:path').join(__dirname,'../static/app.js'),'utf8'),sandbox);
if(useManager)vm.runInContext(fs.readFileSync(require('node:path').join(__dirname,'../static/manager.js'),'utf8'),sandbox);
(async()=>{await new Promise(setImmediate);await new Promise(setImmediate);
assert.equal(vm.runInContext('getArrivalRadius()',sandbox),.2);node('arrival-radius').value='.35';assert.equal(vm.runInContext('getArrivalRadius()',sandbox),.35);node('arrival-radius').value='.1';assert.ok(Number.isNaN(vm.runInContext('getArrivalRadius()',sandbox)));node('arrival-radius').value='.20';
assert.equal(node('map-kind').textContent,use3D?'三维点云':'已保存点云');assert.equal(node('submit').disabled,true);assert.equal(node('arm').disabled,true);
for(const p of [{x:0,y:0},{x:-4,y:-3},{x:1.25,y:2.75}]){const roundtrip=vm.runInContext(`screenWorld(worldScreen(${JSON.stringify(p)}))`,sandbox);assert.ok(Math.abs(roundtrip.x-p.x)<1e-9);assert.ok(Math.abs(roundtrip.y-p.y)<1e-9);}
if(use3D){node('view-front').onclick();assert.equal(vm.runInContext('screenWorld({x:100,y:100})',sandbox),null);node('view-top').onclick();}
tools[2].onclick();vm.runInContext('updateSelection({x:1.25,y:2.5,yaw:Math.PI/2})',sandbox);assert.equal(node('input-x').value,'1.25');assert.equal(node('input-yaw').value,90);assert.equal(node('submit').disabled,true);
tools[1].onclick();assert.equal(node('task-title').textContent,'手动定位');assert.equal(node('submit').textContent,'提交定位姿态');
vm.runInContext('connected=false;updateButtons()',sandbox);assert.equal(node('stop').disabled,false);
if(useManager){assert.equal(node('selected-map-name').textContent,'测试地图');assert.equal(node('quality-score').textContent,'0.94');node('zone-draw').onclick();const manager=sandbox.window.HongtuManager;manager.pointerDown({button:0,pointerId:9,shiftKey:false},{x:300,y:200});manager.pointerMove({pointerId:9},{x:500,y:400});manager.pointerUp({pointerId:9});assert.equal(vm.runInContext('mode',sandbox),'zone');assert.equal(node('submit').disabled,true);}
// Physical body rendering, danger color, front accent and safety envelope.
canvasCalls.length=0;vm.runInContext('robotBody({x:0,y:0,yaw:.7},true)',sandbox);
assert.equal(canvasCalls.filter(c=>c.method==='closePath').length,use3D?6:1);
assert.ok(canvasCalls.some(c=>c.method==='fill'&&c.fillStyle.startsWith('#d83f39')));
assert.ok(canvasCalls.some(c=>c.method==='stroke'&&c.strokeStyle==='#ff776a'));
assert.ok(canvasCalls.some(c=>c.method==='setLineDash'&&c.args[0][0]===4));
canvasCalls.length=0;vm.runInContext('robotBody({x:0,y:0,yaw:0},false)',sandbox);
assert.ok(canvasCalls.some(c=>c.method==='fill'&&c.fillStyle.startsWith('#2b6bdb')));
// Real 2D/3D canvas overlay paths and ready-state warnings.
assert.equal(node('show-static-obstacles').checked,true);assert.equal(node('show-local-obstacles').checked,true);
const beforeObstacles=initialRequests.filter(x=>x.startsWith('/api/obstacles.json')).length;
vm.runInContext('render(state)',sandbox);await new Promise(setImmediate);
assert.equal(initialRequests.filter(x=>x.startsWith('/api/obstacles.json')).length,beforeObstacles);
vm.runInContext(`state.navigation_ready=true;state.pose={x:0,y:0,yaw:0,frame:'map'};
  if(state.workspace)state.workspace.control_view_matches=true;
  staticObstacles={frame:'map',resolution:.1,cells:[[0,0]]};obstacleVersion=state.map_version;
  state.navigation.local_obstacles={frame:'map',resolution:.1,cells:[[.2,.3]]};
  state.navigation.footprint_status={clear:false,source:'both',text:'静态地图与实时雷达足迹受阻：格 [2, 3]',
    static_issue:{x:.2,y:.3,cell:[2,3]},local_issue:{x:.4,y:.5,cell:[4,5]}};render(state);`,sandbox);
assert.equal(node('readiness').textContent,'足迹受阻');assert.equal(node('readiness').className,'chip warn');
assert.match(node('map-banner').textContent,/静态地图与实时雷达.*\[2, 3\]/);
const overlayCount=()=>canvasCalls.filter(x=>x.method==='rect').length;
canvasCalls.length=0;vm.runInContext('draw()',sandbox);assert.equal(overlayCount(),2);
assert.equal(canvasCalls.filter(x=>x.method==='strokeRect'&&x.strokeStyle==='#d83f39').length,use3D?0:2);
if(use3D){
  canvasCalls.length=0;vm.runInContext('collisionOverlay(state.navigation.footprint_status)',sandbox);
  assert.equal(canvasCalls.filter(x=>x.method==='lineTo').length,20);
  assert.equal(canvasCalls.filter(x=>x.method==='closePath').length,4);
  assert.equal(canvasCalls.filter(x=>x.method==='arc'&&x.args[2]===6).length,2);
}
assert.ok(canvasCalls.some(x=>x.method==='stroke'&&x.strokeStyle==='#d83f39'));
node('show-static-obstacles').checked=false;canvasCalls.length=0;node('show-static-obstacles').onchange();assert.equal(overlayCount(),1);
node('show-local-obstacles').checked=false;canvasCalls.length=0;node('show-local-obstacles').onchange();assert.equal(overlayCount(),0);
assert.equal(canvasCalls.filter(x=>x.method==='strokeRect').length,use3D?0:2); // conflicts stay visible with overlays disabled
for(const id of ['show-static-obstacles','show-local-obstacles']){node(id).checked=true;node(id).onchange();}
vm.runInContext('state.navigation.footprint_status={clear:true};render(state)',sandbox);assert.equal(node('readiness').textContent,'导航就绪');
if(useManager){
  vm.runInContext(`state.workspace.selected.manifest.ground_z=-1.25;
    state.workspace.selected.manifest.obstacle_projection={min_z:-1.05,max_z:.15};
    state.workspace.selected.version++;window.HongtuManager.render(state)`,sandbox);
  assert.match(node('edit-projection').textContent,/-1.25.*-1.05.*0.15/);
  assert.equal(node('obstacle-min-z').value,'');assert.equal(node('obstacle-min-z').placeholder,'-1.05');
  node('obstacle-min-z').value='-.9';node('obstacle-min-z').oninput();
  assert.match(node('edit-projection').textContent,/-0.90.*手动/);
  let editBody;const previousFetch=sandbox.fetch;
  sandbox.fetch=async(url,options)=>{if(url==='/api/edit/preview')editBody=JSON.parse(options.body);return previousFetch(url,options);};
  node('obstacle-max-z').value='.1';await node('edit-preview').onclick();await new Promise(setImmediate);
  assert.equal(editBody.obstacle_min_z,-.9);assert.equal(editBody.obstacle_max_z,.1);
  node('obstacle-min-z').value='';node('obstacle-max-z').value='';await node('edit-preview').onclick();
  assert.equal('obstacle_min_z' in editBody,false);assert.equal('obstacle_max_z' in editBody,false);
  sandbox.fetch=previousFetch;
}
vm.runInContext('state.navigation_ready=false;state.pose=null;render(state)',sandbox);
// Live cloud fetching, version deduplication, expiry and in-flight toggles.
assert.equal(node('show-live-3d-obstacles').checked,true);
assert.match(fs.readFileSync(require('node:path').join(__dirname,'../static/index.html'),'utf8'),/id="show-live-3d-obstacles"[^>]*checked/);
if(use3D){
  const originalFetch=sandbox.fetch,liveRequests=[];
  sandbox.fetch=async(url)=>{liveRequests.push(url);return {ok:true,headers:{get:()=>String(vm.runInContext('state.navigation.live_obstacles_3d.version',sandbox))},arrayBuffer:async()=>new Float32Array([1,0,-.5]).buffer};};
  vm.runInContext("state.navigation.live_obstacles_3d={version:8,count:1,frame:'map'};render(state)",sandbox);
  await new Promise(setImmediate);
  assert.equal(vm.runInContext('viewer.liveCount',sandbox),1);
  canvasCalls.length=0;vm.runInContext("if(state.workspace)state.workspace.control_view_matches=true;state.navigation.local_obstacles={frame:'map',resolution:.1,cells:[[.2,.3]]};draw()",sandbox);
  assert.ok(canvasCalls.some(x=>x.method==='rect'&&x.fillStyle==='#e76b3540'));
  assert.equal(liveRequests.filter(x=>x==='/api/live_obstacles.bin').length,1);
  vm.runInContext('render(state)',sandbox);await new Promise(setImmediate);assert.equal(liveRequests.length,1);
  node('show-live-3d-obstacles').checked=false;node('show-live-3d-obstacles').onchange();
  assert.equal(vm.runInContext('viewer.liveCount',sandbox),0);
  node('show-live-3d-obstacles').checked=true;node('show-live-3d-obstacles').onchange();await new Promise(setImmediate);
  assert.equal(vm.runInContext('viewer.liveCount',sandbox),1);
  vm.runInContext('state.navigation.live_obstacles_3d=null;render(state)',sandbox);
  assert.equal(vm.runInContext('viewer.liveCount',sandbox),0);
  let finish;
  sandbox.fetch=()=>new Promise(resolve=>{finish=resolve;});
  vm.runInContext("state.navigation.live_obstacles_3d={version:9,count:1,frame:'map'};render(state)",sandbox);
  node('show-live-3d-obstacles').checked=false;node('show-live-3d-obstacles').onchange();
  finish({ok:true,headers:{get:()=>'9'},arrayBuffer:async()=>new Float32Array([1,0,-.5]).buffer});await new Promise(setImmediate);
  assert.equal(vm.runInContext('viewer.liveCount',sandbox),0);
  node('show-live-3d-obstacles').checked=true;
  vm.runInContext('state.navigation.live_obstacles_3d=null',sandbox);node('show-live-3d-obstacles').onchange();
  sandbox.fetch=originalFetch;
}
// Moving actors use the map projection in both 2D and 3D; stale/static tracks stay hidden.
canvasCalls.length=0;
vm.runInContext(`dynamicObstacleOverlay([{x:.7,y:.2,vx:.5,vy:-.1,radius:.2,moving:true,age:.1}])`,sandbox);
assert.ok(canvasCalls.some(c=>c.method==='stroke'&&c.strokeStyle==='#c03a99'));
assert.ok(canvasCalls.some(c=>c.method==='fill'&&c.fillStyle.startsWith('#d58a16')));
assert.ok(canvasCalls.filter(c=>c.method==='lineTo').length>30);
canvasCalls.length=0;
vm.runInContext(`dynamicObstacleOverlay([{x:1,y:0,vx:0,vy:0,radius:.2,moving:false},{x:1,y:0,vx:1,vy:0,radius:.2,moving:true,age:.6}])`,sandbox);
assert.equal(canvasCalls.length,0);
vm.runInContext(`state.navigation.dynamic_obstacles=[{x:.7,y:.2,vx:.5,vy:-.1,radius:.2,moving:true,age:0}];
  if(state.workspace)state.workspace.control_view_matches=true;draw()`,sandbox);
assert.ok(canvasCalls.some(c=>c.method==='stroke'&&c.strokeStyle==='#c03a99'));
vm.runInContext('state.navigation.dynamic_obstacles=[]',sandbox);
// Exercise the real heartbeat scheduler without enabling a robot or waiting on timers.
const run=code=>vm.runInContext(code,sandbox),requests=[],deadlines=[],schedules=[];
sandbox.setTimeout=(fn,ms)=>{schedules.push(ms);return 0;};
let abort;
sandbox.AbortSignal={timeout(ms){deadlines.push(ms);abort=new AbortController();return abort.signal;}};
const ok=()=>({ok:true,json:async()=>({})});
const own=()=>run('state.control={enabled:true,owner,active_goal:true};lastGood=Date.now();heartbeatBlocked=false;updateButtons()');
sandbox.fetch=async(url,options)=>{requests.push(url);if(url==='/api/state')throw new Error('state GET failed');return ok();};
own();await run('poll()');assert.equal(run('connected'),false);
await run('heartbeat()');assert.equal(requests.filter(x=>x==='/api/heartbeat').length,1);
assert.equal(deadlines.at(-1),450);assert.equal(schedules.at(-1),250);assert.equal(node('stop').disabled,false);assert.equal(node('submit').disabled,true);
// A hung heartbeat is bounded; concurrent ticks skip it and the next tick retries.
let pending;
sandbox.fetch=(url,options)=>{requests.push(url);pending=options.signal;return new Promise((resolve,reject)=>options.signal.addEventListener('abort',()=>reject(new Error('timeout'))));};
const first=run('heartbeat()'),count=requests.length;await run('heartbeat()');assert.equal(requests.length,count);
assert.equal(pending.aborted,false);abort.abort();await first;assert.equal(run('beating'),false);assert.equal(schedules.at(-1),30);
sandbox.fetch=async(url)=>{requests.push(url);return ok();};await run('heartbeat()');assert.equal(requests.length,count+1);
// Lease rejection is terminal, even if a late state response still says enabled.
sandbox.fetch=async(url)=>{requests.push(url);return {ok:false,status:409,json:async()=>({error:'控制权失效'})};};
await run('heartbeat()');const rejected=requests.length;await run('heartbeat()');assert.equal(requests.length,rejected);
run('render({...state,control:{enabled:true,owner,active_goal:true}})');await run('heartbeat()');assert.equal(requests.length,rejected);
sandbox.fetch=async(url)=>{requests.push(url);return ok();};await run("api('arm',{confirmed:true})");await run('heartbeat()');assert.equal(requests.at(-1),'/api/heartbeat');
// No renewal for stale feedback, disabled control, or another page's lease.
own();run('lastGood=Date.now()-3001');const stale=requests.length;
run("setView('2d')");await run('heartbeat()');assert.equal(requests.length,stale); // Cached redraws cannot refresh feedback age.
own();run("state.control.owner='other-page'");await run('heartbeat()');assert.equal(requests.length,stale);
own();run('state.control.enabled=false');await run('heartbeat()');assert.equal(requests.length,stale);
// Stop remains clickable after GET failure and prevents further lease renewal.
sandbox.fetch=async(url)=>{requests.push(url);if(url==='/api/state')throw new Error('state GET failed');return ok();};
own();run('connected=false;updateButtons()');assert.equal(node('stop').disabled,false);
await node('stop').onclick();assert.ok(requests.includes('/api/stop'));const stopped=requests.length;await run('heartbeat()');assert.equal(requests.length,stopped);
// A late arm response cannot undo a stop clicked while arm was in flight.
let finishArm;sandbox.fetch=()=>new Promise(resolve=>{finishArm=resolve;});
const arming=run("api('arm',{confirmed:true})");run('stopHeartbeat()');finishArm(ok());await arming;
assert.equal(run('heartbeatBlocked'),true);
// Worker failures use the same connection warning, and old epochs cannot
// change a newly armed session's ownership, connection state or diagnostics.
let worker;
sandbox.Worker=class{
  constructor(url){assert.equal(url,'/heartbeat-worker.js');this.messages=[];worker=this;}
  postMessage(message){this.messages.push(structuredClone(message));}
  terminate(){}
};
const workerMessage=data=>worker.onmessage({data});
own();run('connected=true;startHeartbeatWorker();syncHeartbeat()');
const oldEpoch=run('heartbeatEpoch');assert.equal(worker.messages.at(-1).epoch,oldEpoch);
workerMessage({epoch:oldEpoch,ok:false,blocked:false,diagnostics:{rtt:450}});
assert.equal(run('connected'),false);assert.equal(run('heartbeatBlocked'),false);
assert.equal(node('connection').className,'chip bad');assert.match(node('connection').textContent,/心跳请求失败/);
assert.equal(run('heartbeatDiagnostics.rtt'),450);
run('stopHeartbeat()');assert.equal(worker.messages.at(-1).stop,true);
sandbox.fetch=async()=>ok();await run("api('arm',{confirmed:true})");
const currentEpoch=run('heartbeatEpoch');assert.ok(currentEpoch>oldEpoch);
assert.equal(worker.messages.at(-1).reset,true);assert.equal(worker.messages.at(-1).epoch,currentEpoch);
run('connected=true');node('connection').textContent='new session';node('connection').className='chip good';
for(const ok of [false,true])workerMessage({epoch:oldEpoch,ok,blocked:true,diagnostics:{rtt:999}});
assert.equal(run('heartbeatBlocked'),false);assert.equal(run('connected'),true);
assert.equal(node('connection').textContent,'new session');assert.equal(run('heartbeatDiagnostics.rtt'),450);
workerMessage({epoch:currentEpoch,ok:true,blocked:false,diagnostics:{rtt:20}});
assert.equal(run('connected'),true);assert.equal(run('heartbeatDiagnostics.rtt'),20);
workerMessage({epoch:currentEpoch,ok:false,blocked:true,diagnostics:{rtt:30}});
assert.equal(run('heartbeatBlocked'),true);assert.equal(run('connected'),false);
assert.equal(node('connection').className,'chip bad');assert.match(node('connection').textContent,/控制权已失效/);
assert.equal(node('stop').disabled,false);assert.equal(node('submit').disabled,true);
run('state.demo=true;updateButtons()');assert.equal(node('stop').disabled,true);
console.log((use3D?'3D: ':'2D fallback: ')+'PASS: rendering, selection and control interlocks; independent 450ms heartbeat retry, rejected/stale leases, and best-effort stop during state failure.');
})().catch(e=>{console.error(e);process.exitCode=1;});
