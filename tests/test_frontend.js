'use strict';
// Run the actual browser script in a minimal DOM harness; no robot or browser.
const fs=require('node:fs'),vm=require('node:vm'),assert=require('node:assert/strict');
const nodes=new Map();
const use3D=process.argv.includes('--3d');
const useManager=process.argv.includes('--manager');
const {Camera}=require('../static/pointcloud3d.js');
class TestViewer{constructor(){this.camera=new Camera();this.plane=0;this.count=0;this.meta=null;}resize(w,h){this.camera.width=w;this.camera.height=h;}setCloud(points,meta){this.meta=meta;this.count=meta.count;this.camera.fit(meta.bounds);}draw(){}fit(){if(this.meta)this.camera.fit(this.meta.bounds);}preset(view){this.camera.preset(view);this.fit();}setDensity(v){this.density=v;}}
function node(id){if(nodes.has(id))return nodes.get(id);const classes=new Set();const el={id,value:id==='input-yaw'?'0':id==='arrival-radius'?'0.20':'',textContent:'',style:{},dataset:{},children:[],clientWidth:900,clientHeight:600,width:900,height:600,events:{},disabled:false,className:'',classList:{toggle(k,v){if(v)classes.add(k);else classes.delete(k);},add(k){classes.add(k);}},append(...x){this.children.push(...x);this.firstChild=this.children[0];},replaceChildren(...x){this.children=x;},addEventListener(k,fn){this.events[k]=fn;},getContext(){return new Proxy({},{get:(o,k)=>o[k]||(()=>{})});},getBoundingClientRect(){return{left:0,top:0};},setPointerCapture(){},showModal(){},close(){}};nodes.set(id,el);return el;}
const tools=['browse','relocate','goal'].map(mode=>{const el=node('mode-'+mode);el.dataset.mode=mode;return el;});
const fixture={demo:false,map:{width:100,height:80,resolution:.1,origin:{x:-3,y:-2,yaw:.4},frame:'map',source:'pcd_preview',navigable:false},map_version:1,pose:null,path:[],local_path:[],checks:{ros:false,lidar:false,map:false,localization:false,planner:false,adapter:false},control:{enabled:false,owner:null,active_goal:false,reason:'未启用'},navigation:{text:'等待导航'},events:[],navigation_ready:false,relocating:false};
if(use3D)fixture.cloud={count:3,version:1,source:'saved_pcd',frame:'map',bounds:{min:[-3,-2,-1],max:[3,2,2]}};
const sandbox={console,Math,Number,Date,JSON,Promise,Error,sessionStorage:{},crypto:{},AbortSignal,window:{devicePixelRatio:1,addEventListener(){}},document:{getElementById:id=>[...nodes.values()].find(el=>el.id===id)||node(id),createElement:()=>node('new-'+Math.random()),querySelectorAll:()=>tools},ResizeObserver:class{observe(){}},Image:class{set src(x){if(this.onload)this.onload();}},fetch:async()=>({ok:true,json:async()=>structuredClone(fixture),arrayBuffer:async()=>new Float32Array([0,0,0,1,2,3,-1,-2,-.5]).buffer}),setInterval:()=>0,setTimeout:()=>0,clearTimeout(){}};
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
// Exercise the real heartbeat scheduler without enabling a robot or waiting on timers.
const run=code=>vm.runInContext(code,sandbox),requests=[],deadlines=[];
let abort;
sandbox.AbortSignal={timeout(ms){deadlines.push(ms);abort=new AbortController();return abort.signal;}};
const ok=()=>({ok:true,json:async()=>({})});
const own=()=>run('state.control={enabled:true,owner,active_goal:true};lastGood=Date.now();heartbeatBlocked=false;updateButtons()');
sandbox.fetch=async(url,options)=>{requests.push(url);if(url==='/api/state')throw new Error('state GET failed');return ok();};
own();await run('poll()');assert.equal(run('connected'),false);
await run('heartbeat()');assert.equal(requests.filter(x=>x==='/api/heartbeat').length,1);
assert.equal(deadlines.at(-1),700);assert.equal(node('stop').disabled,false);assert.equal(node('submit').disabled,true);
// A hung heartbeat is bounded; concurrent ticks skip it and the next tick retries.
let pending;
sandbox.fetch=(url,options)=>{requests.push(url);pending=options.signal;return new Promise((resolve,reject)=>options.signal.addEventListener('abort',()=>reject(new Error('timeout'))));};
const first=run('heartbeat()'),count=requests.length;await run('heartbeat()');assert.equal(requests.length,count);
assert.equal(pending.aborted,false);abort.abort();await first;assert.equal(run('beating'),false);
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
run('state.demo=true;updateButtons()');assert.equal(node('stop').disabled,true);
console.log((use3D?'3D: ':'2D fallback: ')+'PASS: rendering, selection and control interlocks; independent 700ms heartbeat retry, rejected/stale leases, and best-effort stop during state failure.');
})().catch(e=>{console.error(e);process.exitCode=1;});
