'use strict';
const assert=require('node:assert/strict');
const {Camera,Viewer}=require('../static/pointcloud3d.js');
function close(a,b){assert.ok(Math.abs(a-b)<1e-4,`${a} != ${b}`);}
const bounds={min:[-5,-4,-1],max:[5,4,3]};
for(const preset of ['iso','top']){
  const camera=new Camera();camera.width=900;camera.height=650;camera.preset(preset);camera.fit(bounds);
  for(const z of [0,.5,-.75])for(const p of [{x:-3,y:2,z},{x:0,y:0,z},{x:4,y:-3,z}]){
    const screen=camera.project(p),world=camera.unproject(screen,z);close(world.x,p.x);close(world.y,p.y);close(world.z,p.z);
    const m=camera.matrix();const clipx=m[0]*p.x+m[4]*p.y+m[8]*p.z+m[12],clipy=m[1]*p.x+m[5]*p.y+m[9]*p.z+m[13];
    close((clipx+1)*camera.width/2,screen.x);close((1-clipy)*camera.height/2,screen.y);
  }
}
// Occupancy overlays share the exact camera projection at every selection Z.
for(const preset of ['iso','top','front','side']){
  const camera=new Camera();camera.preset(preset);camera.fit(bounds);
  for(const z of [-1.25,0,.7]){
    const cells=[[-3,2],[0,0],[4,-3]],projected=camera.projectCells(cells,z);
    cells.forEach((p,i)=>{const expected=camera.project({x:p[0],y:p[1],z});close(projected[i].x,expected.x);close(projected[i].y,expected.y);});
  }
  assert.deepEqual(camera.projectCells([],0),[]);
  const column=camera.projectColumn(.4,-.2,-1.25,.07);
  for(let i=0;i<4;i++){
    const dx=[-.05,.05,.05,-.05][i],dy=[-.05,-.05,.05,.05][i];
    for(const [face,z] of [[column.bottom,-1.25],[column.top,.07]]){
      const expected=camera.project({x:.4+dx,y:-.2+dy,z});
      close(face[i].x,expected.x);close(face[i].y,expected.y);
    }
  }
  close(column.cap.y,camera.project({x:.4,y:-.2,z:.07}).y);
}
const camera=new Camera();camera.fit(bounds);const p={x:2,y:1,z:0},a=camera.project(p);camera.pan(20,-10);const b=camera.project(p);close(b.x-a.x,20);close(b.y-a.y,-10);
camera.preset('front');assert.equal(camera.unproject({x:200,y:200},0),null);camera.preset('side');assert.equal(camera.unproject({x:200,y:200},0),null);
camera.preset('top');camera.fit(bounds);const p0=camera.project({x:0,y:0,z:0}),px=camera.project({x:1,y:0,z:0}),py=camera.project({x:0,y:1,z:0});assert.ok(px.x>p0.x);assert.ok(py.y<p0.y);
for(let i=0;i<100;i++)camera.orbit(100,-100);assert.ok(camera.elevation>=0&&camera.elevation<=Math.PI/2);
const draws=[];
const gl=new Proxy({COMPILE_STATUS:1,LINK_STATUS:2,ARRAY_BUFFER:3,STATIC_DRAW:4,DYNAMIC_DRAW:5,FLOAT:6,LINES:7,POINTS:8,COLOR_BUFFER_BIT:16,DEPTH_BUFFER_BIT:32,DEPTH_TEST:33,VERTEX_SHADER:34,FRAGMENT_SHADER:35,createShader:()=>({}),createProgram:()=>({}),getShaderParameter:()=>true,getProgramParameter:()=>true,getAttribLocation:()=>0,getUniformLocation:()=>({}),createBuffer:()=>({}),drawArrays:(mode,start,count)=>draws.push({mode,start,count})},{get:(o,k)=>k in o?o[k]:(()=>{})});
const viewer=new Viewer({getContext:()=>gl,addEventListener(){},width:0,height:0});viewer.resize(800,600,2);
viewer.setCloud(new Float32Array([0,0,0,1,2,3,-1,-2,-.5]),{count:3,bounds,frame:'map'});viewer.draw();assert.equal(draws.at(-1).mode,gl.POINTS);assert.equal(draws.at(-1).count,3);
viewer.setDensity(50);viewer.draw();assert.equal(draws.at(-1).count,2);assert.throws(()=>viewer.setCloud(new Float32Array([NaN,0,0]),{count:1,bounds}),/无效/);
// Live XYZ uses a separate GPU buffer and retains actual Z coordinates.
assert.notEqual(viewer.liveBuffer,viewer.cloudBuffer);
assert.equal(viewer.showLiveCloud,true);
viewer.setLiveCloud(new Float32Array([.4,0,-.9,.8,0,.2]),{count:2,frame:'map'});
assert.equal(viewer.liveCount,2);viewer.draw();assert.equal(draws.at(-1).count,2);
viewer.showLiveCloud=false;viewer.draw();assert.equal(draws.at(-1).count,viewer.count);
viewer.showLiveCloud=true;viewer.clearLiveCloud();assert.equal(viewer.liveCount,0);viewer.draw();assert.equal(draws.at(-1).count,viewer.count);
assert.throws(()=>viewer.setLiveCloud(new Float32Array([NaN,0,0]),{count:1,frame:'map'}),/无效/);
assert.throws(()=>viewer.setLiveCloud(new Float32Array([0,0,0]),{count:2,frame:'map'}),/无效/);
assert.throws(()=>viewer.setLiveCloud(new Float32Array([0,0,0]),{count:1,frame:'base_link'}),/无效/);
assert.throws(()=>new Viewer({getContext:()=>null}),/WebGL/);
console.log('PASS: 3D camera projection/matrix parity, tilted-plane picks, top-view orientation, front/side pick rejection, pan/orbit limits, XYZ upload, density and WebGL fallback.');
// Body corners retain true dimensions and yaw in every orbit preset.
for(const preset of ['iso','top','front','side'])for(const yaw of [0,.7,Math.PI/2]){
  const c=new Camera();c.preset(preset);
  const box=c.projectBox(1,2,yaw,-1,-1+1.32,.20,.45);
  for(let i=0;i<4;i++){
    const [dx,dy]=[[-.1,-.225],[.1,-.225],[.1,.225],[-.1,.225]][i];
    for(const [layer,z] of [['bottom',-1],['top',.32]]){
      const p=c.project({x:1+Math.cos(yaw)*dx-Math.sin(yaw)*dy,y:2+Math.sin(yaw)*dx+Math.cos(yaw)*dy,z});
      close(box[layer][i].x,p.x);close(box[layer][i].y,p.y);close(box[layer][i].depth,p.depth);
    }
  }
}

// Dynamic cylinders and one-second velocity endpoints retain map coordinates.
for(const preset of ['iso','top','front','side']){
  const c=new Camera();c.preset(preset);
  const a={x:1,y:-.5,radius:.23,vx:.4,vy:-.3},shape=c.projectActor(a,-1.25);
  assert.equal(shape.bottom.length,33);assert.equal(shape.top.length,33);
  const end=c.project({x:1.4,y:-.8,z:-1.20});close(shape.end.x,end.x);close(shape.end.y,end.y);
  for(let i=0;i<33;i++)for(const [ring,z] of [[shape.bottom,-1.25],[shape.top,.05]]){
    const p=c.project({x:a.x+a.radius*Math.cos(i*Math.PI/16),y:a.y+a.radius*Math.sin(i*Math.PI/16),z});
    close(ring[i].x,p.x);close(ring[i].y,p.y);
  }
}
