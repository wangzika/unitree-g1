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
const camera=new Camera();camera.fit(bounds);const p={x:2,y:1,z:0},a=camera.project(p);camera.pan(20,-10);const b=camera.project(p);close(b.x-a.x,20);close(b.y-a.y,-10);
camera.preset('front');assert.equal(camera.unproject({x:200,y:200},0),null);camera.preset('side');assert.equal(camera.unproject({x:200,y:200},0),null);
camera.preset('top');camera.fit(bounds);const p0=camera.project({x:0,y:0,z:0}),px=camera.project({x:1,y:0,z:0}),py=camera.project({x:0,y:1,z:0});assert.ok(px.x>p0.x);assert.ok(py.y<p0.y);
for(let i=0;i<100;i++)camera.orbit(100,-100);assert.ok(camera.elevation>=0&&camera.elevation<=Math.PI/2);
const draws=[];
const gl=new Proxy({COMPILE_STATUS:1,LINK_STATUS:2,ARRAY_BUFFER:3,STATIC_DRAW:4,DYNAMIC_DRAW:5,FLOAT:6,LINES:7,POINTS:8,COLOR_BUFFER_BIT:16,DEPTH_BUFFER_BIT:32,DEPTH_TEST:33,VERTEX_SHADER:34,FRAGMENT_SHADER:35,createShader:()=>({}),createProgram:()=>({}),getShaderParameter:()=>true,getProgramParameter:()=>true,getAttribLocation:()=>0,getUniformLocation:()=>({}),createBuffer:()=>({}),drawArrays:(mode,start,count)=>draws.push({mode,start,count})},{get:(o,k)=>k in o?o[k]:(()=>{})});
const viewer=new Viewer({getContext:()=>gl,addEventListener(){},width:0,height:0});viewer.resize(800,600,2);
viewer.setCloud(new Float32Array([0,0,0,1,2,3,-1,-2,-.5]),{count:3,bounds,frame:'map'});viewer.draw();assert.equal(draws.at(-1).mode,gl.POINTS);assert.equal(draws.at(-1).count,3);
viewer.setDensity(50);viewer.draw();assert.equal(draws.at(-1).count,2);assert.throws(()=>viewer.setCloud(new Float32Array([NaN,0,0]),{count:1,bounds}),/无效/);
assert.throws(()=>new Viewer({getContext:()=>null}),/WebGL/);
console.log('PASS: 3D camera projection/matrix parity, tilted-plane picks, top-view orientation, front/side pick rejection, pan/orbit limits, XYZ upload, density and WebGL fallback.');
