/* Orthographic XYZ point-cloud renderer. No CDN, package, or external network. */
(function(root) {
  'use strict';
  const clamp = (x, a, b) => Math.max(a, Math.min(b, x));
  const dot = (a, b) => a[0]*b[0] + a[1]*b[1] + a[2]*b[2];
  class Camera {
    constructor() {
      this.width=800; this.height=600; this.target=[0,0,0]; this.scale=50;
      this.azimuth=-Math.PI/4; this.elevation=Math.PI/3; this.span=10;
    }
    basis() {
      const a=this.azimuth, e=this.elevation;
      return {right:[-Math.sin(a),Math.cos(a),0], up:[-Math.sin(e)*Math.cos(a),-Math.sin(e)*Math.sin(a),Math.cos(e)], normal:[Math.cos(e)*Math.cos(a),Math.cos(e)*Math.sin(a),Math.sin(e)]};
    }
    project(p) {
      const {right,up,normal}=this.basis(), d=[p.x-this.target[0],p.y-this.target[1],(p.z??0)-this.target[2]];
      return {x:this.width/2+dot(d,right)*this.scale, y:this.height/2-dot(d,up)*this.scale, depth:dot(d,normal)};
    }
    projectBox(x,y,yaw,z0,z1,length=.20,width=.45) {
      const c=Math.cos(yaw),s=Math.sin(yaw);
      const corners=[[-length/2,-width/2],[length/2,-width/2],[length/2,width/2],[-length/2,width/2]];
      const layer=z=>corners.map(([dx,dy])=>this.project({x:x+c*dx-s*dy,y:y+s*dx+c*dy,z}));
      return {bottom:layer(z0),top:layer(z1)};
    }
    projectColumn(x,y,z0,z1,half=.05) {
      const corners=[[-half,-half],[half,-half],[half,half],[-half,half]];
      return {bottom:corners.map(([dx,dy])=>this.project({x:x+dx,y:y+dy,z:z0})),
        top:corners.map(([dx,dy])=>this.project({x:x+dx,y:y+dy,z:z1})),
        cap:this.project({x,y,z:z1})};
    }
    projectActor(actor,plane=0) {
      const ring=z=>Array.from({length:33},(_,i)=>this.project({
        x:actor.x+actor.radius*Math.cos(i*Math.PI/16),
        y:actor.y+actor.radius*Math.sin(i*Math.PI/16),z}));
      return {bottom:ring(plane),top:ring(plane+1.3),
        start:this.project({x:actor.x,y:actor.y,z:plane+.05}),
        end:this.project({x:actor.x+actor.vx,y:actor.y+actor.vy,z:plane+.05})};
    }
    projectCells(cells,plane=0) {
      const {right:r,up:u}=this.basis(),t=this.target,s=this.scale,z=plane-t[2];
      return cells.map(p=>{const x=p[0]-t[0],y=p[1]-t[1];return {
        x:this.width/2+(x*r[0]+y*r[1]+z*r[2])*s,
        y:this.height/2-(x*u[0]+y*u[1]+z*u[2])*s};});
    }
    unproject(p, plane=0) {
      const {right,up,normal}=this.basis();
      if (Math.abs(normal[2]) < .12) return null;
      const x=(p.x-this.width/2)/this.scale, y=(this.height/2-p.y)/this.scale;
      const q=this.target.map((v,i)=>v+right[i]*x+up[i]*y), t=(q[2]-plane)/normal[2];
      const result={x:q[0]-normal[0]*t,y:q[1]-normal[1]*t,z:plane};
      return Object.values(result).every(Number.isFinite)?result:null;
    }
    matrix() {
      const {right:r,up:u,normal:n}=this.basis(), sx=2*this.scale/this.width, sy=2*this.scale/this.height, far=Math.max(100,this.span*20);
      return new Float32Array([r[0]*sx,u[0]*sy,-n[0]/far,0,r[1]*sx,u[1]*sy,-n[1]/far,0,r[2]*sx,u[2]*sy,-n[2]/far,0,-dot(this.target,r)*sx,-dot(this.target,u)*sy,dot(this.target,n)/far,1]);
    }
    fit(bounds) {
      this.target=bounds.min.map((v,i)=>(v+bounds.max[i])/2);
      this.span=Math.max(...bounds.max.map((v,i)=>v-bounds.min[i]),1);
      const corners=[];
      for(let i=0;i<8;i++) corners.push(this.project({x:bounds[i&1?'max':'min'][0],y:bounds[i&2?'max':'min'][1],z:bounds[i&4?'max':'min'][2]}));
      const width=(Math.max(...corners.map(p=>p.x))-Math.min(...corners.map(p=>p.x)))/this.scale;
      const height=(Math.max(...corners.map(p=>p.y))-Math.min(...corners.map(p=>p.y)))/this.scale;
      this.scale=Math.max(.01,Math.min((this.width-90)/Math.max(width,.5),(this.height-110)/Math.max(height,.5)));
    }
    preset(view) {
      const presets={iso:[-Math.PI/4,Math.PI/3],top:[-Math.PI/2,Math.PI/2],front:[-Math.PI/2,0],side:[0,0]};
      [this.azimuth,this.elevation]=presets[view]||presets.iso;
    }
    orbit(dx,dy) {this.azimuth-=dx*.007;this.elevation=clamp(this.elevation+dy*.007,0,Math.PI/2);}
    pan(dx,dy) {const {right:r,up:u}=this.basis();this.target=this.target.map((v,i)=>v+(-dx*r[i]+dy*u[i])/this.scale);}
    zoom(factor) {this.scale=clamp(this.scale*factor,.02,10000);}
  }

  class Viewer {
    constructor(canvas) {
      this.canvas=canvas;this.camera=new Camera();this.points=new Float32Array();this.meta=null;
      this.density=100;this.pointSize=2;this.heightMin=-1e6;this.heightMax=1e6;this.plane=0;
      this.gl=canvas.getContext('webgl',{antialias:true,alpha:false})||canvas.getContext('experimental-webgl');
      if(!this.gl)throw new Error('浏览器未启用 WebGL，无法显示三维点云');
      const gl=this.gl;
      const shader=(type,source)=>{const s=gl.createShader(type);gl.shaderSource(s,source);gl.compileShader(s);if(!gl.getShaderParameter(s,gl.COMPILE_STATUS))throw new Error(gl.getShaderInfoLog(s));return s;};
      this.program=gl.createProgram();
      gl.attachShader(this.program,shader(gl.VERTEX_SHADER,`
        attribute vec3 a_position;
        uniform mat4 u_matrix;
        uniform float u_size;
        varying float v_height;
        void main(){gl_Position=u_matrix*vec4(a_position,1.0);gl_PointSize=u_size;v_height=a_position.z;}
      `));
      gl.attachShader(this.program,shader(gl.FRAGMENT_SHADER,`
        precision mediump float;
        varying float v_height;
        uniform vec2 u_bounds;
        uniform vec2 u_clip;
        uniform vec3 u_color;
        uniform float u_solid;
        void main(){
          if(u_solid>0.5){gl_FragColor=vec4(u_color,1.0);return;}
          if(v_height<u_clip.x||v_height>u_clip.y||length(gl_PointCoord-vec2(0.5))>0.5)discard;
          float t=clamp((v_height-u_bounds.x)/max(0.001,u_bounds.y-u_bounds.x),0.0,1.0);
          vec3 low=vec3(0.12,0.39,0.79),mid=vec3(0.13,0.70,0.62),high=vec3(0.94,0.63,0.21);
          gl_FragColor=vec4(t<0.5?mix(low,mid,t*2.0):mix(mid,high,(t-0.5)*2.0),1.0);
        }
      `));
      gl.linkProgram(this.program);
      if(!gl.getProgramParameter(this.program,gl.LINK_STATUS))throw new Error(gl.getProgramInfoLog(this.program));
      this.position=gl.getAttribLocation(this.program,'a_position');
      this.uniform={};for(const name of ['matrix','size','bounds','clip','solid','color'])this.uniform[name]=gl.getUniformLocation(this.program,'u_'+name);
      this.liveBuffer=gl.createBuffer();this.liveCount=0;this.showLiveCloud=true;
      this.cloudBuffer=gl.createBuffer();this.gridBuffer=gl.createBuffer();this.count=0;
      canvas.addEventListener('webglcontextlost',e=>{e.preventDefault();this.lost=true;if(this.onLost)this.onLost();});
    }
    resize(w,h,ratio=1) {this.camera.width=Math.max(1,w);this.camera.height=Math.max(1,h);this.ratio=Math.min(ratio,2);this.canvas.width=Math.round(w*this.ratio);this.canvas.height=Math.round(h*this.ratio);}
    setCloud(points,meta) {
      if(points.length!==meta.count*3||!points.every(Number.isFinite))throw new Error('三维点云数据长度或坐标无效');
      const first=!this.meta;this.points=points;this.meta=meta;this.heightMin=meta.bounds.min[2];this.heightMax=meta.bounds.max[2];
      this.setDensity(this.density);if(first)this.camera.fit(meta.bounds);
    }
    setLiveCloud(points,meta) {
      if(meta.frame!=='map'||points.length!==meta.count*3||!points.every(Number.isFinite))throw new Error('实时三维点云数据无效');
      this.gl.bindBuffer(this.gl.ARRAY_BUFFER,this.liveBuffer);
      this.gl.bufferData(this.gl.ARRAY_BUFFER,points,this.gl.DYNAMIC_DRAW);
      this.liveCount=meta.count;this.liveMeta=meta;
    }
    clearLiveCloud() {
      this.liveCount=0;this.liveMeta=null;
      this.gl.bindBuffer(this.gl.ARRAY_BUFFER,this.liveBuffer);
      this.gl.bufferData(this.gl.ARRAY_BUFFER,new Float32Array(),this.gl.DYNAMIC_DRAW);
    }
    setDensity(value) {
      this.density=clamp(value,5,100);const n=this.points.length/3;this.count=Math.ceil(n*this.density/100);
      const data=new Float32Array(this.count*3);
      for(let i=0;i<this.count;i++){const j=Math.floor(i*n/this.count)*3;data.set(this.points.subarray(j,j+3),i*3);}
      this.gl.bindBuffer(this.gl.ARRAY_BUFFER,this.cloudBuffer);this.gl.bufferData(this.gl.ARRAY_BUFFER,data,this.gl.STATIC_DRAW);
    }
    fit() {if(this.meta)this.camera.fit(this.meta.bounds);}
    preset(view) {this.camera.preset(view);this.fit();}
    draw() {
      if(this.lost)return;const gl=this.gl;
      gl.viewport(0,0,this.canvas.width,this.canvas.height);gl.clearColor(.941,.961,.976,1);gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);
      if(!this.meta)return;
      gl.enable(gl.DEPTH_TEST);gl.useProgram(this.program);gl.uniformMatrix4fv(this.uniform.matrix,false,this.camera.matrix());
      gl.enableVertexAttribArray(this.position);gl.uniform2f(this.uniform.bounds,this.meta.bounds.min[2],this.meta.bounds.max[2]);
      gl.uniform2f(this.uniform.clip,this.heightMin,this.heightMax);gl.uniform1f(this.uniform.size,this.pointSize*(this.ratio||1));
      // A metric reference grid on the selection plane, independent of occupancy.
      const step=[.1,.2,.5,1,2,5,10,20,50].find(x=>x>=this.camera.span/25)||100;
      const cx=this.camera.target[0],cy=this.camera.target[1],r=this.camera.span*.8,lines=[];
      for(let x=Math.floor((cx-r)/step)*step;x<=cx+r;x+=step)lines.push(x,cy-r,this.plane,x,cy+r,this.plane);
      for(let y=Math.floor((cy-r)/step)*step;y<=cy+r;y+=step)lines.push(cx-r,y,this.plane,cx+r,y,this.plane);
      gl.uniform1f(this.uniform.solid,1);gl.uniform3f(this.uniform.color,.80,.85,.89);
      gl.bindBuffer(gl.ARRAY_BUFFER,this.gridBuffer);gl.bufferData(gl.ARRAY_BUFFER,new Float32Array(lines),gl.DYNAMIC_DRAW);gl.vertexAttribPointer(this.position,3,gl.FLOAT,false,0,0);gl.drawArrays(gl.LINES,0,lines.length/3);
      gl.uniform1f(this.uniform.solid,0);gl.bindBuffer(gl.ARRAY_BUFFER,this.cloudBuffer);gl.vertexAttribPointer(this.position,3,gl.FLOAT,false,0,0);gl.drawArrays(gl.POINTS,0,this.count);
      if(this.showLiveCloud&&this.liveCount){
        gl.uniform1f(this.uniform.solid,1);gl.uniform3f(this.uniform.color,.95,.34,.16);
        gl.uniform1f(this.uniform.size,(this.pointSize+1.5)*(this.ratio||1));
        gl.bindBuffer(gl.ARRAY_BUFFER,this.liveBuffer);gl.vertexAttribPointer(this.position,3,gl.FLOAT,false,0,0);
        gl.drawArrays(gl.POINTS,0,this.liveCount);
      }
    }
  }
  root.Hongtu3D={Camera,Viewer};
  if(typeof module!=='undefined'&&module.exports)module.exports={Camera,Viewer};
})(typeof globalThis!=='undefined'?globalThis:window);
