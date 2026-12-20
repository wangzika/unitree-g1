(function(){
  'use strict';
  const el=id=>document.getElementById(id);
  let ws=null,tab='points',mapKey='',listKey='',heightKey='',pointId=null,zoneId=null;
  let draft=[],drag=null,draftMode=null,preview=null,previewJob=null,lastJob=null;
  const typeNames={waypoint:'普通点位',pickup:'取货点',dropoff:'放置点',charging:'充电点',keepout:'禁行区',speed:'限速区',work:'作业区'};
  const colors={keepout:'#d8626b',speed:'#dba149',work:'#389e82'};
  const selectedMap=()=>ws?.selected;
  const busy=()=>ws?.job?.status==='running';
  function ready(){
    const item=selectedMap(),cloud=state?.cloud;
    return Boolean(item&&ws.mode!=='mapping'&&cloud?.map_id===item.manifest.id&&cloud.map_version===item.version&&(!render3D||viewer?.meta?.version===cloud.version));
  }
  function versionData(){const item=selectedMap();if(!item)throw new Error('请先选择地图');return{map_id:item.manifest.id,version:item.version};}
  function confirmOperation(title,text){
    el('operation-title').textContent=title;el('operation-text').textContent=text;
    return new Promise(resolve=>{const dialog=el('operation-dialog');dialog.returnValue='cancel';dialog.addEventListener('close',()=>resolve(dialog.returnValue==='confirm'),{once:true});dialog.showModal();});
  }
  async function request(route,data={},message='操作已提交'){
    try{const result=await api(route,data);toast(message);await poll();return result;}
    catch(error){toast(error.message,true);return null;}
  }
  function button(text,handler,disabled=false){const b=document.createElement('button');b.textContent=text;b.disabled=disabled;b.onclick=handler;return b;}
  function showTab(next){tab=next;for(const key of ['points','zones','edit']){el('tab-'+key).classList.toggle('active',key===tab);el('panel-'+key).classList.toggle('hidden',key!==tab);}}
  for(const next of ['points','zones','edit'])el('tab-'+next).onclick=()=>showTab(next);
  function clearDraft(){draft=[];drag=null;preview=null;previewJob=null;el('edit-preview-result').textContent='先绘制范围，再预览将删除的点。原地图版本会保留。';draw();}
  function beginDrawing(next){if(!ready()){toast('请等待所选地图加载完成',true);return;}clearDraft();draftMode=next;setView('top');setMode(next);toast('矩形和圆形按住拖动；多边形逐个点击顶点，完成后保存或预览');}
  el('zone-draw').onclick=()=>beginDrawing('zone');el('edit-draw').onclick=()=>beginDrawing('edit');
  el('zone-reset').onclick=()=>{zoneId=null;el('zone-name').value='';clearDraft();setMode('browse');};
  el('edit-reset').onclick=()=>{clearDraft();setMode('browse');};
  el('point-reset').onclick=()=>{pointId=null;el('point-name').value='';setMode('browse');};
  el('mapping-start').onclick=async()=>{const name=el('new-map-name').value.trim();if(!name){toast('请填写新地图名称',true);return;}if(await confirmOperation('开始建图','将停止当前导航并启动独立建图会话。现有地图会保留，机器人不会自动行走。'))request('mapping/start',{name},'正在进入建图');};
  el('mapping-save').onclick=()=>request('mapping/save',{},'正在保存点云和二维地图');
  el('stack-stop').onclick=async()=>{if(await confirmOperation('停止服务','将停止网页启动的建图或导航服务，并关闭行走。未登记的建图数据仍保留在本次会话目录。'))request('stack/stop',{},'正在停止服务');};
  el('map-apply').onclick=async()=>{if(!selectedMap())return;if(await confirmOperation('应用导航地图','请确认此地图与现场一致。应用会停止当前任务，切换地图并启动定位导航；完成定位后才能启用行走。'))request('library/apply',{...versionData(),confirmed:true},'正在应用地图');};
  el('map-export').onclick=()=>{if(selectedMap())window.location.href='/api/library/export?id='+encodeURIComponent(selectedMap().manifest.id);};
  el('map-trash').onclick=async()=>{if(await confirmOperation('移入回收站','该地图将从列表移除，历史文件会保留。当前应用的地图不能移除。'))request('library/trash',versionData(),'地图已移入回收站');};
  el('map-restore').onclick=async()=>{const revision=Number(el('map-revisions').value);if(await confirmOperation('恢复历史版本','将以所选历史版本生成一个新版本，现有版本均保留。需要重新应用地图才能用于导航。'))request('library/restore',{...versionData(),revision},'正在恢复历史版本');};
  el('map-import').onclick=()=>el('map-file').click();
  el('map-file').onchange=async()=>{
    const file=el('map-file').files[0];if(!file)return;
    if(file.size>50000000){toast('文件不能超过 50 MB',true);return;}
    const bytes=new Uint8Array(await file.arrayBuffer());let binary='';for(let i=0;i<bytes.length;i+=16384)binary+=String.fromCharCode(...bytes.subarray(i,i+16384));
    request('library/import',{data:btoa(binary),format:file.name.toLowerCase().endsWith('.pcd')?'pcd':'zip',name:file.name.replace(/\.[^.]+$/,'')},'正在导入地图');el('map-file').value='';
  };
  async function savePoint(current){
    if(!ready()){toast('请等待当前地图加载完成',true);return;}
    const p=current?state?.pose:getSelection();if(!p){toast(current?'尚无有效实时位姿':'请先在地图上选择位置',true);return;}
    const result=await request('annotations/points',{...versionData(),id:pointId,name:el('point-name').value,type:el('point-type').value,x:p.x,y:p.y,yaw:p.yaw,use_current:current},'点位已保存');
    if(result){pointId=null;el('point-name').value='';}
  }
  el('point-save').onclick=()=>savePoint(false);el('point-current').onclick=()=>savePoint(true);
  el('zone-save').onclick=async()=>{
    if(draft.length<3){toast('请先绘制完整区域',true);return;}
    const result=await request('annotations/zones',{...versionData(),id:zoneId,name:el('zone-name').value,type:el('zone-type').value,vertices:draft,max_speed:Number(el('zone-speed').value),max_angular:Number(el('zone-angular').value),enabled:true},'区域已保存并更新导航约束');
    if(result){zoneId=null;clearDraft();setMode('browse');}
  };
  function projectionHint(){
    const m=selectedMap()?.manifest,ground=Number.isFinite(m?.ground_z)?m.ground_z:(state?.cloud?.map_id===m?.id?state.cloud.ground_z:null);
    const autoLow=Number.isFinite(ground)?ground+.2:-.1,autoHigh=Number.isFinite(ground)?ground+1.4:.15;
    const lo=el('obstacle-min-z').value.trim(),hi=el('obstacle-max-z').value.trim();
    el('obstacle-min-z').placeholder=autoLow.toFixed(2);el('obstacle-max-z').placeholder=autoHigh.toFixed(2);
    const low=lo===''?autoLow:Number(lo),high=hi===''?autoHigh:Number(hi);
    el('edit-projection').textContent=`地面基准 Z：${Number.isFinite(ground)?ground.toFixed(2)+' m':'未可靠估计'}；本次障碍投影：${low.toFixed(2)} ～ ${high.toFixed(2)} m（${lo!==''||hi!==''?'手动':'自动'}）`;
    if(m?.obstacle_projection)el('edit-projection').textContent+=`；上次区间：${m.obstacle_projection.min_z.toFixed(2)} ～ ${m.obstacle_projection.max_z.toFixed(2)} m`;
  }
  function editParams(){const params={...versionData(),vertices:draft,min_z:Number(el('edit-min').value),max_z:Number(el('edit-max').value),mode:el('edit-mode').value};for(const [id,key] of [['obstacle-min-z','obstacle_min_z'],['obstacle-max-z','obstacle_max_z']])if(el(id).value.trim()!=='')params[key]=Number(el(id).value);return params;}
  el('edit-preview').onclick=async()=>{
    if(draft.length<3){toast('请先绘制编辑范围',true);return;}
    const params=editParams(),result=await request('edit/preview',params,'正在计算编辑预览');
    if(result)previewJob={id:result.job,key:JSON.stringify(params)};
  };
  el('edit-save').onclick=async()=>{
    const params=editParams();if(!preview||preview.key!==JSON.stringify(params)){toast('范围或参数已变化，请先重新预览',true);return;}
    if(await confirmOperation('保存点云编辑','将删除 '+preview.removed.toLocaleString()+' 个点并创建新版本。二维地图同步更新，旧版本保留。编辑后需重新应用地图。')){
      const result=await request('edit/apply',params,'正在保存新版本');if(result){preview=null;draft=[];setMode('browse');}
    }
  };
  for(const id of ['edit-min','edit-max','edit-mode','obstacle-min-z','obstacle-max-z'])el(id).oninput=()=>{preview=null;el('edit-save').disabled=true;projectionHint();};
  el('auto-relocate').onclick=()=>request('localization/auto',{},'自动定位恢复已开始，行走已关闭');
  el('auto-watch').onchange=()=>request('localization/watch',{enabled:el('auto-watch').checked},el('auto-watch').checked?'已启用定位丢失后自动重试':'已关闭自动重试');

  function renderMapList(){
    const key=JSON.stringify([ws.maps,ws.selected?.manifest.id,ws.active]);if(key===listKey)return;listKey=key;
    el('map-list').replaceChildren(...ws.maps.map(m=>{const li=document.createElement('li');const b=button(m.name,()=>request('library/select',{map_id:m.id},'正在加载地图'),ws.mode==='mapping'||busy());b.classList.toggle('active',ws.selected?.manifest.id===m.id);const small=document.createElement('small');small.textContent=`v${m.version} · ${m.points.toLocaleString()} 点 · ${m.has_grid?'含二维地图':'仅点云'}${ws.active?.id===m.id?' · 已应用':''}`;b.append(small);li.append(b);return li;}));
  }
  function annotationLists(){
    const data=selectedMap()?.annotations||{points:[],zones:[]};
    el('point-list').replaceChildren(...data.points.map(p=>{const li=document.createElement('li'),title=document.createElement('strong'),small=document.createElement('small'),actions=document.createElement('div');title.textContent=p.name;small.textContent=`${typeNames[p.type]} · ${p.x.toFixed(2)}, ${p.y.toFixed(2)} · ${Math.round(p.yaw*180/Math.PI)}°`;actions.className='annotation-actions';
      const go=button('前往',()=>{const radius=getArrivalRadius();if(!Number.isFinite(radius)){toast('到点半径须为 0.15～0.50 米',true);return;}request('waypoint/go',{id:p.id,arrival_radius:radius},'已提交点位导航');});go.dataset.go='1';
      actions.append(go,button('修改',()=>{pointId=p.id;el('point-name').value=p.name;el('point-type').value=p.type;setMode('goal');updateSelection(p);}),button('删除',async()=>{if(await confirmOperation('删除点位',p.name+' 将从当前版本移除，历史版本仍保留。'))request('annotations/points',{...versionData(),id:p.id,delete:true},'点位已删除');}));li.append(title,small,actions);return li;}));
    el('zone-list').replaceChildren(...data.zones.map(z=>{const li=document.createElement('li'),title=document.createElement('strong'),small=document.createElement('small'),actions=document.createElement('div');title.textContent=z.name;small.textContent=`${typeNames[z.type]} · ${z.enabled?'已启用':'已停用'}${z.type==='speed'?' · '+z.max_speed+' m/s':''}`;actions.className='annotation-actions';actions.append(button('修改',()=>{zoneId=z.id;el('zone-name').value=z.name;el('zone-type').value=z.type;el('zone-speed').value=z.max_speed;el('zone-angular').value=z.max_angular;draft=z.vertices.map(p=>[...p]);preview=null;draftMode='zone';setMode('zone');setView('top');draw();}),button(z.enabled?'停用':'启用',()=>request('annotations/zones',{...z,...versionData(),enabled:!z.enabled},'区域状态已更新')),button('删除',async()=>{if(await confirmOperation('删除区域','删除后该区域的导航约束将解除。历史版本仍保留。'))request('annotations/zones',{...versionData(),id:z.id,delete:true},'区域已删除');}));li.append(title,small,actions);return li;}));
  }
  function render(s){
    ws=s.workspace;
    if(!ws){el('job-status').textContent='演示环境不保存地图';return;}
    const item=selectedMap(),key=item?item.manifest.id+':'+item.version:'none';
    if(key!==mapKey){
      el('obstacle-min-z').value='';el('obstacle-max-z').value='';projectionHint();
      const previous=mapKey;mapKey=key;preview=null;previewJob=null;el('selected-map-name').textContent=item?.manifest.name||'尚未选择地图';el('map-revisions').replaceChildren(...(item?.versions||[]).map(v=>{const o=document.createElement('option');o.value=v.version;o.textContent=`v${v.version} · ${v.reason}`;return o;}));annotationLists();if(item&&state.cloud?.bounds){el('edit-min').value=state.cloud.bounds.min[2].toFixed(2);el('edit-max').value=state.cloud.bounds.max[2].toFixed(2);}if(previous.split(':')[0]!==key.split(':')[0]){draft=[];pointId=zoneId=null;}}
    if(item&&state.cloud?.map_id===item.manifest.id&&heightKey!==item.manifest.id+':'+state.cloud.version){heightKey=item.manifest.id+':'+state.cloud.version;el('edit-min').value=state.cloud.bounds.min[2].toFixed(2);el('edit-max').value=state.cloud.bounds.max[2].toFixed(2);}
    renderMapList();el('workspace-mode').textContent={idle:'待命',mapping:'建图中',navigation:'定位导航'}[ws.mode]||ws.mode;
    el('map-selection-status').textContent=!item?'可新建或导入地图':ws.matches_active?'当前版本已应用':ws.active?.id===item.manifest.id?'已有新版本，重新应用后生效':item.manifest.has_grid?'预览地图，尚未应用':'仅有点云，需配套二维地图后应用';
    const job=ws.job;el('job-status').textContent=job?`${job.type} · ${job.status==='done'?'完成':job.message}`:'地图数据保存在机器人本地';el('job-status').classList.toggle('error',job?.status==='failed');
    if(job&&job.id!==lastJob&&job.status==='failed'){lastJob=job.id;toast(job.message,true);}
    if(job&&previewJob?.id===job.id&&job.status==='done'&&JSON.stringify(editParams())===previewJob.key){preview={...job.result,key:previewJob.key};el('edit-preview-result').textContent=`将删除 ${preview.removed.toLocaleString()} 点，保留 ${preview.after.toLocaleString()} 点；红色点为将删除部分。`;previewJob=null;draw();}
    const disabled=busy()||!item||ws.mode==='mapping';
    el('mapping-actions').classList.toggle('hidden',ws.mode!=='mapping');el('mapping-start').disabled=busy()||ws.mode==='mapping'||!s.checks.ros;el('mapping-save').disabled=busy()||ws.mode!=='mapping';el('stack-stop').disabled=busy()||ws.mode==='idle';el('map-import').disabled=busy()||ws.mode==='mapping';
    el('map-apply').disabled=disabled||!item?.manifest.has_grid||!s.checks.ros;el('map-export').disabled=disabled;el('map-trash').disabled=disabled||ws.active?.id===item?.manifest.id;el('map-restore').disabled=disabled||Number(el('map-revisions').value)===item?.version;
    for(const id of ['point-save','zone-draw','zone-save','edit-draw','edit-preview'])el(id).disabled=disabled||!ready();el('point-current').disabled=disabled||!ready()||!ws.matches_active||!s.pose;el('edit-save').disabled=disabled||!ready()||!preview;
    document.querySelectorAll('[data-go]').forEach(b=>{b.disabled=!Number.isFinite(getArrivalRadius())||!ws.matches_active||!s.control.enabled||s.control.owner!==owner||!s.navigation_ready||s.control.active_goal;});
    const q=s.quality;el('quality-score').textContent=q?.score!=null?q.score.toFixed(2):'—';el('quality-progress').value=q?.score||0;el('quality-detail').textContent=q?.fitness!=null?`ICP 均方距离 ${q.fitness.toFixed(4)} m² · ${q.valid?'匹配有效':'匹配未通过'} · 越小越好`:q&&!q.stale?'底层匹配未通过，当前无有效误差；请重试或手动定位':'等待真实 ICP 数据；此指标与银河定位评分定义不同';el('auto-watch').checked=Boolean(q?.auto_watch);el('auto-watch').disabled=busy()||!ws.active;el('auto-relocate').disabled=busy()||!ws.matches_active||!s.checks.ros||ws.mode!=='navigation';
  }
  el('map-revisions').onchange=()=>{if(state)render(state);};
  function shape(){return el((draftMode==='zone'?'zone':'edit')+'-shape').value;}
  function shapeDraft(a,b){if(shape()==='rectangle')return[[a.x,a.y],[b.x,a.y],[b.x,b.y],[a.x,b.y]];const r=Math.hypot(a.x-b.x,a.y-b.y);return Array.from({length:32},(_,i)=>[a.x+r*Math.cos(i*Math.PI/16),a.y+r*Math.sin(i*Math.PI/16)]);}
  function pointerDown(e,p){
    if(!['zone','edit'].includes(mode)||e.button!==0||e.shiftKey)return false;
    if(!ready())return true;const w=screenWorld(p);if(!w){toast('请切换俯视或立体视角再绘制',true);return true;}
    canvas.setPointerCapture(e.pointerId);preview=null;
    if(shape()==='polygon'){draft.push([w.x,w.y]);}else{drag={id:e.pointerId,start:w};draft=shapeDraft(w,w);}
    draw();return true;
  }
  function pointerMove(e,p){if(!drag||e.pointerId!==drag.id)return false;const w=screenWorld(p);if(w){draft=shapeDraft(drag.start,w);draw();}return true;}
  function pointerUp(e){if(drag&&e.pointerId===drag.id)drag=null;}
  function drawPolygon(context,vertices,color,fill=true){if(vertices.length<2)return;context.save();context.beginPath();vertices.forEach((p,i)=>{const q=worldScreen({x:p[0],y:p[1]});if(i)context.lineTo(q.x,q.y);else context.moveTo(q.x,q.y);});context.closePath();context.strokeStyle=color;context.lineWidth=2;context.setLineDash([5,3]);if(fill){context.fillStyle=color+'19';context.fill();}context.stroke();context.restore();}
  function overlay(context){
    if(!ready())return;const a=selectedMap().annotations;
    for(const z of a.zones)if(z.enabled)drawPolygon(context,z.vertices,colors[z.type]);
    context.save();context.font='12px sans-serif';
    for(const p of a.points){const q=worldScreen(p);context.beginPath();context.arc(q.x,q.y,5,0,Math.PI*2);context.fillStyle='#5d73b9';context.fill();context.fillStyle='#415c80';context.fillText(p.name,q.x+9,q.y-8);}
    context.restore();drawPolygon(context,draft,draftMode==='zone'?'#dba149':'#cb6299');
    if(preview){context.save();context.fillStyle='#d84d62';for(const p of preview.preview){const q=worldScreen({x:p[0],y:p[1],z:p[2]});context.fillRect(q.x-1.5,q.y-1.5,3,3);}context.restore();}
  }
  window.HongtuManager={render,draw:overlay,pointerDown,pointerMove,pointerUp};
  if(state)render(state);
})();
