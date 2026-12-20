'use strict';
// Runs requests as well as timers off the rendering thread. No lease can be
// extended without a recent, successful state response from the page.
let context={enabled:false,lastGood:0},blocked=false,timer=null,inflight=null,epoch=0;
const diagnostics={sent:0,ended:0,timeouts:0,retries:0,maxGap:0,rtt:0};
function stop(){epoch++;clearTimeout(timer);timer=null;if(inflight)inflight.abort();inflight=null;}
function eligible(){return !blocked&&context.enabled&&Date.now()-context.lastGood<3000;}
function schedule(delay){clearTimeout(timer);timer=eligible()?setTimeout(heartbeat,delay):null;}
async function heartbeat(){
  timer=null;if(!eligible()||inflight)return;
  const generation=epoch,requestEpoch=context.epoch,controller=new AbortController();inflight=controller;
  const sent=Date.now();if(diagnostics.sent)diagnostics.maxGap=Math.max(diagnostics.maxGap,sent-diagnostics.sent);diagnostics.sent=sent;
  const deadline=setTimeout(()=>{if(generation===epoch)diagnostics.timeouts++;controller.abort();},450);
  let delay=250,ok=false;
  try{
    const response=await fetch('/api/heartbeat',{method:'POST',headers:{'Content-Type':'application/json','X-Hongtu-Client':'web-v1'},body:JSON.stringify({owner:context.owner,diagnostics}),signal:controller.signal});
    if(generation!==epoch)return;
    if(response.status>=400&&response.status<500)blocked=true;
    else if(!response.ok)throw new Error('heartbeat failed');
    else ok=true;
  }catch(e){if(generation===epoch){diagnostics.retries++;delay=30;}}
  finally{
    clearTimeout(deadline);
    if(generation===epoch){
      diagnostics.ended=Date.now();diagnostics.rtt=diagnostics.ended-sent;
      inflight=null;schedule(delay);
      self.postMessage({ok,blocked,epoch:requestEpoch,diagnostics});
    }
  }
}
self.onmessage=({data})=>{
  if(data.stop){blocked=true;stop();context=data;return;}
  if(data.reset||data.epoch!==context.epoch){stop();if(data.reset)blocked=false;}
  context=data;
  if(!eligible()){stop();return;}
  if(!inflight&&timer===null)schedule(0);
};
