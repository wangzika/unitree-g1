'use strict';
const fs=require('node:fs'),vm=require('node:vm'),assert=require('node:assert/strict');
let clientEpoch=7,now=10000,next=0,timers=new Map(),requests=[],messages=[];
const sandbox={Date:{now:()=>now},Math,JSON,Error,AbortController,self:{postMessage:m=>messages.push(structuredClone(m))},
 setTimeout:(fn,ms)=>{timers.set(++next,{fn,ms});return next;},clearTimeout:id=>timers.delete(id),
 fetch:async(url,options)=>{requests.push({url,options});return {ok:true,status:200};}};
vm.createContext(sandbox);vm.runInContext(fs.readFileSync('static/heartbeat-worker.js','utf8'),sandbox);
const run=code=>vm.runInContext(code,sandbox);
const sync=data=>sandbox.self.onmessage({data:{epoch:clientEpoch,enabled:true,owner:'browser-test',lastGood:now,...data}});
async function fire(ms){const found=[...timers].find(([,t])=>t.ms===ms);assert.ok(found,`missing ${ms}ms timer`);timers.delete(found[0]);return found[1].fn();}
(async()=>{
 sync({});await fire(0);assert.equal(requests.length,1);assert.equal(messages.at(-1).ok,true);assert.equal(messages.at(-1).epoch,clientEpoch);assert.ok([...timers.values()].some(t=>t.ms===250));
 now+=250;await fire(250);assert.equal(messages.at(-1).diagnostics.maxGap,250);
 sandbox.fetch=async()=>({ok:false,status:503});await fire(250);assert.equal(messages.at(-1).ok,false);assert.equal(messages.at(-1).blocked,false);assert.equal(messages.at(-1).epoch,clientEpoch);assert.ok([...timers.values()].some(t=>t.ms===30));
 sandbox.fetch=async()=>{throw new Error('network failure');};await fire(30);
 assert.equal(messages.at(-1).ok,false);assert.equal(messages.at(-1).blocked,false);
 assert.equal(messages.at(-1).epoch,clientEpoch);
 sandbox.fetch=(url,options)=>new Promise((resolve,reject)=>options.signal.addEventListener('abort',()=>reject(new Error('timeout'))));
 const pending=fire(30);await Promise.resolve();await fire(450);await pending;
 assert.equal(messages.at(-1).ok,false);assert.equal(messages.at(-1).epoch,clientEpoch);assert.equal(messages.at(-1).diagnostics.timeouts,1);assert.equal(messages.at(-1).diagnostics.retries,3);
 sandbox.fetch=async()=>({ok:false,status:409});await fire(30);assert.equal(messages.at(-1).blocked,true);assert.equal(messages.at(-1).ok,false);assert.equal(messages.at(-1).epoch,clientEpoch);assert.equal(timers.size,0);
 sync({});assert.equal(timers.size,0);sync({reset:true});assert.ok(timers.size>0);
 sandbox.fetch=async()=>({ok:true,status:200});await fire(0);sync({stop:true});assert.equal(timers.size,0);
 sync({reset:true,lastGood:now-3000});assert.equal(timers.size,0);
 sync({reset:true});now+=3000;await fire(0);assert.equal(timers.size,0); // worker enforces feedback TTL even with frozen page
 sync({reset:true});sandbox.fetch=(url,options)=>new Promise((resolve,reject)=>options.signal.addEventListener('abort',()=>reject(new Error('cancelled'))));
 const stopped=fire(0);await Promise.resolve();sync({stop:true});await stopped;assert.equal(timers.size,0);
 // Abort is advisory: an old transport response can still arrive after rearm.
 for(const status of [409,503,200]){
   sync({reset:true});let finishOld;
   sandbox.fetch=()=>new Promise(resolve=>{finishOld=resolve;});
   const old=fire(0);await Promise.resolve();
   clientEpoch++;sync({stop:true});sync({reset:true});
   sandbox.fetch=async()=>({ok:true,status:200});await fire(0);
   const count=messages.length;
   finishOld({ok:status===200,status});await old;
   assert.equal(messages.length,count);assert.equal(messages.at(-1).epoch,clientEpoch);
   assert.equal(messages.at(-1).blocked,false);assert.equal(run('blocked'),false);
   assert.ok([...timers.values()].some(t=>t.ms===250));
   sync({stop:true});
 }
 const server=fs.readFileSync('server.py','utf8');assert.ok(server.includes("worker-src 'self'"));assert.ok(!server.includes('blob:'));assert.ok(server.includes("'/heartbeat-worker.js':'heartbeat-worker.js'"));
 console.log('PASS: worker request/timer independence, 250/450/30ms cadence, timeout/5xx retry, terminal 4xx, stop/abort, feedback TTL and same-origin CSP.');
})().catch(e=>{console.error(e);process.exitCode=1;});
