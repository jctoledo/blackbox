const {test}=require('node:test'),assert=require('node:assert/strict'),vm=require('node:vm'),fs=require('node:fs');
const html=fs.readFileSync('sensors/blackbox/web/dashboard.html','utf8');
const transport=html.slice(html.indexOf('async function requestDevice('),html.indexOf('function setWarningNotice('));
function setup(fetch){let now=0,next=0;const timers=new Map(),c={fetch,AbortController,TextDecoder,Uint8Array,Promise,Error,JSON,Number,setTimeout(fn,delay){timers.set(++next,{fn,at:now+delay});return next},clearTimeout(id){timers.delete(id)}};vm.createContext(c);vm.runInContext(transport,c);return{c,timers,async advance(ms){now+=ms;for(const [id,t] of [...timers])if(t.at<=now){timers.delete(id);t.fn()}await Promise.resolve()}}}
function body(read,{ok=true,status=200}={}){const state={cancelled:0,released:0};return{state,response:{ok,status,headers:{get:()=>null},body:{getReader:()=>({read,cancel(){state.cancelled++;return Promise.resolve()},releaseLock(){state.released++}})}}}}
function chunks(text,options){let sent=false;return body(async()=>sent?{done:true}:(sent=true,{done:false,value:new TextEncoder().encode(text)}),options)}
const flush=async()=>{for(let i=0;i<12;i++)await Promise.resolve()};
test('deadline rejects stalled headers even when fetch ignores abort',async()=>{let signal;const s=setup((_,o)=>(signal=o.signal,new Promise(()=>{}))),p=s.c.requestDevice('/api/test',{timeoutMs:20});let settled=false;p.then(()=>settled=true,()=>settled=true);await s.advance(20);await flush();assert.equal(settled,true,'deadline must settle the request');await assert.rejects(p,/timed out/i);assert.equal(signal.aborted,true);assert.equal(s.timers.size,0)});
test('deadline covers stalled body, cancels reader and preserves no pending timers',async()=>{const b=body(()=>new Promise(()=>{})),s=setup(async()=>b.response),p=s.c.requestDevice('/api/test',{timeoutMs:20});await flush();let settled=false;p.then(()=>settled=true,()=>settled=true);await s.advance(20);await flush();assert.equal(settled,true,'deadline must settle the request');await assert.rejects(p,/timed out/i);assert.equal(b.state.cancelled,1);assert.equal(b.state.released,1);assert.equal(s.timers.size,0)});
test('late headers after timeout cancel their body',async()=>{let resolve;const b=body(()=>new Promise(()=>{})),s=setup(()=>new Promise(r=>resolve=r)),p=s.c.requestDevice('/api/test',{timeoutMs:20});let settled=false;p.then(()=>settled=true,()=>settled=true);await s.advance(20);await flush();assert.equal(settled,true,'deadline must settle the request');await assert.rejects(p,/timed out/i);resolve(b.response);await flush();assert.equal(b.state.cancelled,1);assert.equal(b.state.released,1)});
test('complete JSON returns a reusable response facade and forwards fetch options',async()=>{const b=chunks('{"data":42}');let options;const s=setup(async(_,o)=>(options=o,b.response)),r=await s.c.requestDevice('/api/test',{timeoutMs:20,maxBytes:20,cache:'no-store',method:'POST'});assert.equal(r.ok,true);assert.equal(r.status,200);assert.equal((await r.json()).data,42);assert.equal(await r.json(),await r.json());assert.equal(options.cache,'no-store');assert.equal(options.method,'POST');assert.equal(b.state.released,1);assert.equal(s.timers.size,0)});
test('malformed JSON rejects consumption while HTTP error status remains inspectable',async()=>{for(const ok of [true,false]){const b=chunks('not JSON',{ok,status:ok?200:503}),s=setup(async()=>b.response),r=await s.c.requestDevice('/api/test');assert.equal(r.status,ok?200:503);assert.equal(r.ok,ok);await assert.rejects(r.json());assert.equal(b.state.released,1);assert.equal(s.timers.size,0)}});
test('size limit counts bytes across chunks and cancels oversized bodies',async()=>{let n=0;const b=body(async()=>({done:false,value:new Uint8Array(++n===1?6:5)})),s=setup(async()=>b.response);await assert.rejects(s.c.requestDevice('/api/test',{maxBytes:10}),/large/i);assert.equal(b.state.cancelled,1);assert.equal(b.state.released,1);assert.equal(s.timers.size,0)});
test('read failures clean readers and timers',async()=>{const b=body(async()=>{throw Error('broken stream')}),s=setup(async()=>b.response);await assert.rejects(s.c.requestDevice('/api/test'),/broken stream/);assert.equal(b.state.cancelled,1);assert.equal(b.state.released,1);assert.equal(s.timers.size,0)});
test('default payload bound accommodates a 64-event GPS batch',async()=>{const b=chunks(JSON.stringify({events:Array.from({length:64},(_,seq)=>({seq,padding:'x'.repeat(500)}))})),s=setup(async()=>b.response);assert.equal((await(await s.c.requestDevice('/api/gps-log')).json()).events.length,64)});
test('mount requests use complete JSON transport and retain HTTP rejection',async()=>{const code=html.slice(html.indexOf('async function mountRequest('),html.indexOf('async function refreshMountStatus('));const c={requestDevice:async()=>({ok:false,status:503,json:async()=>{throw Error('bad JSON')}})};vm.createContext(c);vm.runInContext(code,c);await assert.rejects(c.mountRequest('/api/mount-calibration'),/503/)});
test('receipt watchdog expires without poll completion and uses monotonic time',()=>{let now=0,forces=0,stale=0;const code=html.slice(html.indexOf('// Receipt freshness watchdog.'),html.indexOf('// End receipt freshness watchdog.'));assert.ok(code.length>0,'independent watchdog exists');assert.ok(html.includes('setInterval(checkTelemetryFreshness,100)')); const c={performance:{now:()=>now},clearForces(){forces++},markTelemetryUnavailable(){stale++},setInterval(fn,ms){assert.equal(ms,100);this.tick=fn}};vm.createContext(c);vm.runInContext(code,c);vm.runInContext('lastTelemetryAt=0',c);now=301;c.checkTelemetryFreshness();assert.equal(forces,1);assert.equal(stale,0);now=1501;c.checkTelemetryFreshness();assert.equal(stale,1);vm.runInContext('lastTelemetryAt=performance.now();telemetryUnavailable=false',c);c.checkTelemetryFreshness();assert.equal(stale,1);now=1802;c.checkTelemetryFreshness();assert.equal(forces,3)});
test('pending poll goes stale independently, repeated sequences stay stale, and new packets recover',async()=>{
 let now=0,deliver,processed=0;const classes=new Set(),elements=new Map();
 const c={performance:{now:()=>now},Math,Uint8Array,atob:()=>String.fromCharCode(0),console,setTimeout(){},lastSeq:-1,fusion:{},process(){processed++},clearForces(){},markTelemetryUnavailable(){classes.add('telemetry-stale')},document:{body:{classList:{remove:k=>classes.delete(k)}}},$:id=>{if(!elements.has(id))elements.set(id,{hidden:false,dataset:{},classList:{add(){}}});return elements.get(id)},requestDevice:()=>new Promise(resolve=>deliver=resolve)};
 vm.createContext(c);vm.runInContext(html.slice(html.indexOf('// Receipt freshness watchdog.'),html.indexOf('// End receipt freshness watchdog.'))+html.slice(html.indexOf('function setWarningNotice('),html.indexOf('function markTelemetryUnavailable('))+html.slice(html.indexOf('async function poll(){'),html.indexOf('// Diagnostics polling')),c);
 const pending=c.poll();now=1501;c.checkTelemetryFreshness();assert.equal(classes.has('telemetry-stale'),true);assert.equal(processed,0);
 deliver({ok:true,json:async()=>({seq:1,data:'AA=='})});await pending;assert.equal(processed,1);assert.equal(classes.has('telemetry-stale'),false);assert.equal(elements.get('connection-notice').hidden,true);
 now=3002;const repeated=c.poll();deliver({ok:true,json:async()=>({seq:1,data:'AA=='})});await repeated;c.checkTelemetryFreshness();assert.equal(classes.has('telemetry-stale'),true);assert.equal(processed,1);
 const recovered=c.poll();deliver({ok:true,json:async()=>({seq:2,data:'AA=='})});await recovered;assert.equal(classes.has('telemetry-stale'),false);assert.equal(processed,2);
});
test('invalid UTF-8 error body preserves HTTP status and rejects JSON consumption',async()=>{
 let sent=false;const b=body(async()=>sent?{done:true}:(sent=true,{done:false,value:new Uint8Array([255])}),{ok:false,status:503}),s=setup(async()=>b.response),r=await s.c.requestDevice('/api/test');
 assert.equal(r.status,503);assert.equal(r.ok,false);await assert.rejects(r.json());assert.equal(b.state.released,1);assert.equal(s.timers.size,0);
});
test('GPS body timeout releases collection for the next batch without stopping recording',async()=>{
 let healthy=false;const stalled=body(()=>new Promise(()=>{}));
 const batch={version:1,simulated:false,boot_id:7,capacity:64,latest_seq:1,events:[{seq:1,host_us:40000,utc_us:40000,date_ddmmyy:201126,fractional_digits:2,active:true,accepted:true,lat:37,lon:-122,speed_mps:10,course_rad:1}]};
 const s=setup(async()=>healthy?chunks(JSON.stringify(batch)).response:stalled.response),c=s.c;
 Object.assign(c,{console:{warn(){}},performance:{now:()=>0},MAX_PENDING_SAMPLES:6000,CHUNK_INTERVAL:5000});
 vm.runInContext(html.slice(html.indexOf('// Recording state.'),html.indexOf('function updateRecUI()'))+';function updateRecUI(){};rec=true;sessionId=10;lastSaveMono=0;',c);
 const pending=c.collectGpsLog();await flush();assert.equal(vm.runInContext('rec',c),true);assert.equal(vm.runInContext('chunkBuffer.length',c),0);
 await s.advance(3000);await pending;assert.equal(vm.runInContext('rec',c),true);assert.equal(vm.runInContext('gpsRequest',c),null);assert.equal(vm.runInContext('chunkBuffer.length',c),0);
 healthy=true;await c.collectGpsLog();assert.equal(vm.runInContext('chunkBuffer.length',c),1);assert.equal(vm.runInContext('chunkBuffer[0].gpsSeq',c),1);assert.equal(vm.runInContext('rec',c),true);assert.equal(s.timers.size,0);
});
test('mount deadline covers its body and releases a cancellation that never settles',async()=>{
 const b=body(()=>new Promise(()=>{}));b.response.body.getReader=()=>({read:()=>new Promise(()=>{}),cancel(){b.state.cancelled++;return new Promise(()=>{})},releaseLock(){b.state.released++}});
 const s=setup(async()=>b.response);vm.runInContext(html.slice(html.indexOf('async function mountRequest('),html.indexOf('async function refreshMountStatus(')),s.c);
 const pending=s.c.mountRequest('/api/mount-calibration');await flush();let settled=false;pending.then(()=>settled=true,()=>settled=true);await s.advance(2499);await flush();assert.equal(settled,false);await s.advance(1);await assert.rejects(pending,/timed out/);assert.equal(b.state.cancelled,1);assert.equal(b.state.released,1);assert.equal(s.timers.size,0);
});
test('watchdog gives startup a monotonic grace and marks stale only on transition',()=>{
 let now=5000,stale=0;const c={performance:{now:()=>now},clearForces(){},markTelemetryUnavailable(){stale++}};vm.createContext(c);
 vm.runInContext(html.slice(html.indexOf('// Receipt freshness watchdog.'),html.indexOf('// End receipt freshness watchdog.')),c);
 c.checkTelemetryFreshness();now=6500;c.checkTelemetryFreshness();assert.equal(stale,0);now=6501;c.checkTelemetryFreshness();assert.equal(stale,1);
 now=9000;c.checkTelemetryFreshness();c.checkTelemetryFreshness();assert.equal(stale,1);
});
test('watchdog preserves explicit Offline and Invalid data reasons without repeating invalidation',()=>{
 for(const reason of ['Offline','Invalid data']){
  let now=0,invalidations=0;const elements=new Map(),c={performance:{now:()=>now},clearForces(){},lapResultGeneration:0,lapTimerActive:false,lapTracker:null,updateLapProgress(){invalidations++},updateDeltaBar(){},referenceLap:null,currentPos:null,lastGpsState:false,document:{body:{classList:{add(){}}}},$:id=>{if(!elements.has(id))elements.set(id,{dataset:{},classList:{remove(){}}});return elements.get(id)}};vm.createContext(c);
  vm.runInContext(html.slice(html.indexOf('// Receipt freshness watchdog.'),html.indexOf('// End receipt freshness watchdog.'))+html.slice(html.indexOf('function setWarningNotice('),html.indexOf('async function poll(){')),c);
  c.markTelemetryUnavailable(reason);const notice=elements.get('connection-notice-message').textContent;now=5000;c.checkTelemetryFreshness();c.checkTelemetryFreshness();assert.equal(elements.get('stxt').textContent,reason);assert.equal(elements.get('connection-notice-message').textContent,notice);assert.equal(invalidations,1);
 }
});

test('dismissed warnings stay hidden until their message changes or a new incident starts',()=>{
 const elements=new Map();
 const c={$:id=>{if(!elements.has(id))elements.set(id,{hidden:true,dataset:{},textContent:''});return elements.get(id)}};
 vm.createContext(c);
 vm.runInContext(html.slice(html.indexOf('function setWarningNotice('),html.indexOf('function markTelemetryUnavailable(')),c);
 for(const kind of ['recording','connection']){
  const id=kind+'-notice',notice=c.$(id);
  assert.match(html,new RegExp('id="'+id+'-dismiss"[^>]+aria-label="Dismiss '+kind+' warning"'));
  c.setWarningNotice(id,'Warning');assert.equal(notice.hidden,false);
  c.dismissWarningNotice(id);c.setWarningNotice(id,'Warning');assert.equal(notice.hidden,true);
  c.setWarningNotice(id,'Different warning');assert.equal(notice.hidden,false);
  c.dismissWarningNotice(id);c.setWarningNotice(id,'');assert.equal(notice.hidden,true);
  c.setWarningNotice(id,'Different warning');assert.equal(notice.hidden,false);
 }
});
