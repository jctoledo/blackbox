const {test}=require('node:test'),assert=require('node:assert/strict'),vm=require('node:vm'),fs=require('node:fs');
const html=fs.readFileSync('sensors/blackbox/web/dashboard.html','utf8');
const section=(a,b)=>html.slice(html.indexOf(a),html.indexOf(b,html.indexOf(a)));
function context(){const c={Number,Math,Date,console};vm.createContext(c);vm.runInContext(section('function gpsRows(', 'function updateRecUI()')+section('function samplesToCSV(', 'async function exportCSV(')+section('function recordingHealth(', 'function lapConsistency('),c);return c;}
function batch(sequences,boot=7){return{version:1,simulated:false,boot_id:boot,capacity:64,latest_seq:sequences.at(-1)||0,events:sequences.map(seq=>({seq,host_us:seq*40000,utc_us:seq*40000,date_ddmmyy:201126,fractional_digits:2,active:true,accepted:true,lat:37,lon:-122,speed_mps:10,course_rad:1}))};}
test('GPS batches deduplicate, count overwritten events, and split reboot boundaries',()=>{
 const c=context(),first=c.gpsRows(batch([1,2,3]),null,1000);assert.equal(first.rows.length,3);assert.equal(first.rows[0].gpsMissing,null);assert.equal(first.rows[0].gpsBoundary,1);
 assert.equal(c.gpsRows(batch([1,2,3]),first.cursor,1100).rows.length,0);
 const gap=c.gpsRows(batch([8,9]),first.cursor,2000);assert.equal(gap.rows[0].gpsMissing,4);
 const reboot=c.gpsRows(batch([1],8),gap.cursor,3000);assert.equal(reboot.rows[0].gpsBoundary,2);assert.equal(reboot.rows[0].gpsMissing,null);
});
test('32-event firmware ring and legacy 64-event ring honor their declared bounds',()=>{
 const c=context();
 for(const capacity of [32,64]){
  const b=batch(Array.from({length:capacity},(_,i)=>i+1));b.capacity=capacity;
  assert.equal(c.gpsRows(b,null,1000).rows.length,capacity);
  const full=batch(Array.from({length:capacity+1},(_,i)=>i+1));full.capacity=capacity;
  assert.throws(()=>c.gpsRows(full,null,1000));
 }
});
test('bad GPS snapshots fail before consuming their cursor',()=>{
 const c=context();for(const mutate of [b=>b.events[1].seq=1,b=>b.events[1].host_us=NaN,b=>b.events[0].lat='bad',b=>b.events[0].utc_us=86401000000,b=>b.latest_seq=99]){const b=batch([1,2]);mutate(b);assert.throws(()=>c.gpsRows(b,{boot:7,seq:0},1000));}
});
test('GPS and session CSV remain separate and preserve missing clocks, zeros and provenance',()=>{
 const c=context(),b=batch([1]);b.simulated=true;b.events[0].utc_us=null;b.events[0].speed_mps=0;const rows=c.gpsRows(b,null,1000).rows;
 const all=[{t:900,sp:1,gpsOk:1},...rows];const csv=c.gpsSamplesToCSV(all).trim().split('\n');assert.equal(csv.length,2);
 const result=Object.fromEntries(csv[0].split(',').map((k,i)=>[k,csv[1].split(',')[i]]));assert.equal(result.receiver_utc_us_of_day,'');assert.equal(result.speed_mps,'0');assert.equal(result.synthetic,'1');
 assert.equal(c.samplesToCSV(all).trim().split('\n').length,2);assert.equal(c.recordingHealth([{chunkIndex:0,data:all}]).samples,1);
});
test('stopping waits for the in-flight GPS fetch and saves its tail in the same session',async()=>{
 const timedTrack={id:'original',centerline:[{x:0,y:0}]},maps=[];
 let deliver;const saved=[];const c={activeTrack:timedTrack,finishLapMap:async track=>maps.push(track),console,Math,Number,Date,performance,MAX_PENDING_SAMPLES:6000,CHUNK_INTERVAL:5000,db:{},requestDevice:()=>new Promise(resolve=>{deliver=resolve})};vm.createContext(c);
 vm.runInContext(section('// Recording state.', 'function updateRecUI()')+';function updateRecUI(){};rec=true;sessionId=10;sessionStart=100;lastSaveMono=performance.now();',c);
 c.commitStore=async(store,value)=>saved.push({store,value});
 c.patchRecordingSession=async(database,id,patch)=>saved.push({store:'sessions',value:{sessionId:id,...patch}});
 const pending=c.collectGpsLog(),stop=c.stopRecording();
 assert.equal(vm.runInContext('rec',c),false);
 assert.equal(maps.length,0);c.activeTrack={id:'next',centerline:[{x:0,y:0}]};
 deliver({ok:true,json:async()=>batch([1,2])});await pending;await stop;
 const chunk=saved.find(s=>s.store==='chunks').value;assert.equal(chunk.sessionId,10);assert.equal(chunk.data.length,2);assert.equal(chunk.data[1].gpsSeq,2);
 assert.equal(vm.runInContext('rec',c),false);assert.equal(saved.at(-1).value.status,'complete');assert.deepEqual(maps,[timedTrack]);
});
test('old firmware and failed GPS requests do not stop ordinary recording or invent data',async()=>{
 const c={console:{warn(){}},Math,Number,Date,db:{},requestDevice:async()=>({ok:false})};vm.createContext(c);
 vm.runInContext(section('// Recording state.', 'function updateRecUI()')+';function updateRecUI(){};rec=true;sessionId=10;',c);
 await c.collectGpsLog();assert.equal(vm.runInContext('rec',c),true);assert.equal(vm.runInContext('chunkBuffer.length',c),0);assert.match(vm.runInContext('gpsLogStatus',c),/unavailable/);
});

test('GPS elevation survives ingestion and both CSV formats, with blanks for old firmware',()=>{
 const c=context();
 for(const elevation of [0,-12.5,1234.5,null,undefined]){
  const b=batch([1]);if(elevation!==undefined)b.events[0].altitude_msl_m=elevation;
  const row=c.gpsRows(b,null,1000).rows[0];assert.equal(row.gpsElevationM,elevation??null);
  for(const csv of [c.gpsSamplesToCSV([row]),c.samplesToCSV([{...row,rowType:0}])]){
   const [header,data]=csv.trim().split('\n'),index=header.split(',').indexOf('gps_elevation_m');
   assert.ok(index>=0);assert.equal(data.split(',')[index],elevation==null?'':String(elevation));
  }
 }
 for(const elevation of ['10',NaN,Infinity]){const b=batch([1]);b.events[0].altitude_msl_m=elevation;assert.throws(()=>c.gpsRows(b,null,1000),/elevation/)}
});

test('altitude timestamp and vertical accuracy track the same GPS epoch in both CSV schemas',()=>{
 const c=context(),b=batch([1]);
 Object.assign(b.events[0],{utc_us:0,altitude_msl_m:-2.5,altitude_fix_utc_us:0,vertical_accuracy_m:1.25});
 const row=c.gpsRows(b,null,1000).rows[0];
 assert.equal(row.gpsAltitudeFixUtcUs,0);assert.equal(row.gpsVerticalAccuracyM,1.25);
 for(const csv of [c.gpsSamplesToCSV([row]),c.samplesToCSV([{...row,rowType:0}])]){
  const [header,line]=csv.trim().split('\n'),fields=line.split(',');
  for(const [name,value] of [['gps_elevation_m','-2.5'],['gps_altitude_fix_utc_us_of_day','0'],['gps_vertical_accuracy_m','1.25']])
   assert.equal(fields[header.split(',').indexOf(name)],value);
 }
 b.events[0].vertical_accuracy_m=null;assert.equal(c.gpsRows(b,null,1000).rows[0].gpsVerticalAccuracyM,null);
 b.events[0].vertical_accuracy_m=-1;assert.throws(()=>c.gpsRows(b,null,1000),/vertical accuracy/);
 b.events[0].altitude_fix_utc_us=40000;assert.throws(()=>c.gpsRows(b,null,1000),/altitude timestamp/);
});

test('recording staggers diagnostic reads, skips overlapping and late ticks, and keeps light mode at 2 Hz',async()=>{
 let begin,tick,release,requests=0,now=0;
 const c={console,Math,Number,Date,performance:{now:()=>now},db:{},MAX_PENDING_SAMPLES:6000,
  setTimeout:(fn,ms)=>{assert.equal(ms,125);begin=fn},
  setInterval:(fn,ms)=>{assert.equal(ms,250);tick=fn},
  requestDevice:()=>{requests++;return new Promise(resolve=>release=()=>resolve({ok:true,json:async()=>batch([])}))}
 };
 vm.createContext(c);vm.runInContext(section('// Recording state.','function updateRecUI()')+'function updateRecUI(){};'+section('function pollRecordingGps()', "document.addEventListener('visibilitychange'"),c);
 const finish=async()=>{const pending=c.collectGpsLog();release();await pending};
 begin();assert.equal(requests,0);
 assert.equal(vm.runInContext('recordFusionDiagnostics||recordCrossingDiagnostics',c),false);
 vm.runInContext('rec=true;sessionId=1;recordingContext={sessionId:1,diagnostics:true}',c);
 now=125;tick();now=375;tick();assert.equal(requests,1);
 now=590;await finish();now=625;tick();assert.equal(requests,1);
 now=875;tick();assert.equal(requests,2);await finish();
 now=1125;tick();assert.equal(requests,3);await finish();
 vm.runInContext('recordingContext.diagnostics=false',c);
 now=1375;tick();assert.equal(requests,3);
 now=1625;tick();assert.equal(requests,4);await finish();
 vm.runInContext('recordingContext.diagnostics=true;captureRates={expected:5}',c);
 now=1875;tick();assert.equal(requests,4);
 now=2125;tick();assert.equal(requests,5);await finish();
 vm.runInContext('rec=false',c);now=2625;tick();assert.equal(requests,5);
});

test('an ordinary GPS log fences queue loss within and between responses without inventing missing RMC counts',()=>{
 const c=context(),b=batch([1,2,3]);
 b.events.forEach((e,i)=>e.rx_dropped=i===0?0:128);
 const first=c.gpsRows(b,null,1000);
 assert.deepEqual(Array.from(first.rows,r=>r.gpsBoundary),[1,3,0]);
 const next=batch([4]);next.events[0].rx_dropped=256;
 const r=c.gpsRows(next,first.cursor,1500).rows[0];
 assert.equal(r.gpsBoundary,3);assert.equal(r.gpsMissing,0);assert.equal(r.rx_dropped,256);
});
