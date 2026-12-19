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
test('cursor pages drain retained history and expose unrecoverable gaps',async()=>{
 const c={console,Math,Number,Date,performance,MAX_PENDING_SAMPLES:6000,CHUNK_INTERVAL:5000,db:{}};vm.createContext(c);
 vm.runInContext(section('// Recording state.', 'function updateRecUI()')+';function updateRecUI(){};rec=true;sessionId=10;gpsCursor={boot:7,seq:10};lastSaveMono=performance.now();',c);
 const paths=[];let page=0;c.requestDevice=async path=>{paths.push(path);const b=page++===0?batch([20,21]):batch([22,23]);b.has_more=page===1;return{ok:true,json:async()=>b}};
 await c.collectGpsLog();assert.equal(paths[0],'/api/gps-log?boot=7&after=10');assert.equal(paths[1],'/api/gps-log?boot=7&after=21');
 assert.equal(vm.runInContext('chunkBuffer.length',c),4);assert.equal(vm.runInContext('chunkBuffer[0].gpsMissing',c),9);assert.match(vm.runInContext('gpsLogStatus',c),/9 events could not be recovered/);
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

test('optional GPS details stay with their own sequence through CSV export',()=>{
 const c=context(),b=batch([10,11]);b.events[1].rx_dropped=0;
 b.details=[{seq:11,ekf:{rx_split:1,rx_depth:9,rx_delay_us:1100,imu_integrated_s:.04,ekf_pred_east_mps:0},crossing:{fraction:.25,outcome:0}}];
 const rows=c.gpsRows(b,null,1300).rows;
 const [header,first,last]=c.gpsSamplesToCSV(rows).trimEnd().split('\n').map(line=>line.split(','));
 for(const [key,value] of Object.entries({rx_split:1,rx_depth:9,rx_delay_us:1100,rx_dropped:0,imu_integrated_s:.04,ekf_pred_east_mps:0,crossing_fraction:.25,crossing_outcome:0})){
   assert.equal(first[header.indexOf(key)],'');assert.equal(last[header.indexOf(key)],String(value));
 }
 b.details[0].seq=12;assert.throws(()=>c.gpsRows(b,null,1300),/sequence/);
});
test('compact recording maps timing, prediction, bias and optional correction through CSV',()=>{
 const c=context(),b=batch([7]);b.compact=1;
 b.events=[[3,7,280000,280000,201126,2,true,true,37,-122,10,1,0]];
 const motion=[1,2,3,4,281000,-.125,.1,.2,.3,.4,.5,null,.02];
 b.details=[[7,[[1,2,3,4000,5000,8,.04],motion],null]];
 const {rows}=c.gpsRows(b,null,1000);
 assert.equal(rows[0].imu_forward_cal_dv_mps,-.125);
 assert.equal(rows[0].ekf_gain_east,undefined);
 assert.equal(rows[0].ekf_r_vel,.02);
 assert.equal(rows[0].gpsElevationM,0);
 assert.equal(rows[0].ekf_pred_east_mps,1);
 assert.match(c.gpsSamplesToCSV(rows),/imu_forward_cal_dv_mps/);
 motion.pop();assert.throws(()=>c.gpsRows(b,null,1000),/compact/);
});
test('recording reserves bandwidth for instruments while hidden diagnostics have a rate',async()=>{
 let calls=0,visible=false;
 const c={rec:true,captureRates:null,$:()=>({classList:{contains:()=>visible}}),
  requestDevice:async()=>{calls++;return {json:async()=>({error:true})}}};
 vm.createContext(c);vm.runInContext(section('async function updateDiag()', '// Menu'),c);
 await c.updateDiag();assert.equal(calls,1);
 c.captureRates={expected:25};await c.updateDiag();assert.equal(calls,1);
 visible=true;await c.updateDiag();assert.equal(calls,2);
 visible=false;c.rec=false;await c.updateDiag();assert.equal(calls,2);
});
test('beta13 packet clocks, inertial probes and lap steps survive a compact page and CSV',()=>{
 const c=context(),b=batch([3]);b.compact=2;
 b.events=[[0,3,120000,120000,201126,2,true,true,37,-122,10,1,0]];
 const steps=[1000,5000*65536+1010,...Array(10).fill(0)];
 const trial=[[16,8,6,1,1,8,0],[.04,.2,.1,0,0,.05,.1,.2,.3],[10,null,null,9],[40000,0,0,1001000],[2,13,steps,.35,-.1]];
 b.details=[[3,[Array(7).fill(0),Array(13).fill(0)],null,trial]];
 const {rows}=c.gpsRows(b,null,1000);
 const [header,line]=c.gpsSamplesToCSV(rows).trimEnd().split('\n').map(x=>x.split(','));
 for(const [key,value] of Object.entries({pred_dx_m:.35,pred_dy_m:-.1,trial_packets:8,trial_next_mps:10,trial_200_mps:'',trial_1000_age_us:1001000,lap_index:2,lap_us_0:0,lap_us_1:5000,lap_mps_1:10.1,lap_us_2:''})){
  assert.equal(line[header.indexOf(key)],String(value));
 }
 steps.pop();assert.throws(()=>c.gpsRows(b,null,1000),/trace/);
});

test('beta15 trial columns keep missing horizons blank and preserve signed rotation',()=>{
 const c=context(),b=batch([3]);b.compact=3;
 b.events=[[0,3,120000,120000,201126,2,true,true,37,-122,10,1,0]];
 const trial=[Array(7).fill(0),Array(9).fill(0),Array(4).fill(null),Array(4).fill(0),[2,13,Array(12).fill(0),null,null]];
 const shadow=[[9000,10,10.2,40000,900,300,12000,-25,.05],[null,null,[520000,[999,1010,1000,1004,980,-120,996,-120,-130]],null]];
 b.details=[[3,[Array(7).fill(0),Array(13).fill(0)],null,trial,shadow]];
 const {rows}=c.gpsRows(b,null,1000);
 const [header,line]=c.gpsSamplesToCSV(rows).trimEnd().split('\n').map(x=>x.split(','));
 for(const [key,value] of Object.entries({relative_delay_us:9000,roll_mrad:-25,shadow_200_age_us:'',shadow_500_age_us:520000,shadow_500_combined_mps:10.04,shadow_500_yaw_rad:-.12,shadow_500_left_mps:-1.2,shadow_500_frozen_yaw_rad:-.13})){
  assert.equal(line[header.indexOf(key)],String(value));
 }
 b.compact=4;
 const pairs=[null,null,[10001,9998],null];
 b.details[0].push(pairs);
 const forecast=c.gpsRows(b,null,1000).rows;
 const [keys,data]=c.gpsSamplesToCSV(forecast).trimEnd().split('\n').map(x=>x.split(','));
 assert.equal(data[keys.indexOf('shadow_500_g_mps')],'10.001');
 assert.equal(data[keys.indexOf('shadow_500_g_noimu_mps')],'9.998');
 assert.equal(data[keys.indexOf('shadow_next_g_mps')],'');
 pairs[0]=[10,10];assert.throws(()=>c.gpsRows(b,null,1000),/forecast/);pairs[0]=null;
 b.compact=5;b.details[0].push(null);
 const exportTrust=()=>c.gpsSamplesToCSV(c.gpsRows(b,null,1000).rows).trimEnd().split('\n')[1].split(',');
 assert.equal(exportTrust()[keys.indexOf('trust_state')],'');
 b.details[0][6]=[2,-4000,150,-3400];
 const trace=exportTrust();
 assert.equal(trace[keys.indexOf('trust_gps_weight')],'0.15');
 assert.equal(trace[keys.indexOf('trust_delta_mps')],'-3.4');
 b.details[0][6]=[1,1201,500,0];assert.throws(exportTrust,/speed trust/);
 b.details[0][6]=null;
 b.compact=6;b.details[0]=[b.details[0],[600,-350,3109,9998]];
 const aligned=exportTrust();
 assert.equal(aligned[keys.indexOf('aligned_prior_mps')],'9.998');
 assert.equal(aligned[keys.indexOf('aligned_variance_scale')],'3.109');
 assert.equal(aligned[keys.indexOf('aligned_residual_mps')],'-0.35');
 b.details[0][1]=[0,0,1000,9998];
 assert.equal(exportTrust()[keys.indexOf('aligned_lag_ms')],'');
 b.details[0][1]=[0,0,1100,9998];assert.throws(exportTrust,/aligned EKF/);
 b.details[0][1]=null;
 shadow[1][2][1].pop();assert.throws(()=>c.gpsRows(b,null,1000),/shadow/);
});

test('diagnostic choices survive reloads and do not silently re-enable after opt-out',()=>{
 const values=new Map();
 function load(){
  const boxes={};
  const c={$:id=>boxes[id]??={},localStorage:{getItem:k=>values.get(k),setItem:(k,v)=>values.set(k,v)}};
  vm.createContext(c);vm.runInContext(section('// Capture settings persist','// End capture settings.'),c);
  return {c,boxes};
 }
 const a=load();
 for(const box of Object.values(a.boxes)){box.checked=true;box.onchange()}
 const b=load();assert.equal(b.c.recordFusionDiagnostics,true);assert.equal(b.c.recordCrossingDiagnostics,true);
 const box=b.boxes['capture-fusion'];box.checked=false;box.onchange();
 assert.equal(load().c.recordFusionDiagnostics,false);
});

test('session CSV retains boot health without EKF details or invented legacy values',()=>{
 const c=context();
 const [header,first,legacy]=c.samplesToCSV([{t:10,resetReason:5,minHeap:16000},{t:20}]).trimEnd().split('\n').map(line=>line.split(','));
 for(const [key,value] of [['reset_reason','5'],['minimum_free_heap_bytes','16000']]){
  assert.equal(first[header.indexOf(key)],value);assert.equal(legacy[header.indexOf(key)],'');
 }
});
