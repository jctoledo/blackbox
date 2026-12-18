const {test}=require('node:test'),assert=require('node:assert/strict'),vm=require('node:vm'),fs=require('node:fs');
const {indexedDB,IDBKeyRange}=require('fake-indexeddb');
const html=fs.readFileSync('sensors/blackbox/web/dashboard.html','utf8');
const slice=(a,b)=>html.slice(html.indexOf(a),html.indexOf(b,html.indexOf(a)));
function context(db){
 const downloads=[],blobs=[];
 const c={db,recordingContext:null,failedRecordingMetadata:new Map(),IDBKeyRange,Blob,Date,Number,Math,console,gpsRequest:null,chunkWrite:null,chunkBuffer:[],sessionId:null,setTimeout(){},
  URL:{createObjectURL(blob){blobs.push(blob);return 'blob:csv'},revokeObjectURL(){}},
  document:{createElement(){return {click(){downloads.push(this.download)}}}},idbPromise:r=>new Promise((resolve,reject)=>{r.onsuccess=()=>resolve(r.result);r.onerror=()=>reject(r.error)})};
 vm.createContext(c);
 for(const [a,b] of [['function gpsSamplesToCSV(', 'function driveDuration('],['function samplesToCSV(', 'async function exportCSV('],['async function exportSessionById(', 'async function clearAllRecordings('],['class RollingRuns{','const rollingRuns='],['function runsToCSV(', '// End receiver-time rolling intervals.']])vm.runInContext(slice(a,b),c);
 return {c,downloads,blobs};
}
let serial=0;
async function database(chunks=[],sessions=[1]){
 const db=await new Promise((resolve,reject)=>{const r=indexedDB.open('csv-'+ ++serial);r.onerror=()=>reject(r.error);r.onsuccess=()=>resolve(r.result);r.onupgradeneeded=()=>{r.result.createObjectStore('sessions',{keyPath:'sessionId'});r.result.createObjectStore('chunks',{keyPath:['sessionId','chunkIndex']}).createIndex('sessionId','sessionId')}});
 await new Promise((resolve,reject)=>{const tx=db.transaction(['sessions','chunks'],'readwrite');for(const sessionId of sessions)tx.objectStore('sessions').put({sessionId});for(const chunk of chunks)tx.objectStore('chunks').put(chunk);tx.oncomplete=resolve;tx.onerror=()=>reject(tx.error)});
 return db;
}
const chunk=(chunkIndex,data,sessionId=1)=>({sessionId,chunkIndex,data});
function gps(i,sp=18+i*.08,extra={}){return {rowType:1,t:9999,gpsActive:1,gpsAccepted:1,sp,gpsCourse:1,gpsUtcUs:1000000+i*40000,gpsDate:211126,gpsFractionDigits:2,gpsBootId:7,gpsSeq:i+1,gpsMissing:0,gpsSynthetic:0,...extra}}
for(const gpsOnly of [false,true])test('real export preserves mixed CSV bytes, zeros, blanks and numeric chunk order: '+gpsOnly,async()=>{
 const rows=[{t:0,sp:0,ax:null,gpsOk:0,gpsSynthetic:0,gpsElevationM:-12.5},gps(0,0,{gpsElevationM:0}),{t:2,sp:NaN,ax:Infinity},{rowType:9,t:3,sp:12,gpsOk:undefined},gps(1,1,{gpsAccepted:undefined,gpsCourse:NaN})],pending=[{t:4,sp:0},gps(2,0)];
 const db=await database([chunk(10,rows.slice(3)),chunk(0,rows.slice(0,2)),chunk(2,rows.slice(2,3)),chunk(0,[{t:999}],2)],[1,2]);
 const {c,downloads,blobs}=context(db);c.sessionId=1;c.chunkBuffer=pending;
 const result=await c.exportSessionById(1,gpsOnly);
 assert.equal(await blobs[0].text(),(gpsOnly?c.gpsSamplesToCSV:c.samplesToCSV)(rows.concat(pending)));
 assert.equal(result.sampleCount,7);assert.equal(result.session.sessionId,1);assert.equal(c.chunkBuffer,pending);
 assert.deepEqual(downloads,[(gpsOnly?'blackbox_gps_':'blackbox_')+'1970-01-01-00-00-00.csv']);db.close();
});
test('writer settles before capture and only current owner tail is included once',async()=>{
 const db=await database([chunk(0,[{t:1}])],[1,2]),{c,blobs}=context(db);c.sessionId=1;c.chunkBuffer=[{t:2}];
 c.chunkWrite=Promise.resolve().then(()=>{c.chunkBuffer=[{t:3}]});
 assert.equal((await c.exportSessionById(1)).sampleCount,2);assert.equal(await blobs[0].text(),c.samplesToCSV([{t:1},{t:3}]));
 c.sessionId=2;c.chunkBuffer=[{t:999}];await c.exportSessionById(1);assert.equal(await blobs[1].text(),c.samplesToCSV([{t:1}]));db.close();
});
test('pending-only after failed writer exports without saving or consuming tail',async()=>{
 const db=await database(),{c,blobs}=context(db);c.sessionId=1;c.chunkBuffer=[{t:0},gps(0)];c.console={warn(){}};c.chunkWrite=Promise.reject(Error('quota'));
 assert.equal((await c.exportSessionById(1,true)).sampleCount,2);assert.equal(await blobs[0].text(),c.gpsSamplesToCSV(c.chunkBuffer));assert.equal(c.chunkBuffer.length,2);db.close();
});
test('many chunks prohibit raw getAll and serialize at most one chunk per call',async()=>{
 const chunks=Array.from({length:1200},(_,i)=>chunk(i,[{t:i*2,sp:0},{t:i*2+1,sp:1}])),db=await database(chunks),{c,blobs}=context(db),original=db.transaction.bind(db);
 let visits=0,calls=0,maxRows=0;
 db.transaction=(...args)=>{const tx=original(...args),store=tx.objectStore.bind(tx);tx.objectStore=name=>{const s=store(name);s.getAll=()=>{throw Error('whole-store getAll forbidden')};const index=s.index.bind(s);s.index=(...args)=>{const idx=index(...args);idx.getAll=()=>{throw Error('whole-session getAll forbidden')};return idx};if(name==='chunks'){const cursor=s.openCursor.bind(s);s.openCursor=(...args)=>{const r=cursor(...args);r.addEventListener('success',()=>{if(r.result)visits++});return r}}return s};return tx};
 const serialize=c.samplesToCSV;c.samplesToCSV=(rows,...args)=>{calls++;maxRows=Math.max(maxRows,rows.length);return serialize(rows,...args)};
 assert.equal((await c.exportSessionById(1)).sampleCount,2400);assert.equal(visits,1200);assert.equal(calls,1201);assert.equal(maxRows,2);
 assert.equal(await blobs[0].text(),serialize(chunks.flatMap(c=>c.data)));db.close();
});
for(const mode of ['abort','late abort','serialization','read'])test(mode+' failure never downloads a partial CSV',async()=>{
 const db=await database([chunk(0,[{t:0}]),chunk(1,[{t:1}])]),{c,downloads,blobs}=context(db),original=db.transaction.bind(db);let completed=false;
 db.transaction=(...args)=>{const tx=original(...args);tx.addEventListener('complete',()=>{completed=true});if(mode==='abort')queueMicrotask(()=>tx.abort());if(mode==='late abort'){const store=tx.objectStore.bind(tx);tx.objectStore=name=>{const s=store(name);if(name==='chunks'){const open=s.openCursor.bind(s);s.openCursor=(...args)=>{const r=open(...args);r.addEventListener('success',()=>{if(!r.result)tx.abort()});return r}}return s}}return tx};
 if(mode==='serialization'){const serialize=c.samplesToCSV;c.samplesToCSV=(rows,...args)=>{if(rows.some(r=>r.t===1))throw Error('serialization failed');return serialize(rows,...args)}}
 if(mode==='read'){db.transaction=(...args)=>{const tx=original(...args),store=tx.objectStore.bind(tx);tx.objectStore=name=>{const s=store(name);if(name==='chunks')s.openCursor=()=>{throw Error('read failed')};return s};return tx}}
 await assert.rejects(c.exportSessionById(1));assert.equal(downloads.length,0);assert.equal(blobs.length,0);assert.equal(completed,false);db.close();
});
test('snapshot excludes writes queued while chunks are being read and download waits for completion',async()=>{
 const db=await database([chunk(0,[{t:1}]),chunk(1,[{t:2}])]),{c,blobs}=context(db),serialize=c.samplesToCSV;let write,complete=false;
 const original=db.transaction.bind(db);db.transaction=(...args)=>{const tx=original(...args);if(args[1]==='readonly')tx.addEventListener('complete',()=>{complete=true});return tx};
 c.samplesToCSV=(rows,...args)=>{if(rows.length&&!write){write=new Promise((resolve,reject)=>{const tx=db.transaction('chunks','readwrite');tx.objectStore('chunks').put(chunk(2,[{t:3}]));tx.oncomplete=resolve;tx.onerror=()=>reject(tx.error)})}return serialize(rows,...args)};
 const result=await c.exportSessionById(1);assert.equal(complete,true);assert.equal(result.sampleCount,2);assert.equal(await blobs[0].text(),serialize([{t:1},{t:2}]));await write;db.close();
});
for(const [chunks,gpsOnly,message] of [[[],false,/No data/],[[chunk(0,[])],false,/No dashboard/],[[chunk(0,[gps(0)])],false,/No dashboard/],[[chunk(0,[{t:1}])],true,/No GPS timestamp/]])test('preserves no-matching-data error '+message,async()=>{
 const db=await database(chunks),{c,downloads}=context(db);await assert.rejects(c.exportSessionById(1,gpsOnly),message);assert.equal(downloads.length,0);db.close();
});
test('missing session refuses pending data',async()=>{const db=await database(),{c,downloads}=context(db);c.sessionId=2;c.chunkBuffer=[{t:1}];await assert.rejects(c.exportSessionById(2),/Session not found/);assert.equal(downloads.length,0);db.close()});
test('Runs preserves detector bytes across chunks, pending, mixed rows and quality gates',async()=>{
 const rows=Array.from({length:400},(_,i)=>gps(i,10+i*.08,{gpsSynthetic:i===0?1:0}));rows.splice(180,0,{t:5,sp:100});
 for(const mutate of [()=>{},r=>r[100].gpsAccepted=0,r=>r[100].gpsUtcUs=1,r=>r[100].gpsCourse=2]){
  const data=structuredClone(rows);mutate(data);const db=await database([chunk(1,data.slice(100,350)),chunk(0,data.slice(0,100))]),{c,blobs}=context(db);c.sessionId=1;c.chunkBuffer=data.slice(350);
  assert.equal((await c.exportSessionById(1,true,true)).sampleCount,data.length);assert.equal(await blobs[0].text(),c.runsToCSV(data));db.close();
 }
});
test('Runs refuses no attempts and more than 1000 attempts without downloading',async()=>{
 for(const rows of [[gps(0)],Array.from({length:1001*220},(_,i)=>gps(i,18+(i%220)*.08))]){
  const chunks=Array.from({length:Math.ceil(rows.length/220)},(_,i)=>chunk(i,rows.slice(i*220,(i+1)*220))),db=await database(chunks),{c,downloads}=context(db);
  assert.throws(()=>c.runsToCSV(rows),rows.length===1?/No performance attempts/:/More than 1000 attempts/);
  await assert.rejects(c.exportSessionById(1,true,true),rows.length===1?/No performance attempts/:/More than 1000 attempts/);assert.equal(downloads.length,0);db.close();
 }
});

test('Session CSV fills late altitude evidence across chunks using the exact boot, sequence and UTC',async()=>{
 const gpsFix=gps(0,20,{gpsAltitudeFixUtcUs:1000000,gpsElevationM:-2.5,gpsVerticalAccuracyM:1.25});
 const sample={t:1,gpsOk:1,gpsBootId:7,gpsSeq:1,gpsUtcUs:1000000};
 const stale={...sample,t:2,gpsUtcUs:1040000},reboot={...sample,t:3,gpsBootId:8};
 const db=await database([chunk(0,[sample,stale,reboot])]),{c,blobs}=context(db);
 c.sessionId=1;c.chunkBuffer=[gpsFix];
 assert.equal((await c.exportSessionById(1)).sampleCount,4);
 const [header,...rows]=(await blobs[0].text()).trim().split('\n');
 const columns=header.split(','),fields=['gps_elevation_m','gps_altitude_fix_utc_us_of_day','gps_vertical_accuracy_m'];
 assert.deepEqual(rows.map(row=>fields.map(field=>row.split(',')[columns.indexOf(field)])),[
  ['-2.5','1000000','1.25'],['','',''],['','','']
 ]);
 db.close();
});

test('Session CSV keeps each recorded speed and selected source together',async()=>{
 const rows=[
  {t:1,deviceTimeMs:100,sp:36,gpsSpeedMps:9,ekfSpeedMps:10,displaySpeedSource:1},
  {t:2,deviceTimeMs:133,sp:36,gpsSpeedMps:10,ekfSpeedMps:0.05,displaySpeedSource:2},
  {t:3,deviceTimeMs:166,sp:0,gpsSpeedMps:0,ekfSpeedMps:0,displaySpeedSource:2},
  {t:4,deviceTimeMs:199,sp:0,gpsSpeedMps:null,ekfSpeedMps:null,displaySpeedSource:0},
  {t:5,deviceTimeMs:232,sp:9},
  gps(0,9)
 ];
 const db=await database([chunk(0,rows)]),{c,blobs}=context(db);
 await c.exportSessionById(1);
 const [header,...data]=(await blobs[0].text()).trimEnd().split('\n');
 const columns=header.split(','),fields=['device_time_ms','speed','gps_speed_mps','ekf_speed_mps','display_speed_source'];
 assert.deepEqual(data.map(line=>fields.map(field=>line.split(',')[columns.indexOf(field)])),[
  ['100','36','9','10','ekf'],['133','36','10','0.05','gps'],['166','0','0','0','gps'],
  ['199','0','','','unavailable'],['232','9','','','']
 ]);
 db.close();
});

test('GPS diagnostics survive ingest, durable chunks and Saved data CSV export',async()=>{
 const db=await database(),{c,blobs}=context(db);
 vm.runInContext(slice('function gpsRows(','// GPS log health core.'),c);
 const event={seq:10,host_us:1000041,utc_us:1000000,date_ddmmyy:61226,fractional_digits:2,active:true,accepted:true,lat:0,lon:0,speed_mps:4,course_rad:0,
  ekf:{predicted:[0,3],gps:[0,4],corrected:[0,3.1],gain:[.1,.1],update_us:1000512,outcome:1,yaw_rad:.12,bias:[-.002,.001],window:{packets:8,max_batch:2,max_poll_gap_us:68000,max_poll_end_us:985000,gps_checksum_rejects_total:3,gps_gga_total:70,gps_gst_total:0,predictions:7,integrated_s:.038,coasted_s:.065,dv_e:0,dv_n:.023,bad_dt:0,no_evidence:0,no_heading:1}},
  crossing:{from_seq:9,fraction:.75,speed_mps:3.9,timestamp_ms:990,line:2,outcome:0,flags:1,revision:3}};
 Object.assign(event.ekf.window,{rx_split:1,rx_depth:14,rx_delay_us:18800,rx_dropped:96,shadow_at_us:990000,rejected_long_us:65000,shadow_next:{anchor_seq:9,age_us:41000,ready:1,guard:0,imu:2,blend:.3,paired:{ekf_mps:3,braking_trial_mps:2.8,braking_active:1,gravity_mps2:-.2,gravity_speed_mps:2.7}},shadow_probe:{age_us:1001200,ready:0,blend:3.2},forward_cal_dv:0,forward_tilt_dv:.02,forward_net_dv:-.01,
  drain:{host_us:999000,poll_gap_us:50100,elapsed_us:33,total:2,accel:2,samples:[[81,0,[0,-123,42]],[81,30,[1,2,3]],[0,0,[0,0,0]]]},horizontal_energy:.23,gyro_pitch_delta_rad:-.013,gyro_yaw_delta_rad:-.043,yaw_correction_rad:0,yaw_offset_rad:-1.23,yaw_withheld:4,guidance_yaw_rad:1.4,stages:{host_us:999000,attitude_us:997000,dt_s:.005,
  raw:[1,-2,9.8],calibrated:[.9,-2.1,9.7],linear:[0,-.3,.1],en:[-.1,.2],bias:[0,-.05],roll_deg:1,pitch_deg:2,yaw_rad:-.3,mount_rad:null,aligned_course_rad:0,tilt_correction_deg:[-1,2]}});
 const batch={version:1,simulated:false,boot_id:7,capacity:64,latest_seq:11,snapshot_us:1055000,events:[event,{...event,seq:11,host_us:1040041,ekf:null,crossing:null}]};
 batch.boot_yaw=[{sample:{host_us:5000,raw_deg:-90,prior_rad:null,post_rad:null,accepted:null},accepted_total:0,rejected_total:0},
  {sample:{host_us:500000,raw_deg:175,prior_rad:0,post_rad:0,accepted:false},accepted_total:7,rejected_total:1}];
 Object.assign(event.ekf.window,{yaw:{host_us:999500,raw_deg:1.5,prior_rad:.02,post_rad:.023,accepted:true},yaw_accepted:7,yaw_rejected:1});
 const rows=c.gpsRows(batch,null,1234).rows;
 await new Promise((resolve,reject)=>{const tx=db.transaction('chunks','readwrite');tx.objectStore('chunks').put(chunk(0,rows));tx.oncomplete=resolve;tx.onerror=()=>reject(tx.error)});
 await c.exportSessionById(1,true);
 const [header,...lines]=(await blobs[0].text()).trimEnd().split('\n');
 const column=(i,name)=>lines[i].split(',')[header.split(',').indexOf(name)];
 assert.equal(column(0,'gps_snapshot_us'),'');assert.equal(column(1,'gps_snapshot_us'),'1055000');
 assert.equal(column(0,'boot_yaw_wt901_deg'),'-90');assert.equal(column(0,'boot_yaw_accepted'),'');
 assert.equal(column(1,'boot_yaw_accepted'),'0');assert.equal(column(1,'boot_yaw_index'),'2');
 assert.equal(column(0,'yaw_accepted'),'1');assert.equal(column(0,'yaw_window_rejected'),'1');
 for(const [name,value] of Object.entries({rx_split:1,rx_depth:14,rx_delay_us:18800,rx_dropped:96,shadow_at_us:990000,shadow_next_anchor_seq:9,shadow_next_guard:0,shadow_next_ekf_mps:3,shadow_next_braking_trial_mps:2.8,shadow_next_braking_active:1,imu_rejected_long_us:65000,shadow_next_gravity_mps2:-.2,shadow_next_gravity_speed_mps:2.7,shadow_probe_gravity_speed_mps:'',shadow_probe_braking_trial_mps:'',shadow_next_blend:.3,shadow_probe_ready:0,shadow_probe_blend:3.2,imu_forward_cal_dv_mps:0,imu_forward_tilt_dv_mps:.02,imu_forward_net_dv_mps:-.01,imu_drain_total:2,imu_drain_p1_y:-123,imu_drain_p2_read_offset_us:30,imu_drain_p3_type:'',imu_sample_host_us:999000,imu_sample_attitude_us:997000,imu_sample_raw_body_y_mps2:-2,imu_sample_cal_body_z_mps2:9.7,imu_sample_linear_body_x_mps2:0,imu_sample_rotated_east_mps2:-.1,imu_sample_ekf_bias_north_mps2:-.05,imu_sample_fusion_pitch_correction_deg:-1,imu_sample_aligned_course_rad:0,imu_sample_mount_rad:'',imu_horizontal_energy_m2_s3:.23,imu_gyro_pitch_delta_rad:-.013,imu_gyro_yaw_delta_rad:-.043,ekf_yaw_correction_rad:0,wt901_yaw_offset_rad:-1.23,wt901_yaw_withheld:4,guidance_yaw_rad:1.4,ekf_pred_north_mps:3,ekf_gps_north_mps:4,ekf_post_north_mps:3.1,ekf_gain_north:.1,imu_accel_packets:8,imu_max_poll_gap_us:68000,imu_max_poll_end_us:985000,gps_checksum_rejects_total:3,gps_gga_total:70,gps_gst_total:0,imu_integrated_s:.038,ekf_position_coasted_s:.065,imu_dv_east_mps:0,imu_skip_heading:1,ekf_yaw_rad:.12,ekf_bias_east_mps2:-.002,crossing_from_seq:9,crossing_outcome:0,crossing_timestamp_ms:990,crossing_revision:3})){
  assert.equal(column(0,name),String(value),name);assert.equal(column(1,name),'',name);
 }
 db.close();
});

test('startup yaw commits without receiver fixes and exports offline after retries and reboot',async()=>{
 const db=await database(),{c}=context(db);
 vm.runInContext(slice('function gpsRows(','// GPS log health core.')+slice('async function saveStartupYaw(','async function collectGpsLog(')+slice('function patchRecordingSession(','async function captureRecordingMetadata('),c);
 const owner={sessionId:1};
 function batch(boot,after,ids){
  return {boot_id:boot,startup_after:after,boot_yaw:ids.map((n)=>({sample:{host_us:n*10,raw_deg:-n,accepted:null},accepted_total:0,rejected_total:0}))};
 }
 const first=batch(7,0,[1,2,3]);
 await c.saveStartupYaw(db,owner,first);await c.saveStartupYaw(db,owner,first);
 await c.saveStartupYaw(db,owner,batch(7,3,[4]));await c.saveStartupYaw(db,owner,batch(8,0,[1,2]));
 const {c:offline,blobs}=context(db);await offline.exportSessionById(1,true);
 const csv=async blob=>{const [header,...lines]=(await blob.text()).trimEnd().split('\n');return lines.map(l=>Object.fromEntries(header.split(',').map((key,i)=>[key,l.split(',')[i]])))};
 let rows=await csv(blobs[0]);assert.equal(rows.length,6);assert.ok(rows.every(r=>r.startup_yaw_only==='1'&&r.rmc_seq===''&&r.host_parse_us===''));
 await new Promise(resolve=>{const tx=db.transaction('chunks','readwrite');tx.objectStore('chunks').put(chunk(0,[gps(0),gps(1)]));tx.oncomplete=resolve});
 await offline.exportSessionById(1,true);rows=await csv(blobs[1]);assert.equal(rows.length,6);assert.equal(rows[0].rmc_seq,'1');assert.equal(rows[1].startup_yaw_only,'');
 assert.deepEqual(rows.map(r=>[r.boot_id,r.boot_yaw_index]),[['7','1'],['7','2'],['7','3'],['7','4'],['8','1'],['8','2']]);
 db.close();
});

for(const stored of [true,false])test('GPS CSV identifies the matching metadata boot, durable='+stored,async()=>{
 const db=await database([chunk(0,[gps(0),gps(0,10,{gpsBootId:8})])]);
 const {c,blobs}=context(db);
 const recordingMetadata={status:'captured',snapshot:{boot_id:7,build:{app_version:'v0.0.9-beta.6',source_sha:'abc123'},gps:{configured_model:'NEO-M9N',configured_rate_hz:25}}};
 if(stored)await new Promise((resolve,reject)=>{
  const tx=db.transaction('sessions','readwrite');
  tx.objectStore('sessions').put({sessionId:1,recordingMetadata});tx.oncomplete=resolve;tx.onerror=()=>reject(tx.error);
 });
 else c.failedRecordingMetadata.set(1,recordingMetadata);
 await c.exportSessionById(1,true);
 const [header,matched,other]=(await blobs[0].text()).trimEnd().split('\n').map(r=>r.split(',').slice(-4));
 assert.deepEqual(header,['firmware_version','firmware_sha','configured_gps_model','configured_gps_rate_hz']);
 assert.deepEqual(matched,['v0.0.9-beta.6','abc123','NEO-M9N','25']);
 assert.deepEqual(other,['','','','']);db.close();
});
