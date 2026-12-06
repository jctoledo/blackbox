const {test}=require('node:test');
const assert=require('node:assert/strict');
const vm=require('node:vm');
const fs=require('node:fs');
const html=fs.readFileSync('sensors/blackbox/web/dashboard.html','utf8');
const code=html.slice(html.indexOf('// Responsive driving layout.'),html.indexOf('// End responsive driving layout.'));
function context(landscape){
 const classes=new Set(),elements=new Map();let changed;
 const media={matches:landscape,addEventListener:(_,f)=>{changed=f}};
 const c={document:{body:{classList:{contains:v=>classes.has(v),remove:v=>classes.delete(v),toggle(v,on){if(on===undefined)on=!classes.has(v);if(on)classes.add(v);else classes.delete(v);return on}}}},matchMedia:()=>media,$:id=>{if(!elements.has(id))elements.set(id,{classList:{remove(){}},setAttribute(k,v){this[k]=v}});return elements.get(id)},requestAnimationFrame:fn=>fn(),resize(){},startRecording(){throw Error('Orientation started recording')},deactivateTrack(){throw Error('Orientation stopped timing')}};
 vm.createContext(c);vm.runInContext(code,c);return {classes,elements,rotate:landscape=>{media.matches=landscape;changed()}};
}
test('landscape automatically enters cluster and portrait restores ordinary dashboard',()=>{
 const p=context(false);assert.equal(p.classes.has('cluster-view'),false);p.rotate(true);assert.equal(p.classes.has('cluster-view'),true);assert.equal(p.classes.has('drive-view'),true);assert.equal(p.elements.get('drive-mode').textContent,'Dashboard');p.rotate(false);assert.equal(p.classes.has('drive-view'),false);
});
test('Dashboard gives an explicit escape from automatic cluster without changing orientation',()=>{
 const p=context(true);p.elements.get('drive-mode').onclick();assert.equal(p.classes.has('cluster-view'),false);assert.equal(p.classes.has('drive-view'),false);p.elements.get('drive-mode').onclick();assert.equal(p.classes.has('cluster-view'),true);
});
test('portrait manual Drive view and parked Analysis remain independently usable',()=>{
 const p=context(false);p.elements.get('drive-mode').onclick();assert.equal(p.classes.has('drive-view'),true);assert.equal(p.classes.has('cluster-view'),false);p.elements.get('analysis-mode').onclick();assert.equal(p.classes.has('analysis-view'),true);assert.equal(p.classes.has('drive-view'),false);p.rotate(true);assert.equal(p.classes.has('cluster-view'),false);p.elements.get('analysis-mode').onclick();assert.equal(p.classes.has('cluster-view'),true);
});
function peaks(){const c={Number,Math};vm.createContext(c);vm.runInContext(html.slice(html.indexOf('class EffortPeaks{'),html.indexOf('const effortPeaks='))+';this.Peaks=EffortPeaks;',c);return new c.Peaks();}
test('sustained peaks use time-weighted windows and distinguish braking from acceleration',()=>{
 const p=peaks();for(let t=0;t<=1000;t+=50)p.update(t,.4,true);assert.ok(Math.abs(p.accel-.4)<1e-8);assert.equal(p.brake,0);
 for(let t=1050;t<=2000;t+=50)p.update(t,-.6,true);assert.ok(Math.abs(p.brake-.6)<1e-8);assert.ok(Math.abs(p.accel-.4)<1e-8);
});
test('spikes, outages and repeated packets cannot masquerade as sustained effort',()=>{
 const p=peaks();for(let t=0;t<=500;t+=50)p.update(t,t===250?1:0,true);assert.ok(p.accel<.11);
 p.reset();p.update(0,1,true);p.update(600,1,true);assert.equal(p.accel,null);
 for(let i=0;i<20;i++)p.update(600,1,true);assert.equal(p.accel,null);
 p.update(650,NaN,true);p.update(700,1,false);assert.equal(p.accel,null);
});
test('device millisecond rollover does not create an enormous effort window',()=>{
 const p=peaks();for(let i=0;i<=10;i++)p.update((0xfffffff0+i*50)>>>0,.3,true);assert.ok(Math.abs(p.accel-.3)<1e-8);
});
test('left and right sustained peaks keep independent signs',()=>{
 const p=peaks();for(let t=0;t<=500;t+=50)p.update(t,0,true,-.7);assert.ok(Math.abs(p.left-.7)<1e-8);assert.equal(p.right,0);
 for(let t=550;t<=1100;t+=50)p.update(t,0,true,.4);assert.ok(Math.abs(p.right-.4)<1e-8);
});

test('force scale preserves direction and marks clipping without dropping the dot offscreen',()=>{
 const c={Math,Number};vm.createContext(c);vm.runInContext(html.slice(html.indexOf('function forcePoint('),html.indexOf('function clearForces(')),c);
 const p=c.forcePoint(3,-4,1);assert.equal(p.clipped,true);assert.ok(Math.abs(Math.max(Math.abs(p.x),Math.abs(p.y))-1)<1e-10);assert.ok(p.x>0&&p.y<0);
 assert.equal(c.forceLoadPoint(.8,.8,1).x,-.8);assert.equal(c.forceLoadPoint(.8,.8,1).y,.8);assert.equal(c.forcePoint(.8,.8,1).clipped,false);assert.equal(c.forcePoint(.8,.8,1).x,.8);
 assert.equal(c.forcesUsable(1,40,20),true);for(const age of [null,undefined,-1,301,NaN])assert.equal(c.forcesUsable(1,age,20),false);assert.equal(c.forcesUsable(0,40,20),false);for(const age of [null,undefined,-1,201,NaN])assert.equal(c.forcesUsable(1,40,age),false);
});
test('force plot, readouts and peaks share right-positive / acceleration-positive packet convention',()=>{
 const c={Math,Number,Date:{now:()=>1000},forcesUsable:()=>true,gpsOk:1,timing:{gps_age_ms:0},gx:.4,gy:.3,now:4000000,motionNow:1000,trail:[],TRAIL_DURATION_MS:3000,currentScale:1,$:()=>({textContent:''}),clearForces:()=>assert.fail('fresh packet cleared')};vm.createContext(c);
 vm.runInContext(html.slice(html.indexOf('    // Vehicle acceleration convention:'),html.indexOf('    lastGpsState=gpsOk;')),c);
 assert.equal(c.trail[0].x,.4);assert.equal(c.trail[0].y,-.3);assert.equal(c.trail[0].t,1000);
 const p=peaks();for(let t=0;t<=500;t+=50)p.update(t,.3,true,.4);assert.ok(Math.abs(p.right-.4)<1e-9);assert.ok(Math.abs(p.accel-.3)<1e-9);
});
test('horizontal swipes cycle instrument tabs without changing timing or recording',()=>{
 const elements=new Map(),classes=new Set(['cluster-view']);const c={performance:{now:()=>100},requestAnimationFrame:fn=>fn(),resize(){},drawG(){},document:{body:{classList:{contains:k=>classes.has(k),remove:k=>classes.delete(k),toggle(k,on){if(on===undefined)on=!classes.has(k);on?classes.add(k):classes.delete(k);return on}}}},$:id=>{if(!elements.has(id))elements.set(id,{handlers:{},setAttribute(k,v){this[k]=v},addEventListener(k,fn){this.handlers[k]=fn}});return elements.get(id)}};vm.createContext(c);vm.runInContext(html.slice(html.indexOf("let clusterInstrument='speed'"),html.indexOf('// End selectable cluster instrument.')),c);
 elements.get('instrument-reveal').onclick();assert.equal(classes.has('instrument-picker'),true);assert.equal(elements.get('instrument-reveal')['aria-expanded'],'true');
 const events=elements.get('g-card').handlers,start={touches:[{clientX:150,clientY:80}],target:{closest:()=>null}},end={changedTouches:[{clientX:50,clientY:82}]};
 events.touchstart(start);events.touchend(end);assert.equal(elements.get('cluster-forces')['aria-pressed'],'true');assert.equal(classes.has('instrument-picker'),false);
 events.touchstart(start);events.touchcancel();events.touchend(end);assert.equal(elements.get('cluster-forces')['aria-pressed'],'true');
 events.touchstart(start);events.touchend(end);assert.equal(elements.get('cluster-peaks')['aria-pressed'],'true');
 events.touchstart(start);events.touchend(end);assert.equal(elements.get('cluster-runs')['aria-pressed'],'true');
 events.touchstart(start);events.touchend(end);assert.equal(elements.get('cluster-speed')['aria-pressed'],'true');
});
test('sustained effort qualifies low-speed acceleration in explicit metres per second',()=>{
 const c={Number,Math};vm.createContext(c);vm.runInContext(html.slice(html.indexOf('function forcesUsable('),html.indexOf('function clearForces('))+html.slice(html.indexOf('class EffortPeaks{'),html.indexOf('const effortPeaks='))+';this.Peaks=EffortPeaks;',c);
 for(const speed of [2.8,3.0,3.3]){const p=new c.Peaks();for(let t=0;t<=500;t+=50)p.update(t,.2,c.sustainedEffortUsable(speed,1,0,0));assert.ok(Math.abs(p.accel-.2)<1e-8)}
 for(const [speed,gps,gpsAge,imuAge] of [[2.7,1,0,0],[1,1,0,0],[3,0,0,0],[3,1,301,0],[3,1,0,201],[3,1,0,null]]){const p=new c.Peaks();for(let t=0;t<=500;t+=50)p.update(t,.2,c.sustainedEffortUsable(speed,gps,gpsAge,imuAge));assert.equal(p.accel,null)}
});

test('load bars point toward occupant load and distinguish throttle from braking',()=>{
 const els=new Map();
 const c={$:id=>{if(!els.has(id))els.set(id,{});return els.get(id)}};
 vm.createContext(c);
 vm.runInContext(html.slice(html.indexOf('function updateReadouts('),html.indexOf('function resetState()',html.indexOf('function updateReadouts('))),c);
 c.updateReadouts(.5,-1.25);
 assert.equal(c.$('lat-force-label').textContent,'LEFT LOAD');
 assert.match(c.$('lat-g').innerHTML,/--start:25%;--fill:25%/);
 assert.equal(c.$('lon-force-label').textContent,'BRAKE');
 assert.match(c.$('lon-g').innerHTML,/1\.25.*--start:0%;--fill:50%/);
 c.updateReadouts(-.5,.25);
 assert.match(c.$('lat-g').innerHTML,/--start:50%;--fill:25%/);
 assert.match(c.$('lon-g').innerHTML,/--start:50%;--fill:12.5%/);
});

test('recording health distinguishes no fix, a stopped motion sensor, stale readings and a pending save',()=>{
 const c={};vm.createContext(c);vm.runInContext(html.slice(html.indexOf('function captureIndicators('),html.indexOf('function renderCaptureHealth(')),c);
 const rates={at:10,fix:true,gps:24.9,imu:197};
 const ok=c.captureIndicators(rates,20,2400,true);
 assert.equal(ok.gps,'25 Hz');assert.equal(ok.imu,'197 Hz');assert.equal(ok.save,'2 s ago');
 assert.equal(c.captureIndicators({...rates,fix:false},20,0,false).gps,'No fix');
 assert.equal(c.captureIndicators({...rates,imu:0},20,0,false).imuWarn,true);
 const old=c.captureIndicators(rates,2600,0,false);
 assert.equal(old.gps,'Waiting');assert.equal(old.imu,'—');assert.equal(old.save,'Waiting');
});

test('missing GPS acceleration leaves every other fusion reading usable',()=>{
 const elements=new Map();const c={$:id=>{if(!elements.has(id))elements.set(id,{});return elements.get(id)}};
 vm.createContext(c);vm.runInContext(html.slice(html.indexOf('function renderFusionPanel('),html.indexOf('async function updateDiag()')),c);
 c.renderFusionPanel({lon_raw:0,gps_accel:null,gps_weight:0,gps_rejected:false,pitch_corr:1,tilt_valid:false});
 assert.equal(c.$('lon-raw').textContent,'0.000 m/s²');assert.equal(c.$('d-gps-acc').textContent,'—');
 assert.equal(c.$('gps-wt').textContent,'0%');assert.equal(c.$('gps-rej').textContent,'No');
 assert.equal(c.$('pitch-corr').textContent,'1.0°');assert.equal(c.$('tilt-xy').textContent,'Uncalibrated');
 c.renderFusionPanel();assert.equal(c.$('gps-rej').textContent,'—');
});
