const {test}=require('node:test'),assert=require('node:assert/strict'),vm=require('node:vm'),fs=require('node:fs');
const html=fs.readFileSync('sensors/blackbox/web/dashboard.html','utf8');
function context(){const c={Math,Number,Error};vm.createContext(c);vm.runInContext(html.slice(html.indexOf('class RollingRuns{'),html.indexOf('const rollingRuns='))+';this.Runs=RollingRuns;',c);return c}
function row(i,speed,extra={}){return {rowType:1,gpsActive:1,gpsAccepted:1,sp:speed,gpsCourse:1,gpsUtcUs:1000000+i*40000,gpsDate:211126,gpsFractionDigits:2,gpsBootId:7,gpsSeq:i+1,gpsMissing:0,gpsSynthetic:0,...extra}}
function ramp(detector,extra=()=>({})){for(let i=0;i<220;i++)detector.update(row(i,18+i*.08,extra(i)))}
test('rolling interval uses interpolated receiver epochs, independent of browser batching',()=>{const c=context(),d=new c.Runs();ramp(d,()=>({t:9000}));const result=d.results.find(r=>r.status==='accepted');assert.ok(result);assert.ok(Math.abs(result.seconds-5.588)<1e-9);assert.equal(result.synthetic,0)});
test('gaps, reboots, date changes, invalid fixes and course deviation cannot complete a run',()=>{for(const bad of [{gpsBoundary:3},{gpsSeq:900},{gpsBootId:8},{gpsDate:221126},{gpsAccepted:0},{gpsCourse:2},{gpsUtcUs:null}]){const c=context(),d=new c.Runs();ramp(d,i=>i===60?bad:{});assert.equal(d.results.filter(r=>r.status==='accepted').length,0);assert.ok(d.results.some(r=>r.status==='rejected'))}});
test('duplicate epochs cannot shorten a run and non-increasing UTC aborts it',()=>{const c=context(),d=new c.Runs();for(let i=0;i<220;i++){const r=row(i,18+i*.08);d.update(r);d.update(r)}assert.ok(Math.abs(d.results[0].seconds-5.588)<1e-9);const b=new c.Runs();ramp(b,i=>i===60?{gpsUtcUs:1000000}:{});assert.equal(b.results.some(r=>r.status==='accepted'),false)});
test('a brief finish-threshold spike is not a completed interval',()=>{const c=context(),d=new c.Runs();for(let i=0;i<220;i++){let speed=Math.min(18+i*.08,70*.44704-.2);if(i===180)speed=70*.44704+.01;d.update(row(i,speed))}assert.equal(d.results.some(r=>r.status==='accepted'),false)});
test('starting above the lower threshold cannot invent the missing start',()=>{const c=context(),d=new c.Runs();for(let i=0;i<150;i++)d.update(row(i,22+i*.08));assert.equal(d.results.length,0)});
test('synthetic provenance survives a complete estimate',()=>{const c=context(),d=new c.Runs();ramp(d,()=>({gpsSynthetic:1}));assert.equal(d.results[0].synthetic,1)});
for(const syntheticIndex of [0,26])test('synthetic '+(syntheticIndex?'lower start endpoint':'eligibility lead-in')+' taints the result and CSV',()=>{
 const c=context(),d=new c.Runs();ramp(d,i=>({gpsSynthetic:i===syntheticIndex?1:0}));
 assert.equal(d.results.find(r=>r.status==='accepted').synthetic,1);
 vm.runInContext(html.slice(html.indexOf('function runsToCSV('),html.indexOf('// End receiver-time rolling intervals.')),c);
 const rows=Array.from({length:220},(_,i)=>row(i,18+i*.08,{gpsSynthetic:i===syntheticIndex?1:0}));
 const result=c.runsToCSV(rows).trim().split('\n').find(line=>line.startsWith('45-70 mph,accepted,'));assert.equal(result.split(',').at(-1),'1');
});
test('direction reversal across interpolated start endpoints rejects the attempt',()=>{
 const c=context(),d=new c.Runs();ramp(d,i=>i===26?{gpsCourse:1+Math.PI}:{});
 assert.equal(d.results.some(r=>r.status==='accepted'),false);assert.ok(d.results.some(r=>r.status==='rejected'&&/Direction changed/.test(r.reason)));
});
test('rejected attempts retain lead-in provenance and interrupted eligibility does not taint a new lead-in',()=>{
 const c=context(),rejected=new c.Runs();ramp(rejected,i=>i===0?{gpsSynthetic:1}:i===26?{gpsCourse:1+Math.PI}:{});
 assert.equal(rejected.results.find(r=>r.status==='rejected').synthetic,1);
 for(const boundary of [{gpsBootId:8},{gpsSeq:900},{gpsAccepted:0}]){
  const d=new c.Runs();ramp(d,i=>i===0?{gpsSynthetic:1}:i===1?boundary:{});
  assert.equal(d.results.find(r=>r.status==='accepted').synthetic,0);
 }
});
test('result retention remains bounded and reset clears synthetic eligibility',()=>{
 const c=context(),d=new c.Runs();
 for(let run=0;run<1001;run++)for(let i=0;i<220;i++)d.update(row(run*220+i,18+i*.08));
 assert.equal(d.results.length,1000);assert.equal(d.dropped,1);assert.ok(d.results.every(r=>r.status==='accepted'));
 d.reset();d.update(row(0,18,{gpsSynthetic:1}));d.reset();ramp(d);
 assert.equal(d.results.length,1);assert.equal(d.results[0].synthetic,0);assert.equal(d.dropped,0);
});
test('Runs CSV is derived from saved GPS evidence and reports rejected attempts',()=>{
 const c=context();vm.runInContext(html.slice(html.indexOf('function runsToCSV('),html.indexOf('// End receiver-time rolling intervals.')),c);
 const rows=Array.from({length:220},(_,i)=>row(i,18+i*.08,{gpsSynthetic:1}));
 const csv=c.runsToCSV(rows).trim().split('\n');assert.ok(csv.length>=2);assert.match(csv[1],/^45-70 mph,accepted,/);assert.ok(Math.abs(Number(csv[1].split(',')[3])-5.588)<1e-9);assert.equal(csv[1].split(',').at(-1),'1');
 rows[60]={...rows[60],gpsAccepted:0};assert.match(c.runsToCSV(rows),/rejected,GPS evidence incomplete/);
 assert.throws(()=>c.runsToCSV([]),/No performance attempts/);
});

for(const interval of [{label:'30-60 mph',lo:30*.44704,hi:60*.44704},{label:'50-100 km/h',lo:50/3.6,hi:100/3.6}]){
 test(interval.label+' interpolates exact thresholds and rejects interrupted lead-in',()=>{
  const c=context(),d=new c.Runs(interval);for(let i=0;i<400;i++)d.update(row(i,10+i*.08));
  const accepted=d.results.filter(r=>r.status==='accepted');assert.equal(accepted.length,1);assert.ok(Math.abs(accepted[0].seconds-(interval.hi-interval.lo)/2)<1e-8);assert.equal(accepted[0].interval,interval.label);
  const b=new c.Runs(interval);b.update(row(0,interval.lo-1));b.update(row(1,interval.lo-.1));b.update(row(2,interval.lo+.1));for(let i=3;i<200;i++)b.update(row(i,interval.lo+.1+i*.08));assert.equal(b.results.length,0);
 });
}
test('no start from a brief threshold spike and no repeat until rearmed below threshold',()=>{const c=context(),d=new c.Runs();for(let i=0;i<220;i++)d.update(row(i,i===30?20.15:i===31?19.9:19.6));assert.equal(d.results.some(r=>r.status==='accepted'),false);assert.ok(d.results.some(r=>r.reason==='Start not sustained'))});

test('all intervals work at 5 Hz and rearm only on a new below-threshold lead-in',()=>{
 const c=context();for(const interval of vm.runInContext('runIntervals.filter(i=>!i.kind)',c)){
  const d=new c.Runs(interval);for(let i=0;i<100;i++)d.update(row(i,interval.lo-2+i*.4,{gpsUtcUs:1000000+i*200000}));
  assert.equal(d.results.filter(r=>r.status==='accepted').length,1);
  assert.ok(Math.abs(d.results[0].seconds-(interval.hi-interval.lo)/2)<1e-8);
 }
});
test('CSV preserves distinct SI thresholds and all three detector results',()=>{
 const c=context();vm.runInContext(html.slice(html.indexOf('function runsToCSV('),html.indexOf('// End receiver-time rolling intervals.')),c);
 const rows=Array.from({length:400},(_,i)=>row(i,10+i*.08));const csv=c.runsToCSV(rows);
 for(const label of ['45-70 mph','30-60 mph','50-100 km/h'])assert.ok(csv.includes(label+',accepted,'));
});
test('80-120 km/h has independent exact thresholds, source endpoints and SIM/gap evidence',()=>{
 const c=context(),interval=vm.runInContext('runIntervals.find(i=>i.label==="80-120 km/h")',c);assert.ok(interval,'80–120 preset exists');
 assert.equal(interval.lo,80/3.6);assert.equal(interval.hi,120/3.6);
 const d=new c.Runs(interval);for(let i=0;i<400;i++)d.update(row(i,10+i*.08,{gpsSynthetic:i===0?1:0,t:900000+i}));
 const r=d.results.find(r=>r.status==='accepted');assert.ok(r);assert.ok(Math.abs(r.seconds-50/9)<1e-8);assert.equal(r.interval,'80-120 km/h');assert.equal(r.synthetic,1);assert.equal(r.boot,7);assert.equal(r.date,211126);
 assert.equal(r.startSeq,153);assert.equal(r.endSeq,293);assert.ok(Math.abs(r.startUs-(1000000+(80/3.6-10)/2*1e6))<1e-8);
 const gap=new c.Runs(interval);for(let i=0;i<400;i++)gap.update(row(i,10+i*.08,i===200?{gpsMissing:1}:{}));assert.equal(gap.results.some(r=>r.status==='accepted'),false);assert.ok(gap.results.some(r=>r.status==='rejected'&&r.reason==='GPS gap or clock boundary'));
 vm.runInContext(html.slice(html.indexOf('function runsToCSV('),html.indexOf('// End receiver-time rolling intervals.')),c);const csv=c.runsToCSV(Array.from({length:400},(_,i)=>row(i,10+i*.08)));assert.match(csv,/80-120 km\/h,accepted,/);
});

test('braking time and distance use descending crossings, including fractional endpoints',()=>{
 const c=context();
 vm.runInContext(html.slice(html.indexOf('function runsToCSV('),html.indexOf('// End receiver-time rolling intervals.')),c);
 for(const interval of vm.runInContext("runIntervals.filter(i=>i.kind==='braking')",c)){
  for(const dt of [.04,.2]){
   const decel=3, duration=(interval.lo-interval.hi)/decel, distance=(interval.lo+interval.hi)*duration/2;
   const rows=Array.from({length:Math.ceil((duration+2)/dt)},(_,i)=>row(i,Math.max(0,interval.lo+2.15-decel*i*dt),{gpsUtcUs:1000000+Math.round(i*dt*1e6)}));
   const detector=new c.Runs(interval);rows.forEach(r=>detector.update(r));
   const result=detector.results.find(r=>r.status==='accepted');assert.ok(result,interval.label);
   assert.ok(Math.abs(result.seconds-duration)<1e-8);assert.ok(Math.abs(result.brakingDistanceM-distance)<1e-7);
   const csv=c.runsToCSV(rows).split('\n');const col=csv[0].split(',').indexOf('braking_interval_distance_m');
   assert.equal(Number(csv.find(line=>line.startsWith(interval.label+',accepted,')).split(',')[col]),result.brakingDistanceM);
   rows[Math.ceil(1/dt)].gpsMissing=1;
   assert.ok(!c.runsToCSV(rows).includes(interval.label+',accepted,'));
  }
 }
});
