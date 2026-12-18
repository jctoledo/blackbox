const {test}=require('node:test'),assert=require('node:assert/strict'),vm=require('node:vm'),fs=require('node:fs');
const html=fs.readFileSync('sensors/blackbox/web/dashboard.html','utf8');
test('lap values keep all significant zeros, separators and millisecond precision',()=>{
 const field={dataset:{}},c={$:()=>field};vm.createContext(c);
 vm.runInContext(html.slice(html.indexOf('function fmtLapTime('),html.indexOf('function updateLapProgress(')),c);
 for(const [ms,saved,live] of [[0,'0:00.000','0.000'],[3,'0:00.003','0.003'],[3284,'0:03.284','3.284'],[63020,'1:03.020','1:03.020'],[600100,'10:00.100','10:00.100']]){
  assert.equal(c.fmtLapTime(ms),saved);
  c.renderLapClock(ms);
  assert.equal(field.innerHTML.replace(/<\/?small>/g,''),live);
 }
});
test('delta trends cannot change the displayed numeric string or hide unavailable state',()=>{
 const fields=new Map();const d={Number,Math,fmtDelta:ms=>(ms>0?'+':'')+(ms/1000).toFixed(2),$:id=>{if(!fields.has(id))fields.set(id,{textContent:'',style:{},classList:{add(){},remove(){}}});return fields.get(id)}};vm.createContext(d);vm.runInContext(html.slice(html.indexOf('function updateDeltaBar('),html.indexOf('async function saveNewRefLap(')),d);
 for(const trend of [-100,0,100]){d.updateDeltaBar({deltaMs:180,hasRef:true,trend});assert.equal(d.$('delta-text').textContent,'+0.18s');assert.match(d.$('delta-text').className,/bbNum/)}
 d.updateDeltaBar({deltaMs:null,hasRef:false});assert.equal(d.$('delta-text').textContent,'—');assert.equal(d.$('delta-reason').textContent,'No reference');
 d.updateDeltaBar({deltaMs:null,hasRef:true,reason:'Off reference route'});assert.equal(d.$('delta-reason').textContent,'Off reference');assert.equal(d.$('delta-reason').title,'Off reference route');
});
