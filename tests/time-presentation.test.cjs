const {test}=require('node:test'),assert=require('node:assert/strict'),vm=require('node:vm'),fs=require('node:fs');
const html=fs.readFileSync('sensors/blackbox/web/dashboard.html','utf8');
function display(){
 const fields=new Map(),c={Math,Number,activeTrack:{type:'loop'},lapTracker:null,referenceLap:null,$:id=>{if(!fields.has(id))fields.set(id,{});return fields.get(id)}};
 vm.createContext(c);vm.runInContext(html.slice(html.indexOf('function renderLapClock('),html.indexOf('let lapPersistenceError')),c);return c;
}
test('elapsed clock uses full contrast digits and keeps meaningful fractional zeros',()=>{
 const c=display();for(const [ms,want] of [[0,'0<small>.000</small>'],[3020,'3<small>.020</small>'],[63004,'1:03<small>.004</small>']]){
 c.renderLapClock(ms);assert.equal(c.$('lap-time').innerHTML,want)}
});
test('route distance fill clears after loss of match and never invents a finish',()=>{
 const c=display();c.updateLapProgress(true);assert.equal(c.$('lap-progress-label').textContent,'Reference lap needed');
 c.referenceLap={};c.lapTracker={reliable:true,match:{valid:true,progress:63}};c.updateLapProgress(true);assert.equal(c.$('lap-progress-bar').value,63);assert.equal(c.$('lap-progress-value').textContent,'63%');
 c.lapTracker.reliable=false;c.updateLapProgress(true);assert.equal(c.$('lap-progress-bar').hidden,true);assert.equal(c.$('lap-progress-bar').value,0);assert.equal(c.$('lap-progress-value').textContent,'—');
});
test('delta trends cannot change the displayed numeric string or hide unavailable state',()=>{
 const fields=new Map();const d={Number,Math,fmtDelta:ms=>(ms>0?'+':'')+(ms/1000).toFixed(2),$:id=>{if(!fields.has(id))fields.set(id,{textContent:'',style:{},classList:{add(){},remove(){}}});return fields.get(id)}};vm.createContext(d);vm.runInContext(html.slice(html.indexOf('function updateDeltaBar('),html.indexOf('async function saveNewRefLap(')),d);
 for(const trend of [-100,0,100]){d.updateDeltaBar({deltaMs:180,hasRef:true,trend});assert.equal(d.$('delta-text').textContent,'+0.18s');assert.match(d.$('delta-text').className,/bbNum/)}
 d.updateDeltaBar({deltaMs:null,hasRef:false});assert.equal(d.$('delta-text').textContent,'—');assert.equal(d.$('delta-reason').textContent,'No reference');
 d.updateDeltaBar({deltaMs:null,hasRef:true,reason:'Off reference route'});assert.equal(d.$('delta-reason').textContent,'Off reference');assert.equal(d.$('delta-reason').title,'Off reference route');
});

test('portrait timing class follows elapsed digits and resets on a new lap',()=>{
 const c=display(),field=c.$('lap-time');field.dataset={};
 for(const [ms,width] of [[59000,'seconds'],[60000,'minutes'],[600000,'long'],[0,'seconds']]){
  c.renderLapClock(ms);assert.equal(field.dataset.width,width);
 }
});
