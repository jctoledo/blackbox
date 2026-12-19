const {test}=require('node:test'),assert=require('node:assert/strict'),vm=require('node:vm'),fs=require('node:fs');
const html=fs.readFileSync('sensors/blackbox/web/dashboard.html','utf8');
function setup(saved,fail=false){
 const fields=new Map(),storage={value:saved,getItem(){if(fail)throw Error('blocked');return this.value},setItem(_,v){if(fail)throw Error('blocked');this.value=v}};
 let now=0;
 const c={Math,performance:{now:()=>now},localStorage:storage,speed_ema:96.56064,maximumFreshSpeed:112.65408,$:id=>{
  if(!fields.has(id))fields.set(id,{textContent:'',dataset:{},classList:{remove(){}}});
  return fields.get(id);
 }};
 vm.createContext(c);
 vm.runInContext(html.slice(html.indexOf('// Speed display preferences.'),html.indexOf('// End speed display preferences.')),c);
 return {fields,storage,c,advance:ms=>{now+=ms}};
}
test('speed and maximum convert together and preserve raw km/h state',()=>{
 const p=setup('mph');p.c.updateLiveSpeed(96.56064);
 assert.equal(p.fields.get('speed').textContent,'60');assert.equal(p.fields.get('speed-maximum').textContent,70);
 p.fields.get('menu-units').onclick();assert.equal(p.storage.value,'km/h');assert.equal(p.fields.get('speed').textContent,'97');assert.equal(p.c.speed_ema,96.56064);
 p.fields.get('menu-units').onclick();assert.equal(p.fields.get('speed-maximum-unit').textContent,'mph');assert.equal(p.fields.get('speed-maximum').textContent,70);
});
test('invalid or blocked preferences fall back and unit switching still works',()=>{
 for(const [value,fail] of [['junk',false],['mph',true]]){
  const p=setup(value,fail);p.c.updateLiveSpeed(96.56064);
  assert.equal(p.fields.get('speed-unit').textContent,'km/h');
  p.fields.get('menu-units').onclick();assert.equal(p.fields.get('speed').textContent,'60');
 }
});
test('unit switches preserve a startup, expired or offline dash and fresh stationary zero',()=>{
 const p=setup('mph'),speed=p.fields.get('speed'),compact=p.fields.get('cluster-speed-value'),status=p.fields.get('speed-status');
 const switchUnits=()=>p.fields.get('menu-units').onclick();
 assert.equal(status.textContent,'Waiting for GPS');switchUnits();assert.equal(speed.textContent,'—');assert.equal(compact.textContent,'—');
 p.c.updateLiveSpeed(150);p.advance(300);switchUnits();assert.notEqual(speed.textContent,'—');
 p.advance(1);switchUnits();assert.notEqual(speed.textContent,'—');assert.equal(status.textContent,'Last reading · slow link');
 p.advance(1200);switchUnits();assert.equal(speed.textContent,'—');assert.equal(compact.textContent,'—');assert.equal(status.textContent,'No fresh data');
 p.c.updateLiveSpeed(0);assert.equal(speed.textContent,'0');assert.equal(compact.textContent,'0');assert.equal(status.textContent,'');
 p.c.updateLiveSpeed(null,'Offline');switchUnits();assert.equal(speed.textContent,'—');assert.equal(compact.textContent,'—');assert.equal(status.textContent,'Offline');
});

test('speed scale changes its labels and fill with units and leaves overscale digits intact',()=>{
 const p=setup('mph'),ticks=Array.from({length:5},()=>({}));
 const scale=p.fields.get('speed-scale');
 Object.assign(scale,{dataset:{},querySelectorAll:()=>ticks,style:{setProperty(key,value){this[key]=value}}});
 p.c.updateLiveSpeed(96.56064);p.c.renderSpeedUnits();
 assert.deepEqual(ticks.map(t=>t.textContent),[0,40,80,120,160]);
 assert.equal(scale.style['--reading'],'37.5%');
 p.fields.get('menu-units').onclick();
 assert.deepEqual(ticks.map(t=>t.textContent),[0,60,120,180,240]);
 p.c.renderSpeedValue(265);
 assert.equal(scale.style['--reading'],'100%');
 assert.equal(p.fields.get('speed').textContent,'265');
 p.c.updateLiveSpeed(null);assert.equal(scale.hidden,true);assert.equal(scale.style['--reading'],'0%');
});

test('slow receipts keep an explicitly delayed speed in both views until stale or invalid',()=>{
 const p=setup('km/h');
 p.c.updateLiveSpeed(80);
 for(const ms of [605,1060,1200]){
  p.advance(ms);p.c.renderLiveSpeed();
  assert.equal(p.fields.get('speed').textContent,'80');
  assert.equal(p.fields.get('cluster-speed-value').textContent,'80');
  assert.equal(p.fields.get('cluster-gps').textContent,'Last reading · slow link');
  p.c.updateLiveSpeed(80);
 }
 p.advance(40);p.c.updateLiveSpeed(80);
 assert.equal(p.fields.get('speed-status').textContent,'');
 p.c.updateLiveSpeed(null,'GPS stale');assert.equal(p.fields.get('speed').textContent,'—');
 p.c.updateLiveSpeed(30);p.advance(1501);p.c.renderLiveSpeed();
 assert.equal(p.fields.get('speed').textContent,'—');
});
