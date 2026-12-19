const {test}=require('node:test');
const assert=require('node:assert/strict');
const vm=require('node:vm');
const html=require('node:fs').readFileSync('sensors/blackbox/web/dashboard.html','utf8');
function section(start,end){
    const i=html.indexOf(start),j=html.indexOf(end,i);
    assert.ok(i>=0&&j>i);
    return html.slice(i,j);
}
const core=section('// Performance monitor core.', '// End performance monitor core.');
function fixture(size){
    const c={};vm.createContext(c);vm.runInContext(core,c);
    const m=c.newPerformanceMonitor(size);
    m.select('off','dashboard',0);
    return m;
}
function sample(n,boot=7){
    return {gps_boot_id:boot,perf:[n*200,n*25,n*80,n*140,90000-n,n*2,n*150],
        heap_min:65432,reset_reason:3,lat:123.456,lon:-111.222,gps_event:{course_rad:4.2}};
}
test('counter deltas use device time and receipt gaps include stalls and failed polls',()=>{
    const m=fixture();
    m.accept(0,1,0,sample(0));
    m.accept(10,1,0,sample(0)); // repeated telemetry
    m.error();
    m.accept(300,31,1000,sample(1));
    m.accept(1000,61,2000,sample(2));
    const r=m.report('off','dashboard',1100);
    assert.equal(r.samples_total,3);assert.equal(r.intervals,2);assert.equal(r.ui_hz,2);
    assert.equal(r.median_ms,500);assert.equal(r.p95_ms,700);assert.equal(r.worst_ms,700);
    assert.equal(r.stalls_over_300ms,1);assert.equal(r.request_errors_total,1);
    assert.equal(r.published_hz,30);assert.equal(r.imu_hz,200);assert.equal(r.trial_packets_hz,150);assert.equal(r.gps_hz,25);
    assert.equal(r.loop_hz,80);assert.equal(r.ekf_hz,140);assert.equal(r.rx_lost,4);
    assert.equal(r.min_free_bytes,89998);assert.equal(r.latest_boot_min_bytes,65432);
    assert.equal(r.current_silence_ms,100);
});
test('mode changes, diagnostics view and background time cannot bridge intervals',()=>{
    const m=fixture();
    m.accept(10,1,10,sample(0));m.select('ordinary','dashboard',20);
    m.accept(100,2,100,sample(1));m.select(null,'dashboard',120);
    m.accept(150,3,150,sample(2));m.select('ordinary','dashboard',10000);
    m.accept(10010,4,10010,sample(3));m.accept(10050,5,10050,sample(4));
    m.select('ordinary','diagnostics',10060);m.accept(10100,6,10100,sample(5));
    m.select('ekf','dashboard',10200);m.accept(10300,7,10300,sample(6));
    assert.equal(m.report('off','dashboard',10500).intervals,0);
    assert.equal(m.report('ordinary','dashboard',10500).worst_ms,40);
    assert.equal(m.report('ordinary','diagnostics',10500).samples_total,1);
    assert.equal(m.report('ekf','dashboard',10500).intervals,0);
    assert.equal(m.report('ekf','dashboard',13000).longest_silence_ms,2700);
});
test('device wrap, reboot and missing counters cannot produce fabricated rates',()=>{
    const m=fixture();
    m.accept(0,0xffffffff,0xfffffff0,{...sample(0),perf:[0xfffffffe,0,0,0,40000,0,0]});
    m.accept(32,0,16,{...sample(0),perf:[2,0,0,0,41000,0,0]});
    m.accept(5000,1,30,sample(0,8));
    m.accept(5100,2,130,{gps_boot_id:8});
    const r=m.report('off','dashboard',5200);
    assert.equal(r.imu_hz,125);assert.equal(r.boot_changes_total,1);
    assert.equal(r.device_intervals,1);assert.equal(r.device_breaks_total,1);
    assert.equal(r.worst_ms,100);assert.equal(r.longest_silence_ms,4968);
    assert.equal(r.missing_counters_total,1);
    m.clear(5200);
    const clean=m.report('off','dashboard',5200);
    assert.equal(clean.samples_total,0);assert.equal(clean.imu_hz,null);assert.equal(clean.rx_lost,null);
});
test('rolling export is bounded and includes only fixed performance fields',()=>{
    const m=fixture(2);
    [0,800,840,890].forEach((t,i)=>m.accept(t,i,t,sample(i)));
    const r=m.report('off','dashboard',890);
    assert.equal(r.worst_ms,50);assert.equal(r.rx_lost,4);assert.equal(r.rx_lost_total,6);
    assert.equal(r.longest_silence_ms,800);
    const csv=m.csv(890),lines=csv.trimEnd().split('\n');
    assert.equal(lines.length,7);
    for(const row of lines.slice(1))assert.equal(row.split(',').length,lines[0].split(',').length);
    assert.doesNotMatch(csv,/123\.456|-111\.222|course_rad|gps_event|gps_boot_id|gps_lat|gps_lon/);
    assert.match(csv,/ordinary,dashboard/);assert.match(csv,/ekf,dashboard/);
});
test('performance export uses no extra requests and classifies actual GPS logging mode',()=>{
    const el={},c={rec:false,recordingContext:null,activeTrack:null,performance:{now:()=>100},
        document:{hidden:false,addEventListener(){},createElement:()=>({click(){c.clicked=this.download},remove(){}}),body:{appendChild(){}}},
        $:id=>el[id]??={classList:{contains:()=>false}},setInterval(){},setTimeout(){},
        Blob,URL:{createObjectURL:b=>{c.blob=b;return 'blob:local'}}};
    vm.createContext(c);vm.runInContext(section('// Performance monitor core.', '// End performance monitor wiring.'),c);
    assert.equal(c.performanceMode(false,true,{}),'off');
    assert.equal(c.performanceMode(true,false,null),'ordinary');
    assert.equal(c.performanceMode(true,true,null),'ekf');
    assert.equal(c.performanceMode(true,false,{}),'ekf');
    el['performance-export'].onclick();
    assert.match(c.clicked,/^blackbox_performance_.*\.csv$/);assert.ok(c.blob.size>0);
});

test('accepted polling samples yield one report for all three modes without a recording export',async()=>{
    let now=0,packet=0,requests=0,exported;
    const nodes={};
    const c={rec:false,recordingContext:null,activeTrack:null,performance:{now:()=>now},
        document:{hidden:false,addEventListener(){},body:{appendChild(){},classList:{remove(){}}},
          createElement:()=>({click(){},remove(){}})},
        $:id=>nodes[id]??={classList:{contains:()=>false,add(){}}},
        Blob,URL:{createObjectURL:b=>{exported=b;return 'blob:local'}},
        Uint8Array,DataView,atob,console,lastSeq:0,process(){},setInterval(){},setTimeout(){},
        requestDevice:async url=>{
            requests++;assert.equal(url,'/api/telemetry');
            const bytes=Buffer.alloc(82);bytes.writeUInt32LE(now,3);
            return {ok:true,json:async()=>({seq:++packet,data:bytes.toString('base64'),timing:sample(packet)})};
        }};
    vm.createContext(c);
    vm.runInContext(section('// Performance monitor core.', '// End performance monitor wiring.')+
        section('// Receipt freshness watchdog.', '// End receipt freshness watchdog.')+
        section('async function poll(){','// Diagnostics polling'),c);
    for(const [mode,gap] of [['off',40],['ordinary',605],['ekf',1060]]){
        c.rec=mode!=='off';c.recordingContext={diagnostics:mode==='ekf'};
        for(let i=0;i<4;i++){now+=gap;await c.poll()}
    }
    nodes['performance-export'].onclick();
    assert.equal(requests,12);
    const [header,...lines]=(await exported.text()).trimEnd().split('\n').map(r=>r.split(','));
    assert.deepEqual(lines.slice(0,3).map(r=>r[header.indexOf('median_ms')]),['40','605','1060']);
    assert.deepEqual(lines.slice(0,3).map(r=>r[header.indexOf('stalls_over_300ms')]),['0','3','3']);
});
