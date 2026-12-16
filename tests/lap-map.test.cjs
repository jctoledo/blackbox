const {test}=require('node:test');
const assert=require('node:assert/strict');
const vm=require('node:vm');
const {context,database}=require('./helpers/large-backup.cjs');
const html=require('node:fs').readFileSync('sensors/blackbox/web/dashboard.html','utf8');
function slice(start,end){const from=html.indexOf(start);return html.slice(from,html.indexOf(end,from))}
const origin={lat:37,lon:-122};

function fixture(){
    const c=context();
    vm.runInContext(slice('function validGpsCoordinates(', '// Track Manager IndexedDB')+
        slice('function referencePosition(', 'function validSpatialReference(')+
        slice('async function updateTrackBestLap(', '// Start line indicator'),c);
    c.Capture=vm.runInContext('MapLapCapture',c);
    return c;
}

function circle(radius,angle){
    return {x:radius*Math.sin(angle),y:100-radius*Math.cos(angle),course:Math.PI/2-angle};
}
function circuit(){
    const centerline=Array.from({length:125},(_,i)=>circle(100,2*Math.PI*i/125));
    return {id:'c',name:'Circuit',type:'loop',gpsOrigin:origin,centerline,startLine:{p1:[-12,0],p2:[12,0],direction:0},lapCount:0};
}
function capture(c,id,radius=102,change=()=>{}){
    const lap=new c.Capture(),dt=100;
    for(let i=0;i<400;i++){
        const angle=i*2*Math.PI/400,p=circle(typeof radius==='function'?radius(i):radius,angle);
        const e={seq:1000*id+i,host_us:(id*40000+i*dt)*1000,active:true,accepted:true,speed_mps:16,
            lat:origin.lat+p.y/111320,lon:origin.lon+p.x/(111320*Math.cos(origin.lat*Math.PI/180)),course_rad:p.course};
        const timing={gps_age_ms:0,gps_valid:true,gps_boot_id:12,gps_event:e};
        change(timing,i);
        lap.add(timing,i*dt,origin);
    }
    return lap.finish(40000);
}

test('independent clean laps refine an existing circuit at session end and reduce held-out error',async()=>{
    const c=fixture(),db=c.trackDb=await database(true),track=c.activeTrack=circuit();
    let id=0;c.genUUID=()=>String(++id);c.currentSessionStart=0;c.currentSessionId='first';
    await c.addBackupStores(db,{tracks:[track],reference_laps:[{id:'pace',trackId:'c',lapTimeMs:39000}]});
    async function saved(){return (await c.readBackupStores(db,['tracks'])).tracks[0]}
    const original=structuredClone(track.centerline);
    await c.updateTrackBestLap(40000,capture(c,1,101.8));
    await c.updateTrackBestLap(41000,capture(c,2,102.2));
    await c.finishLapMap(track);
    assert.deepEqual((await saved()).centerline,original);
    c.currentSessionId='second';
    const third=capture(c,3,102);
    await Promise.all([c.updateTrackBestLap(42000,third),c.updateTrackBestLap(42000,third)]);
    assert.deepEqual((await saved()).centerline,original);
    await c.finishLapMap(track);
    const refined=await saved(),heldOut=circle(102.1,2*Math.PI*60/125);
    const error=p=>Math.hypot(p.x-heldOut.x,p.y-heldOut.y);
    assert.ok(error(original[60])>2);
    assert.ok(error(refined.centerline[60])<.2);
    assert.equal(refined.mapPasses.length,3);
    assert.equal(refined.mapPending,false);
    assert.deepEqual(refined.startLine,track.startLine);
    assert.equal(refined.bestLapMs,40000);
    assert.equal(refined.lapCount,4);
    const rows=await c.readBackupStores(db,['reference_laps','lap_history']);
    assert.equal(rows.reference_laps[0].lapTimeMs,39000);
    assert.equal(rows.lap_history.filter(l=>l.mapTrace).length,3);
    assert.deepEqual(rows.lap_history.map(l=>l.sessionId),['first','first','second','second']);
    // Re-running on identical evidence cannot walk the centerline away from the capture.
    assert.deepEqual(structuredClone(c.refineLapMap(refined).centerline),refined.centerline);
    db.close();
});

test('reception failures, boot changes and stale samples disqualify a pass',()=>{
    const c=fixture();
    for(const mutate of [t=>t.gps_valid=false,t=>t.gps_event.accepted=false,t=>t.gps_age_ms=251,
        t=>t.gps_boot_id++,t=>t.gps_event.host_us+=1500000,t=>t.gps_event.lat+=.001]){
        assert.equal(capture(c,1,102,(t,i)=>{if(i===150)mutate(t)}),null);
    }
});

test('wrong direction, pit detours, shortcuts and same-direction overlapping layouts cannot vote',()=>{
    const c=fixture(),track=circuit();
    const reverse=capture(c,1,102,(t)=>{t.gps_event.course_rad+=Math.PI});
    assert.equal(c.lapMapOffsets(track,reverse),null);
    for(const delta of [-20,20]){
        const detour=capture(c,1,i=>100+delta*Math.max(0,1-Math.abs(i-160)/40));
        assert.ok(detour);
        assert.equal(c.lapMapOffsets(track,detour),null);
    }
    const overlapping={...track,centerline:[...track.centerline,...track.centerline]};
    assert.equal(c.lapMapOffsets(overlapping,capture(c,1)),null);
});

test('sparse and disagreeing sections retain their last saved geometry',()=>{
    const c=fixture(),track=circuit();
    track.mapPasses=[1,2,3].map(id=>({offsets:c.lapMapOffsets(track,capture(c,id))}));
    track.mapPasses[0].offsets[40]=null;
    track.mapPasses[2].offsets[60]=40;
    const refined=c.refineLapMap(track);
    assert.equal(refined.centerline[40],track.centerline[40]);
    assert.equal(refined.centerline[60],track.centerline[60]);
    assert.notEqual(refined.centerline[80],track.centerline[80]);
    assert.equal(refined.centerline[0],track.centerline[0]);
});
