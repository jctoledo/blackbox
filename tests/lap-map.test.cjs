const {test}=require('node:test');
const assert=require('node:assert/strict');
const vm=require('node:vm');
const {context,database}=require('./helpers/large-backup.cjs');
const html=require('node:fs').readFileSync('sensors/blackbox/web/dashboard.html','utf8');
function slice(start,end){const from=html.indexOf(start);return html.slice(from,html.indexOf(end,from))}
const origin={lat:37,lon:-122};

function fixture(){
    const c=context();
    vm.runInContext(slice('function estimateObjectSize(', 'async function getTrackDataStats(')+
        slice('function validGpsCoordinates(', '// Track Manager IndexedDB')+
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
        lap.add(timing,i*dt,origin,timing.sigma??2);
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
    // The normal end-of-recording action applies the pending update.
    Object.assign(c,{recordingContext:null,recordingBusy:false,sessionId:null,rec:true,db:null,
        updateRecUI(){},checkpointDrive(){},collectGpsLog:async()=>{},saveChunk:async()=>{}});
    vm.runInContext(slice('async function stopRecording()', '// GPS evidence rows'),c);
    await c.stopRecording();
    const refined=await saved(),heldOut=circle(102.1,2*Math.PI*60/125);
    const error=p=>Math.hypot(p.x-heldOut.x,p.y-heldOut.y);
    assert.ok(error(original[60])>2);
    assert.ok(error(refined.centerline[60])<.2);
    // Score a fourth driving line around the full circuit, including the seam.
    const residuals=line=>line.map((p,i)=>{
        const truth=circle(102.1,2*Math.PI*i/125);return Math.hypot(p.x-truth.x,p.y-truth.y);
    }).sort((a,b)=>a-b);
    assert.ok(residuals(refined.centerline)[62]<.2);
    assert.ok(residuals(refined.centerline)[62]<residuals(original)[62]);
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

test('bad fixes leave a gap while other sections of the same lap can vote',()=>{
    const c=fixture(),track=circuit();
    for(const mutate of [t=>t.gps_valid=false,t=>t.gps_event.accepted=false,t=>t.gps_age_ms=251,
        t=>t.sigma=8,t=>t.gps_event.lat+=.001]){
        const trace=capture(c,1,102,(t,i)=>{if(i===160)mutate(t)});
        const offsets=c.lapMapOffsets(track,trace);
        assert.equal(offsets[50],null);
        assert.ok(Number.isFinite(offsets[25])&&Number.isFinite(offsets[80]));
    }
    assert.equal(capture(c,1,102,(t,i)=>{if(i===150)t.gps_boot_id++}),null);
    assert.equal(capture(c,1,102,t=>t.sigma=8),null);
});

test('wrong direction and overlapping layouts cannot vote; pit and shortcut sections are excluded',()=>{
    const c=fixture(),track=circuit();
    const reverse=capture(c,1,102,t=>{t.gps_event.course_rad+=Math.PI});
    assert.equal(c.lapMapOffsets(track,reverse),null);
    for(const delta of [-20,20]){
        const detour=capture(c,1,i=>100+delta*Math.max(0,1-Math.abs(i-160)/40));
        const offsets=c.lapMapOffsets(track,detour);
        assert.equal(offsets[50],null);
        assert.ok(Number.isFinite(offsets[25])&&Number.isFinite(offsets[80]));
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

test('v3 history supports bounded display, full export and firmware rollback',async()=>{
    const c=fixture(),name='lap-map-upgrade';
    const old=await new Promise((resolve,reject)=>{
        const r=c.indexedDB.open(name,3);
        r.onerror=()=>reject(r.error);r.onsuccess=()=>resolve(r.result);
        r.onupgradeneeded=()=>{
            const db=r.result;db.createObjectStore('tracks',{keyPath:'id'});
            db.createObjectStore('reference_laps',{keyPath:'id'});
            const h=db.createObjectStore('lap_history',{keyPath:'id'});h.createIndex('trackId','trackId');h.createIndex('timestamp','timestamp');
        };
    });
    const legacy={id:'old',trackId:'c',sessionId:'first',sessionStart:1,timestamp:2,lapNumber:1,lapTimeMs:40000};
    await c.addBackupStores(old,{tracks:[circuit()],lap_history:[legacy]});old.close();
    c.TRACK_DB=name;c.TRACK_DB_VER=Number(html.match(/TRACK_DB_VER=(\d+)/)[1]);
    vm.runInContext(slice('function openTrackDB()', '// Reference lap CRUD')+
        slice('async function getLapHistory(', 'async function clearLapHistory('),c);
    const db=await c.openTrackDB();
    const recent={...legacy,id:'new',timestamp:3,lapNumber:2,mapTrace:capture(c,1)};
    await c.addBackupStores(db,{lap_history:[recent]});
    const panel=await c.getLapHistory('c',1);
    assert.equal(panel.totalLaps,2);assert.equal(panel.sessions[0].laps[0].id,'new');
    assert.equal(panel.sessions[0].laps[0].mapTrace,undefined);
    const exported=await c.getLapHistory('c',Infinity);
    assert.deepEqual(exported.sessions[0].laps[0],legacy);
    assert.ok(exported.sessions[0].laps[1].mapTrace.points.length>100);
    db.close();
    const rollback=await new Promise((resolve,reject)=>{
        const r=c.indexedDB.open(name,3);r.onsuccess=()=>resolve(r.result);r.onerror=()=>reject(r.error);
    });
    assert.equal((await c.readBackupStores(rollback,['tracks'])).tracks[0].id,'c');
    rollback.close();
});

test('restore rejects duplicated pass identities and unbounded offsets',()=>{
    const c=fixture(),track=circuit(),trace=capture(c,1);
    const pass={boot:trace.boot,first:trace.first,last:trace.last,offsets:c.lapMapOffsets(track,trace)};
    track.mapPasses=[pass];track.mapPending=true;
    const data={tracks:[track],history:[],references:[],sessions:[],chunks:[]};
    const validate=()=>c.validateBackup({format:'blackbox-backup',version:1,data,checksum:c.backupChecksum(data)});
    validate();track.mapPasses.push(pass);
    assert.throws(validate,/overlapping map observations/);
    track.mapPasses.pop();pass.offsets[20]=1000;
    assert.throws(validate,/invalid map observations/);
});

test('quota failure on the optional trace retries only the captured lap time',async()=>{
    const c=fixture(),db=await database(true),track=c.activeTrack=circuit();
    await c.addBackupStores(db,{tracks:[track]});
    c.currentSessionId='original';c.currentSessionStart=1;c.genUUID=()=>'result';
    const notices=[];c.notifyUser=msg=>notices.push(msg);
    c.trackDb={transaction(...args){
        const tx=db.transaction(...args),store=tx.objectStore.bind(tx);
        tx.objectStore=name=>{
            const result=store(name);
            if(name==='lap_history'){
                const add=result.add.bind(result);
                result.add=lap=>{
                    if(!lap.mapTrace)return add(lap);
                    tx.abort();
                    Object.defineProperty(tx,'error',{value:new DOMException('full','QuotaExceededError')});
                    c.activeTrack=null;c.currentSessionId=null;
                };
            }
            return result;
        };
        return tx;
    }};
    await c.updateTrackBestLap(40000,capture(c,1));
    const rows=await c.readBackupStores(db,['tracks','lap_history']);
    assert.equal(rows.tracks[0].lapCount,1);assert.equal(rows.tracks[0].mapPending,undefined);
    assert.equal(rows.lap_history[0].sessionId,'original');assert.equal(rows.lap_history[0].mapTrace,undefined);
    assert.equal(notices.length,1);db.close();
});

test('timed EKF motion changes the curve without adding votes or bridging losses',()=>{
    const c=fixture();
    const trace=capture(c,1,102,(t,i)=>{
        const course=t.gps_event.course_rad;
        t.map_motion=i===0?[0,1]:[Math.sin(course),Math.cos(course)];
        t.gps_event.rx_dropped=i<160?0:1;
    });
    assert.equal(trace.points[0].ekfCourse,undefined);
    assert.ok(Number.isFinite(trace.points[1].ekfCourse));
    assert.equal(c.lapMapOffsets(circuit(),trace)[50],null);
    const a={x:0,y:0,t:0,speed:20,course:Math.PI/2+.1,ekfCourse:Math.PI/2+.2};
    const b={x:10,y:0,t:500,speed:20,course:Math.PI/2-.1,ekfCourse:Math.PI/2-.2};
    const blend=c.mapBend(a,b,.5);
    assert.ok(blend<-.36&&blend>-.38);
    assert.ok(c.mapBend(a,{...b,ekfCourse:0},.5)>blend);
    for(const f of [0,1])assert.equal(Math.abs(c.mapBend(a,b,f)),0);
    for(const change of [{gap:true},{t:751},{speed:1},{course:a.course}]){
        assert.equal(c.mapBend(a,{...b,...change},.5),0);
    }
});

test('three curved passes improve a separate concentric line on loops and stages',()=>{
    const c=fixture();
    for(const type of ['loop','point_to_point']){
        const track={...circuit(),type};
        if(type==='point_to_point')track.centerline=track.centerline.slice(0,63);
        const passes=[1,2,3].map(boot=>{
            const points=Array.from({length:type==='loop'?51:26},(_,i)=>{
                const p=circle(102,2*Math.PI*i/50);
                return {...p,t:600*i,speed:21,ekfCourse:p.course};
            });
            const rawOffsets=[],offsets=c.lapMapOffsets(track,{points},rawOffsets);
            return {boot,offsets,rawOffsets};
        });
        const line=mapPasses=>c.refineLapMap({...track,mapPasses}).centerline;
        const chord=line(passes.map(p=>({offsets:p.rawOffsets}))),motion=line(passes);
        const errors=points=>points.map((p,i)=>{
            const truth=circle(102,2*Math.PI*i/125);
            return Math.hypot(p.x-truth.x,p.y-truth.y);
        }).slice(1,-1).sort((a,b)=>a-b);
        const before=errors(chord),after=errors(motion);
        for(const q of [.5,.95]){
            const i=Math.floor(q*before.length);
            assert.ok(after[i]<before[i],type+' '+q+' '+before[i]+' -> '+after[i]);
        }
        assert.deepEqual(motion[0],track.centerline[0]);
        assert.deepEqual(motion.at(-1),track.centerline.at(-1));
        passes[0].rawOffsets[12]=10;
        assert.deepEqual(line(passes)[12],track.centerline[12]);
    }
});

test('velocity study pins endpoints and rejects incomplete or interrupted histories',()=>{
    const c=fixture(),word=angle=>((100<<25)|(2000<<12)|Math.round(angle*650))>>>0;
    const a={seq:1,x:0,y:0,t:0},b={seq:3,x:4,y:0,t:200,speed:20,course:Math.PI/2-.1,
        rates:[word(Math.PI/2),word(Math.PI/2+.1)]};
    assert.ok(Math.abs(c.rateBend(a,b,.5)+.1)<.002);
    for(const f of [0,1])assert.ok(Math.abs(c.rateBend(a,b,f))<1e-8);
    for(const patch of [{gap:true},{rates:[1]},{rates:[0,0]},{t:800}]){
        assert.equal(c.rateBend(a,{...b,...patch},.5),null);
    }
});
