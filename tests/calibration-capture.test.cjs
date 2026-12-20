const {test}=require('node:test');
const assert=require('node:assert/strict');
const vm=require('node:vm'),fs=require('node:fs');
const html=fs.readFileSync('sensors/blackbox/web/capture.html','utf8');
const code=html.split('<script>')[1].split('</script>')[0].replace('CAPTURE_KEY','0102030405060708');
function frame(n,kind,payload){
    const buf=Buffer.alloc(16+payload.length);
    buf.write('BBC1');buf.writeUInt32LE(n,4);buf.writeUInt16LE(payload.length,12);buf[14]=kind;
    payload.copy(buf,16);return buf.buffer;
}
function run(){
    let saved=[],sends=[],socket,scheduled,release;
    const el={};
    const c={ArrayBuffer,TextDecoder,performance:{now:()=>123},location:{host:'test'},
        window:{addEventListener(){}},document:{getElementById:k=>el[k]??={}},
        indexedDB:{open:()=>({})},setInterval(){},clearInterval(){},clearTimeout(){},
        setTimeout(fn){scheduled=fn},
        WebSocket:class {
            constructor(url){assert.equal(url,'ws://test/api/capture');socket=this}
            send(v){sends.push([...v])}
            close(){this.closed=true}
        },
        store(info){saved.push(info);return new Promise(done=>release=done)}
    };
    vm.runInNewContext(code+';commit=store;library=()=>{};',c);
    return {c,saved,sends,el,get socket(){return socket},next:()=>scheduled(),release:()=>release()};
}
test('exclusive recorder has no background UI transport and stop drains after persistence',async()=>{
    assert.doesNotMatch(code,/fetch\(|requestAnimationFrame|\/api\/(telemetry|gps-log|diagnostics|live)/);
    const r=run();r.c.begin();r.socket.onopen();
    assert.deepEqual(r.sends,[[1,1,2,3,4,5,6,7,8]]);
    assert.equal(r.el.library.hidden,true);
    const meta=r.socket.onmessage({data:frame(0,1,Buffer.from('{}'))});
    r.release();await meta;r.next();
    const packet=Buffer.alloc(16);packet[0]=1;packet.writeInt16LE(2048,9);
    const block=frame(1,0,packet);
    const pending=r.socket.onmessage({data:block});
    r.c.begin();
    assert.equal(r.sends.length,2);
    r.release();await pending;r.next();
    assert.deepEqual(r.sends[2],[3]);
    assert.equal(r.saved[1].imu,1);
    const done=r.socket.onmessage({data:frame(2,2,Buffer.alloc(0))});
    r.release();await done;
    assert.equal(r.saved[2].done,true);
    assert.equal(r.el.back.hidden,false);assert.equal(r.socket.closed,true);
    assert.match(r.c.csvPage(block),/accel,0,9.80665,/);
});
test('malformed batches and out-of-order sequences cannot enter storage',()=>{
    const {c}=run();
    assert.throws(()=>c.inspect(frame(1,0,Buffer.from([6])),1),/Damaged/);
    assert.throws(()=>c.inspect(frame(1,0,Buffer.alloc(0)),2),/sequence/);
    const data=Buffer.concat([16,16,16,50,34,107,33,13,13,56].map((n,i)=>{
        const b=Buffer.alloc(n);b[0]=i+1;return b;
    }));
    const page=frame(1,2,data);
    assert.equal(c.inspect(page,1).gps,1);
    assert.equal(c.inspect(page,1).forecasts,1);
    assert.equal(c.csvPage(page).trim().split('\n').length,10);
});
test('busy response restores controls without publishing an empty run',async()=>{
    const r=run();r.c.begin();r.socket.onopen();
    await r.socket.onmessage({data:'busy'});
    assert.equal(r.saved.length,0);assert.equal(r.el.action.disabled,false);
    assert.match(r.el.notice.textContent,/busy/);
});
test('aborted disk write stops the transport and allows a fresh start',async()=>{
    const r=run();r.c.commit=async()=>{throw new Error('storage full')};
    r.c.begin();r.socket.onopen();
    await r.socket.onmessage({data:frame(0,1,Buffer.from('{}'))});
    assert.equal(r.socket.closed,true);
    assert.equal(r.el.library.hidden,false);
    assert.match(r.el.notice.textContent,/storage full/);
    assert.equal(r.sends.length,1);
});

function gps(seq,v,course,utc=seq*40000){
    const b=Buffer.alloc(50);b[0]=4;
    b.writeBigUInt64LE(BigInt(seq*40000),1);b.writeUInt32LE(seq,9);b.writeBigUInt64LE(BigInt(utc),13);
    b[25]=3;b.writeFloatLE(v,42);b.writeFloatLE(course,46);return b;
}
function imu(seq){
    const b=Buffer.alloc(34);b[0]=5;b[9]=1;b.writeBigUInt64LE(BigInt(seq*40000-10),1);return b;
}
test('coverage counts signed turns, ignores wrapped course jumps and splits GPS gaps',()=>{
    const {c}=run(),q=c.coverage();q.rate=25;
    for(let i=1;i<=40;i++)c.inspect(frame(i,0,gps(i,10+i*.05,(6.2+i*.01)%(2*Math.PI))),i,q);
    assert.ok(q.seconds.accel>1&&q.seconds.right>1);
    assert.equal(q.seconds.left,0);
    const moving=q.seconds.moving;
    c.inspect(frame(41,0,gps(48,15,0)),41,q);
    assert.equal(q.gaps,1);assert.equal(q.seconds.moving,moving);
    for(let i=49;i<=88;i++)c.inspect(frame(i,0,gps(i,15-(i-48)*.06,-i*.01)),i,q);
    assert.ok(q.seconds.left>1&&q.seconds.brake>1);
    const shadow=Buffer.alloc(56);shadow[0]=10;
    c.inspect(frame(90,0,shadow),90,q);
    shadow[23]=2;c.inspect(frame(91,0,shadow),91,q);
    shadow[23]=0;shadow.writeUInt16LE(200,21);c.inspect(frame(92,0,shadow),92,q);
    assert.equal(q.active,1);
});
test('Auto needs complete movement coverage and shadow evidence, manual stays open',()=>{
    const {c}=run(),state={auto:true,start:0,limitMs:600000,progress:123,q:c.coverage(),
        info:{rate:25,pages:5,active:3000,seconds:{moving:300,steady:46,accel:10,brake:11,left:5,right:6}}};
    assert.equal(c.autoReason(state),'Coverage target');
    state.info.active--;assert.equal(c.autoReason(state),'');
    state.info.active++;state.info.drops=1;assert.equal(c.autoReason(state),'');
    state.info.drops=0;state.info.seconds.left=4;assert.equal(c.autoReason(state),'');
    state.info.seconds.left=6;state.info.rate=5;assert.equal(c.autoReason(state),'');
    state.start=-600000;assert.equal(c.autoReason(state),'Time limit');
    state.auto=false;assert.equal(c.autoReason(state),'');
});
test('long stop requires prior movement and continuous IMU and GPS and can be overridden',()=>{
    const {c}=run(),q=c.coverage();q.rate=25;
    const state={auto:true,start:0,limitMs:600000,progress:123,q,info:{rate:25,pages:2,active:0,seconds:q.seconds}};
    function stopped(i){c.inspect(frame(i,0,Buffer.concat([imu(i),gps(i,0,0)])),i,q)}
    stopped(1);assert.equal(q.idle,0);
    q.seconds.moving=80;
    for(let i=2;i<3050;i++)stopped(i);
    assert.equal(c.autoReason(state),'Extended stop');
    state.extended=true;assert.equal(c.autoReason(state),'');
    state.extended=false;c.inspect(frame(3050,0,gps(3050,5,0)),3050,q);
    assert.equal(c.autoReason(state),'');
    q.idle=119.99;c.inspect(frame(3060,0,gps(3060,0,0)),3060,q);assert.equal(q.idle,0);
});
test('Auto requests stop after commit and navigates only after final page is durable',async()=>{
    const r=run();let now=0,url='',saved='';
    r.c.performance.now=()=>now;
    r.c.location.replace=u=>url=u;r.c.sessionStorage={setItem:(key,v)=>saved=v};
    r.el.duration={value:'600'};r.c.begin();r.socket.onopen();
    const metadata=r.socket.onmessage({data:frame(0,1,Buffer.from('{"boot_id":123,"gps":{"configured_rate_hz":25}}'))});
    r.release();await metadata;r.next();now=600001;
    const block=r.socket.onmessage({data:frame(1,0,gps(1,10,1))});
    assert.equal(r.sends.length,2);r.release();await block;assert.deepEqual(r.sends[2],[3]);
    const last=r.socket.onmessage({data:frame(2,2,Buffer.alloc(0))});
    assert.equal(url,'');r.release();await last;
    assert.equal(r.saved[2].boot,123);assert.equal(r.saved[2].done,true);
    assert.equal(url,'/');assert.equal(r.saved[2].reason,'Time limit');assert.match(saved,/No movement recorded/);
});
test('Auto never claims success or redirects after a failed terminal write',async()=>{
    const r=run();let url='';
    r.c.location.replace=u=>url=u;r.el.duration={value:'600'};r.c.begin();r.socket.onopen();
    const first=r.socket.onmessage({data:frame(0,1,Buffer.from('{}'))});r.release();await first;
    r.c.begin();r.c.commit=async()=>{throw Error('quota')};
    await r.socket.onmessage({data:frame(1,2,Buffer.alloc(0))});
    assert.equal(url,'');assert.equal(r.saved[0].done,false);assert.match(r.el.notice.textContent,/quota/);
});

test('local progress names only missing evidence and never promises activation',()=>{
    const {c}=run();
    const info={rate:25,active:3000,seconds:{moving:350,steady:61,accel:20,brake:22,left:0,right:10}};
    assert.equal(c.coverageText(info),'Still missing · left turns');
    info.seconds.left=5;
    assert.equal(c.coverageText(info),'Coverage target met');
    info.drops=1;
    assert.equal(c.coverageText(info),'Recording has gaps');
    info.drops=0;info.seconds.moving=0;
    assert.equal(c.coverageText(info),'Waiting for movement');
});

function evidence(bad=false){
    const rows=new Float64Array(3200*8);
    for(let i=0;i<3200;i++)rows.set([10,10.05,bad?10.2:10.01,9.90,10.04,10.03,10.03,2<<(i%8)],i*8);
    return rows;
}
test('bounded fit, fresh boot evidence and pooled tails',async()=>{
    const {c}=run(),a=evidence(),b=evidence(true);
    assert.equal(c.fitWeight(a),91);
    assert.equal(c.fitWeight(b),75);
    assert.equal(c.evaluateSpeed([a,a],91,0).scores[0].n,6400);
    assert.equal(c.evaluateSpeed([a,a],91,0).reason,'');
    assert.match(c.evaluateSpeed([a,b],91,0).reason,/gain/);
    const state={q:{speed:{profile:{fit:1,first:2,pending:91},rows:a,n:3200}},
        info:{boot:2,seconds:{moving:301,accel:15,brake:15,left:9,right:9,steady:50}}};
    assert.match(await c.assess(state),/new device boot/);
    c.analyze=async({sets,weight,active})=>c.evaluateSpeed(sets,weight,active);
    state.info.boot=3;c.previousEvidence=async()=>null;
    assert.match(await c.assess(state),/Missing first/);
    state.info.lost=1;assert.match(await c.assess(state),/Insufficient/);
});
test('score only a matched forecast before correction within 80 ms',()=>{
    const {c}=run(),q=c.coverage();
    q.speed={n:0,rows:new Float64Array(8)};
    const g=gps(1,10,1),e=Buffer.alloc(107),p=Buffer.alloc(56);
    e[0]=6;e.writeUInt32LE(1,9);e.writeFloatLE(3,13);e.writeFloatLE(4,17);
    p[0]=10;p.writeUInt32LE(1,9);p.writeUInt32LE(80001,17);
    c.inspect(frame(1,0,Buffer.concat([g,e,p])),1,q);assert.equal(q.speed.n,0);
    p.writeUInt32LE(40000,17);p.writeFloatLE(9.99,24);
    c.inspect(frame(2,0,p),2,q);assert.equal(q.speed.n,1);
    assert.equal(q.speed.rows[0],10);assert.equal(q.speed.rows[1],5);
    assert.ok(Math.abs(q.speed.rows[2]-9.99)<.001);
});

test('analysis worker runs isolated from the device and handles incomplete files',async()=>{
    const {c}=run();
    let src;
    c.Blob=class{constructor(parts){src=parts[0]}};
    c.URL={createObjectURL(){return 'local'},revokeObjectURL(){}};
    c.Worker=class{
        terminate(){}
        postMessage(data){
            assert.doesNotMatch(src,/0102030405060708|WebSocket/);
            const ctx={postMessage:data=>this.onmessage({data})};
            vm.runInNewContext(src,ctx);
            ctx.onmessage({data});
        }
    };
    const result=await c.analyze({sets:[evidence(),evidence()],weight:91,active:0});
    assert.equal(result.reason,'');assert.equal(result.scores[0].n,6400);
    await assert.rejects(c.analyze({file:{size:0}}));
    assert.deepEqual([...c.command(91,257)],[91,1,2,3,4,5,6,7,8,1,1,0,0]);
});

test('Auto posts the fit only after saving the terminal frame and checking scores',async()=>{
    const r=run(),{c}=r;let url='',notice='';
    c.location.replace=u=>url=u;c.sessionStorage={setItem:(k,v)=>notice=v};
    c.analyze=async({sets,weight,active})=>c.evaluateSpeed(sets,weight,active);
    c.fake={transaction(){
        const tx={objectStore(){return {put(){}}}};
        queueMicrotask(()=>tx.oncomplete());return tx;
    }};
    vm.runInContext('db=fake',c);
    r.el.duration={value:'600'};c.begin();r.socket.onopen();
    assert.equal(r.sends[0][0],7);
    const meta={version:1,build:{target:'esp32c3'},boot_id:101,imu:{model:'WT901'},
        gps:{configured_rate_hz:25,configured_model:'NEO-M9N',configuration_verified:true},
        speed23:{active:0,pending:0,first:0,fit:0,generation:3}};
    const first=r.socket.onmessage({data:frame(0,1,Buffer.from(JSON.stringify(meta)))});
    r.release();await first;
    const q=vm.runInContext('current.q',c);
    q.speed.rows.set(evidence());q.speed.n=q.active=3200;
    Object.assign(q.seconds,{moving:301,accel:15,brake:15,left:9,right:9,steady:50});
    c.begin();
    const end=r.socket.onmessage({data:frame(1,2,Buffer.alloc(0))});
    assert.equal(r.sends.at(-1)[0],3);r.release();await end;
    assert.deepEqual(r.sends.at(-1),[91,1,2,3,4,5,6,7,8,3,0,0,0]);
    assert.equal(url,'');await r.socket.onmessage({data:'queued'});
    assert.equal(url,'/');assert.match(notice,/queued/);
});

test('15 minute default permits late evidence and stops early with coverage',()=>{
    const {c,el}=run();
    assert.match(html,/<select id="duration">\s*<option value="900">/);
    el.duration={value:'900'};c.begin();
    const state=vm.runInContext('current',c);
    assert.equal(state.limitMs,900000);
    state.info={pages:2,rate:25,active:19000,seconds:{moving:650,accel:15,brake:15,left:.2,right:8,steady:60}};
    state.start=-780000;assert.equal(c.autoReason(state),'');
    state.info.seconds.left=6;assert.equal(c.autoReason(state),'Coverage target');
    state.info.seconds.left=.2;state.start=-900000;assert.equal(c.autoReason(state),'Time limit');
    const rows=new Float64Array(22500*8);
    for(let i=0;i<22500;i++)rows.set([10,10.05,10.01,9.9,10.04,10.03,10.03,2<<(i%8)],i*8);
    assert.equal(c.evaluateSpeed([rows],91,0).reason,'');
});
