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
