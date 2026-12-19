const {test}=require('node:test');
const assert=require('node:assert/strict');
const vm=require('node:vm');
const html=require('node:fs').readFileSync('sensors/blackbox/web/dashboard.html','utf8');
function start(demo=false){
    let now=0;
    const s={sent:[],accepted:[],errors:0,polls:0};
    const c={location:{host:'device',protocol:'http:'},document:{getElementById:()=>demo},
        performance:{now:()=>now},perfMonitor:{error(){s.errors++}},
        WebSocket:class {
            constructor(url){assert.equal(url,'ws://device/api/live');s.ws=this;this.readyState=1}
            send(data){assert.deepEqual([...data],[1]);s.sent.push(now)}
            close(){this.onclose()}
        },
        poll(){s.polls++},acceptTelemetry(j,socket){assert.equal(socket,true);s.accepted.push(j.seq)},
        setInterval(fn,period){assert.equal(period,40);s.tick=t=>{now=t;fn()};return 1},
        clearInterval(id){assert.equal(id,1)}
    };
    s.reply=(t,seq)=>{now=t;s.ws.onmessage({data:JSON.stringify({seq})})};
    vm.runInNewContext(html.slice(html.indexOf('function startLiveTransport()'),html.indexOf('// Diagnostics polling'))+'startLiveTransport()',c);
    return s;
}
test('three live requests can overlap, slow replies expire and no queue grows',()=>{
    const s=start();
    [40,80,120,160,200].forEach(s.tick);
    assert.deepEqual(s.sent,[40,80,120]);
    s.reply(341,1);s.reply(342,2);
    assert.deepEqual(s.accepted,[2]);assert.equal(s.errors,1);
    s.ws.bufferedAmount=1;s.tick(360);assert.equal(s.sent.length,3);
    s.ws.bufferedAmount=0;s.tick(400);assert.equal(s.sent.length,4);
    s.tick(1620);s.ws.onerror();s.reply(1621,3);
    assert.equal(s.polls,1);assert.deepEqual(s.accepted,[2]);
});
test('demo uses HTTP and a failed handshake or slow stream falls back once',()=>{
    assert.equal(start(true).polls,1);
    const s=start();s.ws.readyState=0;s.tick(1500);assert.equal(s.polls,1);
    const slow=start();[40,80,120].forEach(slow.tick);
    [400,440,480].forEach(slow.reply);
    assert.equal(slow.polls,1);assert.equal(slow.accepted.length,0);
});
test('synthetic 160 ms FIFO delay still permits ten unique replies per second',()=>{
    const s=start();
    for(let t=40;t<=10040;t+=40){
        if(s.sent.includes(t-160))s.reply(t,t-160);
        s.tick(t);
    }
    assert.ok(new Set(s.accepted).size>=100);
    assert.equal(s.polls,0);
});
