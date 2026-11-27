'use strict';
const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('fs');
const os = require('os');
const path = require('path');
const vm = require('vm');
const { fork } = require('child_process');
const { once } = require('events');
const WebSocket = require('ws');
const { ParkingRecorder } = require('../parking_recorder');

function tempDirectory(t, cleanup = true) {
    const root = fs.mkdtempSync(path.join(os.tmpdir(), 'car-parking-test-'));
    if (cleanup) t.after(() => {
        assert.ok(path.resolve(root).startsWith(path.resolve(os.tmpdir()) + path.sep));
        fs.rmSync(root, { recursive: true, force: true });
    });
    return root;
}
test('event snapshots: capture timestamp throttles at exactly 500ms, preserves IDs and bytes', async t => {
    const root = tempDirectory(t); const saved = [];
    const recorder = new ParkingRecorder(root, x => saved.push(x));
    const jpeg = Buffer.from([255,216,1,2,3,255,217]);
    for (const [time,id] of [[1000,1],[1000,1],[1200,2],[1499,3],[1500,4],[1400,5],[2000,6]]) {
        recorder.event({ event:'ring_candidate', frame_id:String(id), capture_ms:String(time) });
        recorder.image({ evidence:'1', frame_id:String(id), capture_ms:String(time), event:'ring_candidate' }, jpeg);
    }
    await recorder.flush();
    assert.equal(saved.filter(x => x.type === 'parking_snapshot').length,3);
    const records = fs.readFileSync(recorder.logFile,'utf8').trim().split('\n').map(JSON.parse);
    assert.equal(records.filter(x => x.kind === 'event').length,7);
    const shots = records.filter(x => x.kind === 'snapshot');
    assert.deepEqual(shots.map(x => x.frame_id),['1','4','6']);
    for (const item of shots) assert.deepEqual(fs.readFileSync(path.join(root,item.image)),jpeg);
    const another = new ParkingRecorder(root); assert.notEqual(another.session,recorder.session);
    assert.equal(recorder.image({evidence:'1',frame_id:'../bad',capture_ms:'2500'},jpeg),false);
});

test('browser script parses; controls wait for actual vehicle state', () => {
    const html = fs.readFileSync(path.join(__dirname,'../web.html'),'utf8');
    for (const match of html.matchAll(/<script[^>]*>([\s\S]*?)<\/script>/g)) new vm.Script(match[1]);
    for (const command of ['PARKING,1','PARKING,0','PARKING_STATUS','PARKING_RESET']) assert.ok(html.includes(command));
    assert.ok(html.includes("data.type === 'parking_status'"));
});

test('motor feedback panel uses vehicle targets, signed feedback and disconnect state', () => {
    const html = fs.readFileSync(path.join(__dirname,'../web.html'),'utf8');
    const elements = new Map();
    function element(id) {
        if (!elements.has(id)) elements.set(id, { textContent:'', style:{},
            addEventListener(){}, appendChild(){}, childElementCount:0 });
        return elements.get(id);
    }
    let socket;
    class FakeSocket {
        constructor() { socket=this; }
        send() {}
    }
    const context = vm.createContext({ document:{getElementById:element,createElement:element},
        WebSocket:FakeSocket, location:{hostname:'localhost'}, window:{},
        setInterval(){return 1;},clearInterval(){},setTimeout(){},Date });
    for (const match of html.matchAll(/<script[^>]*>([\s\S]*?)<\/script>/g))
        new vm.Script(match[1]).runInContext(context);
    socket.onmessage({data:JSON.stringify({type:'vehicle_message',message:
        'MOTOR_STATUS;closed_loop=1;road=STOP;base_speed=20;left_target=0;right_target=0;left_speed=15;right_speed=-3;pwm_l=0;pwm_r=0;kp=20;ki=10;kd=0;fault=encoder_reverse_right'})});
    assert.equal(element('motorTargets').textContent,'0 / 0');
    assert.equal(element('motorFeedback').textContent,'15 / -3');
    assert.equal(element('motorPwm').textContent,'0 / 0');
    assert.equal(element('motorBase').textContent,'停止 / 20');
    assert.equal(element('motorFault').textContent,'右轮反馈反向');
    const vehicle = message => socket.onmessage({data:JSON.stringify({type:'vehicle_message',message})});
    vehicle('RACE_STATUS;competition=1;model_enabled=1;model_images_ready=1;tasks=2;run_id=7');
    assert.equal(element('startBtn').disabled,true);
    assert.equal(element('stopBtn').disabled,true);
    assert.equal(element('parkingOffBtn').disabled,true);
    assert.equal(element('raceImages').textContent,'图1、图2已就绪');
    vehicle('MODEL_EVENT;run_id=7;ring=1;label=武器;confidence=0.95;elapsed_ms=40;ok=1;stale=0');
    assert.equal(element('modelTask1').textContent,'武器 · 95.0% · 40ms');
    vehicle('MODEL_EVENT;run_id=6;ring=1;label=物资;confidence=1;elapsed_ms=10;ok=1;stale=1');
    assert.equal(element('modelTask1').textContent,'武器 · 95.0% · 40ms');
    vehicle('RACE_STATUS;competition=0;model_enabled=0;run_id=8');
    assert.equal(element('startBtn').disabled,false);
    assert.equal(element('modelTask1').textContent,'--');
    socket.onclose();
    assert.equal(element('motorFeedback').textContent,'--');
    assert.equal(element('motorFault').textContent,'--');
});

function messages(ws, json) {
    const queue = []; const waiters = [];
    ws.on('message', data => {
        const item = json ? JSON.parse(data.toString()) : data.toString();
        const waiter = waiters.find(w => w.match(item));
        if (waiter) { waiters.splice(waiters.indexOf(waiter),1); clearTimeout(waiter.timer); waiter.resolve(item); }
        else queue.push(item);
    });
    return match => {
        const index = queue.findIndex(match); if(index >= 0) return Promise.resolve(queue.splice(index,1)[0]);
        return new Promise((resolve,reject) => {
            const w = {match,resolve};
            w.timer = setTimeout(() => { waiters.splice(waiters.indexOf(w),1); reject(Error('message timeout: ' + match.toString() + ' queued=' + JSON.stringify(queue))); },5000);
            waiters.push(w);
        });
    };
}
test('real server: commands forwarded, status confirmed, exact JPEG saved and served with storage off', { timeout: 15000 }, async t => {
    const root = tempDirectory(t, false);
    const child = fork(path.join(__dirname,'../run.js'),[],{cwd:root, silent:true,
        env:{...process.env,CAR_PORT:'0',BROWSER_PORT:'0',HTTP_PORT:'0',PARKING_LOG_DIR:path.join(root,'logs')}});
    let stderr=''; child.stderr.on('data', x => { stderr += x; });
    child.stdout.resume();
    const sockets = [];
    t.after(async () => {
        for (const socket of sockets) socket.terminate();
        if(child.exitCode === null && child.signalCode === null) {
            const closed = once(child,'close'); child.kill(); await closed;
        }
        assert.ok(path.resolve(root).startsWith(path.resolve(os.tmpdir()) + path.sep));
        await fs.promises.rm(root, {recursive:true,force:true,maxRetries:5,retryDelay:50});
    });
    const ready = await Promise.race([once(child,'message').then(x => x[0]),
        once(child,'exit').then(() => { throw Error(stderr || 'server exited early'); })]);
    const browser = new WebSocket(`ws://127.0.0.1:${ready.browser}`);
    sockets.push(browser);
    const nextBrowser = messages(browser,true); await once(browser,'open');
    const car = new WebSocket(`ws://127.0.0.1:${ready.car}`);
    sockets.push(car);
    const nextCar = messages(car,false); await once(car,'open');
    assert.equal(await nextCar(x => x === 'PARKING_STATUS'),'PARKING_STATUS');
    browser.send(JSON.stringify({type:'command',data:'PARKING,0'}));
    assert.equal(await nextCar(x => x === 'PARKING,0'),'PARKING,0');
    for (const command of ['MOTOR_BASE,10','MOTOR_PID,20,10,0','MOTOR_STATUS']) {
        browser.send(JSON.stringify({type:'command',data:command}));
        assert.equal(await nextCar(x => x === command),command);
    }
    car.send('MOTOR_STATUS;closed_loop=1;left_speed=10;right_speed=10');
    const motor = await nextBrowser(x => x.type === 'vehicle_message' && x.message.startsWith('MOTOR_STATUS;'));
    assert.ok(motor.message.includes('left_speed=10'));
    car.send('PARKING_EVENT;compiled=1;enabled=0;event=switch;frame_id=42;timestamp_ms=1000;state=DRIVING');
    const state = await nextBrowser(x => x.type === 'parking_status' && x.status?.event === 'switch');
    assert.equal(state.status.enabled,'0');
    const jpeg = Buffer.from([255,216,42,255,217]);
    const meta = Buffer.from('type=IMAGE;frame_id=42;capture_ms=1000;evidence=1;event=ring_candidate');
    const header = Buffer.alloc(5); header[0]=1; header.writeUInt32BE(meta.length,1);
    car.send(Buffer.concat([header,meta,jpeg]));
    const snapshot = await nextBrowser(x => x.type === 'parking_snapshot');
    assert.equal(snapshot.frame_id,'42');
    assert.deepEqual(fs.readFileSync(path.join(root,'logs',snapshot.image)),jpeg);
    const response = await fetch(`http://127.0.0.1:${ready.http}${snapshot.image_url}`);
    assert.equal(response.status,200); assert.deepEqual(Buffer.from(await response.arrayBuffer()),jpeg);
    const html = await (await fetch(`http://127.0.0.1:${ready.http}/`)).text();
    assert.ok(html.includes(`window.UPPER_WS_PORT=${ready.browser}`));
    const escape = await fetch(`http://127.0.0.1:${ready.http}/parking-captures/..%2f..%2fsecret.jpg`);
    assert.equal(escape.status,403);
    const old = car;
    const replacement = new WebSocket(`ws://127.0.0.1:${ready.car}`);
    sockets.push(replacement);
    const nextReplacement = messages(replacement,false); await once(replacement,'open');
    await nextReplacement(x => x === 'PARKING_STATUS');
    if(old.readyState !== WebSocket.CLOSED) await once(old,'close');
    browser.send(JSON.stringify({type:'command',data:'PARKING,1'}));
    assert.equal(await nextReplacement(x => x === 'PARKING,1'),'PARKING,1');
});
