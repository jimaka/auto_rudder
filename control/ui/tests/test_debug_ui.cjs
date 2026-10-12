// Run: node --test control/ui/tests/test_debug_ui.cjs
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');
const {test} = require('node:test');

const html = fs.readFileSync(path.join(__dirname, '..', 'debug_ui.html'), 'utf8');
const scripts = [...html.matchAll(/<script>([\s\S]*?)<\/script>/g)].map(m => m[1]).join('\n');

function harness() {
  const elements = new Map(), timers = new Map(), sockets = [];
  let serial = 0;
  function element() {
    return {
      children: [], value: '', textContent: '', disabled: false,
      classList: {add() {}, remove() {}},
      appendChild(child) { this.children.push(child); },
      removeChild(child) { this.children.splice(this.children.indexOf(child), 1); },
      get firstChild() { return this.children[0]; },
      get lastChild() { return this.children.at(-1); },
      querySelectorAll() { return []; },
      getBoundingClientRect() { return {width: 600, height: 150}; },
      getContext() { return new Proxy({}, {get: () => () => {}, set: () => true}); },
    };
  }
  for (const match of html.matchAll(/<[^>]+\bid="([^"]+)"[^>]*>/g)) {
    const e = element();
    e.value = /\bvalue="([^"]*)"/.exec(match[0])?.[1] || '';
    elements.set(match[1], e);
  }
  class WebSocket {
    constructor(url) { this.url = url; this.readyState = 0; this.sent = []; sockets.push(this); }
    send(message) { assert.equal(this.readyState, 1); this.sent.push(JSON.parse(message)); }
    close() { this.readyState = 3; } // Delayed close notification is controlled by the test.
    open() { this.readyState = 1; this.onopen?.(); }
    receive(message) { this.onmessage?.({data: JSON.stringify(message)}); }
  }
  const context = vm.createContext({
    document: {getElementById: id => elements.get(id), createElement: element, querySelectorAll: () => []},
    window: {devicePixelRatio: 1}, WebSocket,
    setInterval(callback) { const id = ++serial; timers.set(id, callback); return id; },
    clearInterval(id) { timers.delete(id); },
  });
  vm.runInContext(scripts, context, {timeout: 3000});
  const evaluate = expression => vm.runInContext(expression, context, {timeout: 3000});
  return {elements, timers, sockets, evaluate,
    click: id => elements.get(id).onclick(),
    state: () => evaluate('State'),
    tick: () => evaluate('controlStep()'),
    logs: () => elements.get('log').children.map(child => child.textContent).join('\n')};
}

test('default startup and restart keep 1000 simulation frames finite', () => {
  const h = harness();
  assert.equal(h.state().sim.deltaCmd, 0);
  h.click('simStartBtn');
  for (let i = 0; i < 1000; i++) {
    h.tick();
    for (const value of Object.values(h.state().sensor)) assert.ok(Number.isFinite(value));
    for (const key of ['psi', 'r', 'delta', 'deltaCmd']) assert.ok(Number.isFinite(h.state().sim[key]));
  }
  assert.equal(h.sockets.length, 0);
  h.click('simStopBtn');
  h.evaluate('State.sim.deltaCmd = NaN; State.pdState.prevOut = NaN; State.id.prevR = NaN');
  h.click('simStartBtn');
  assert.equal(h.state().sim.deltaCmd, 0);
  assert.equal(h.state().pdState.prevOut, 0);
  h.tick();
  assert.ok(Number.isFinite(h.state().sim.deltaCmd));
});

test('ECU connection stops simulation; late timer/start callbacks cannot replace telemetry', () => {
  const h = harness();
  h.click('simStartBtn');
  const lateTimer = [...h.timers.values()][0];
  h.tick();
  h.click('wsConnBtn');
  assert.equal(h.state().source, 'ECU_CONNECTING');
  assert.equal(h.timers.size, 0);
  h.click('simStartBtn');
  assert.equal(h.timers.size, 0);
  const ws = h.sockets[0]; ws.open();
  ws.receive({type: 'sensor', sensor: {headingDeg: 120, rateDegS: 2, rudderDeg: 15, speedKn: 12, seaState: 2}});
  lateTimer(); h.tick(); h.click('simStartBtn');
  assert.equal(h.state().sensor.headingDeg, 120);
  assert.equal(h.state().sensor.rudderDeg, 15);
  assert.equal(h.state().hist.heading.length, 1);
  assert.equal(h.state().hist.rudderCmd[0], null);
  assert.equal(h.elements.get('st_heading').textContent, '120.0°');
  assert.match(h.evaluate('buildCsv()'), /15\.000,,/);
  assert.equal(ws.sent.length, 0);
  h.elements.get('sl_spd').value = '25'; h.elements.get('sl_spd').oninput();
  assert.equal(h.state().sensor.speedKn, 12);
  h.click('wsConnBtn');
  assert.equal(h.state().source, 'OFFLINE_STOPPED');
  assert.equal(h.timers.size, 0);
  h.click('simStartBtn');
  assert.equal(h.state().source, 'OFFLINE_RUNNING');
  assert.equal(h.state().sensor.headingDeg, 0);
});

test('old socket notifications cannot disconnect or overwrite a newer connection', () => {
  const h = harness();
  h.click('wsConnBtn'); const old = h.sockets[0]; old.open();
  h.click('wsConnBtn'); h.click('wsConnBtn');
  const current = h.sockets[1]; current.open();
  current.receive({type: 'sensor', sensor: {headingDeg: 42}});
  old.onclose(); old.onerror(); old.onopen();
  old.receive({type: 'sensor', sensor: {headingDeg: -99}});
  assert.equal(h.state().ws, current);
  assert.equal(h.state().source, 'ECU_MONITOR');
  assert.equal(h.state().sensor.headingDeg, 42);
  current.onerror();
  assert.equal(h.state().source, 'OFFLINE_STOPPED');
  assert.equal(h.state().ws, null);
  assert.equal(h.timers.size, 0);
});

test('explicit parameter messages and accepted/rejected/legacy ACKs remain supported', () => {
  const h = harness();
  assert.equal(h.evaluate('sendParamsToEcu("pd")'), false);
  h.click('wsConnBtn'); const ws = h.sockets[0]; ws.open();
  for (const scope of ['pd', 'sched', 'id', 'tuner', 'store', 'mode']) {
    assert.equal(h.evaluate(`sendParamsToEcu('${scope}')`), true);
    assert.equal(ws.sent.at(-1).type, 'set_params');
    assert.equal(ws.sent.at(-1).scope, scope);
  }
  ws.receive({type: 'params_ack', scope: 'pd', accepted: true, version: 0});
  ws.receive({type: 'params_ack', scope: 'tuner', accepted: false, version: 13});
  ws.receive({type: 'params_ack', scope: 'sched', version: 14});
  ws.receive({type: 'status', faults: ['E001']});
  assert.match(h.logs(), /确认参数 \[pd\] v0/);
  assert.match(h.logs(), /拒绝参数 \[tuner\] v13/);
  assert.match(h.logs(), /确认参数 \[sched\] v14/);
  assert.match(h.logs(), /E001/);
  assert.ok(ws.sent.every(message => message.type !== 'cmd'));
});

test('malformed sensor packets do not poison the last accepted telemetry', () => {
  const h = harness(); h.click('wsConnBtn'); const ws = h.sockets[0]; ws.open();
  ws.receive({type: 'sensor', sensor: {headingDeg: 120, rudderDeg: 15}});
  ws.receive({type: 'sensor', sensor: {headingDeg: 'bad', rudderDeg: 0}});
  ws.receive({type: 'sensor', sensor: null});
  ws.onmessage({data: '{'});
  assert.equal(h.state().sensor.headingDeg, 120);
  assert.equal(h.state().sensor.rudderDeg, 15);
  assert.equal(h.state().hist.heading.length, 1);
});

// 以下回归测试镜像 control/include/ 各 C 头文件的已修复语义；每条在修复前的
// JS 实现上失败（已用 git 基线版本实测），修复后通过。

test('pole placement and stability gate reject non-finite and unsafe gains (auto_tuner.h)', () => {
  const h = harness();
  assert.equal(h.evaluate('polePlacement(-0.5, 3, 0.85, 0.2)'), null);   // 旧实现得 [-0.24,-0.04] 且被施加
  assert.equal(h.evaluate('polePlacement(NaN, 2, 0.85, 0.2)'), null);
  assert.equal(h.evaluate('polePlacement(0.2, 2, 0, 0.2)'), null);
  assert.equal(h.evaluate('polePlacement(0.2, 2, 0.85, 0)'), null);
  const pp = JSON.parse(h.evaluate('JSON.stringify(polePlacement(0.2, 2, 0.85, 0.2))'));
  assert.ok(Math.abs(pp[0] - 0.4) < 1e-12 && pp[1] === 0);              // Kd 负值 clamp 到 0（旧实现 -1.6）
  assert.equal(h.evaluate('stabilityCheck(NaN, NaN, NaN, NaN, 0, State.at)'), false);  // 旧实现 true
  assert.equal(h.evaluate('stabilityCheck(-0.5, 3, -0.24, -0.04, 0, State.at)'), false); // 旧实现 true（正反馈增益）
  assert.equal(h.evaluate('stabilityCheck(0.18, 8.5, 0, 0.5, 0, State.at)'), false);   // Kp<=0
  assert.equal(h.evaluate('stabilityCheck(0.18, 8.5, 1.89, 10.5, 0, State.at)'), true);
});

test('gain ownership: manual/ESC/revert writes survive, escAmp carrier applied (auto_tuner_tick)', () => {
  const h = harness();
  h.click('simStartBtn');
  h.elements.get('sl_Kp').value = '3.5'; h.elements.get('sl_Kp').oninput();
  h.tick();
  assert.equal(h.state().pd.Kp, 3.5);   // 旧实现下一拍被调度值覆盖
  // ESC 载波：有效模型 + 稳定基线下，每拍施加增益 = 中心增益 × (1 + a·sin/cos φ)
  h.evaluate('State.id.K = 0.18; State.id.T = 8.5; tunerManualBaseline(State.at, 1.89, 10.5); State.at.escFreq = 5;');
  const seen = new Set();
  for (let i = 0; i < 40; i++) { h.tick(); seen.add(h.state().pd.Kp); }
  assert.ok(seen.size > 1);             // 旧实现 escAmp 从未被引用，增益恒定
  assert.ok(Math.abs(h.evaluate('State.at.curKp') - 1.89) < 1e-9);
  // 回退基线写入调参器持有的中心增益，不被调度覆盖
  h.evaluate('State.id.K = 0; State.id.T = 0; tunerManualBaseline(State.at, 9.9, 1.1);');
  h.click('atRevertBtn');
  h.tick();
  assert.equal(h.state().pd.Kp, 9.9);   // 旧实现回到调度值
  // ESC 一步结算当前（部分）窗口
  h.evaluate('State.id.K = 0.18; State.id.T = 8.5; tunerManualBaseline(State.at, 1.89, 10.5); State.at.escFreq = 5;');
  for (let i = 0; i < 5; i++) h.tick();
  h.click('atEscBtn');
  assert.equal(h.state().at.windowSamples, 0);
  assert.ok(Number.isFinite(h.state().at.curKp) && h.state().at.curKp > 0);
});

test('gain schedule mirrors gain_schedule.h: 14-row default, midpoint interpolation, boundary fallback', () => {
  const h = harness();
  assert.equal(h.state().sched.length, 14);   // 旧实现 6 行（缺海况 1/3 全部行）
  const q = (s, sea) => JSON.parse(h.evaluate(`JSON.stringify(schedQuery(${s}, ${sea}, State.sched))`));
  const g1 = q(10, 1);    // 旧实现海况 1 无行 → 回退 {1.0, 0.5}
  assert.ok(Math.abs(g1.Kp - (1.5 - 0.3*3/7)) < 1e-9 && Math.abs(g1.Kd - (0.6 - 0.1*3/7)) < 1e-9);
  const g2 = q(12, 2);    // 旧实现错用 18-25 段 0.7/0.3
  assert.ok(Math.abs(g2.Kp - (1.0 - 0.1*5/7)) < 1e-9 && Math.abs(g2.Kd - 0.4) < 1e-12);
  assert.deepEqual(q(0, 2), {Kp: 1.0, Kd: 0.4});    // 低速越界取首段名义值（旧实现取末段）
  assert.deepEqual(q(30, 9), {Kp: 0.7, Kd: 0.3});   // 海况钳到 3，高速越界取末段名义值
  const a = q(9.99, 0), b = q(10, 0);
  assert.ok(Math.abs(a.Kp - b.Kp) < 0.01 && Math.abs(a.Kd - b.Kd) < 0.01);  // 旧实现段切换跳变 1.5→1.2
  assert.equal(h.evaluate('schedValidateTable(State.sched)'), true);
  assert.equal(h.evaluate('schedValidateTable([{speedMin:0,speedMax:4,seaState:0,Kp:NaN,Kd:0.5}])'), false);
  assert.equal(h.evaluate('schedValidateTable([{speedMin:4,speedMax:10,seaState:0,Kp:1.5,Kd:0.6},' +
    '{speedMin:2,speedMax:8,seaState:0,Kp:1,Kd:0.4}])'), false);   // 同海况乱序/重叠拒绝
});

test('maneuver HEADING_REACHED is direction-sensitive (maneuver_sequencer.h P12)', () => {
  const h = harness();
  h.evaluate('mvSetLegs(mvZigzag(0, 10, 10, 5))');
  h.evaluate('(function(){ let psi = 0; for (let i = 0; i < 400; i++) { psi += 0.2; mvUpdate(psi, 0.2, 0.02); } })()');
  assert.equal(h.state().mv.idx, 1);    // 顺漂不预触发下一段；旧实现 400 拍烧穿 7 段
  assert.equal(h.state().mv.done, false);
  assert.equal(h.evaluate('mvWilliamson(0, 25)[1].threshold'), -180);   // 反舵段阈值带符号
  assert.equal(h.evaluate('mvCircles(-15, 360)[0].threshold'), -360);
  assert.equal(h.evaluate('mvZigzag(0, 10, 10, 5)[1].threshold'), -10);
});

test('cloverleaf turn legs are constant-rudder segments and the maneuver no longer deadlocks (P7/P12)', () => {
  const h = harness();
  const legs = JSON.parse(h.evaluate('JSON.stringify(mvCloverleaf(0, 30, 20))'));
  assert.equal(legs.length, 8);
  assert.equal(legs[0].mode, 'RUDDER');   // 旧实现用 HEADING 段走最短路径只转 90°，270° 阈值永不到达
  assert.equal(legs[0].target, 20);
  assert.equal(legs[0].threshold, 270);
  assert.equal(legs[1].mode, 'HEADING');
  assert.equal(legs[1].target, -90);      // 直航段保持出转航向 ψ0+270°
  assert.equal(legs[1].trigger, 'TIME');
  h.click('simStartBtn');
  const r = JSON.parse(h.evaluate(`(function(){
    State.hist.maxLen = 5; drawPlots = function(){}; updateStatusUI = function(){};
    startManeuver(mvCloverleaf(0, 30, 20));
    let n = 0;
    for (; n < 9000 && State.mv.idx === 0; n++) controlStep();
    return JSON.stringify([State.mv.idx, n]);
  })()`));
  assert.ok(r[0] > 0 && r[1] < 9000);   // 旧实现段 1/8 卡死（ψ≈-89°）
});

test('maneuver execution mirrors P7/P11/P13: saturate on RUDDER legs, closed-loop completion tick', () => {
  const h = harness();
  h.click('simStartBtn');
  h.evaluate("startManeuver([{mode:'RUDDER', target:25, trigger:'TIME', threshold:0.06, next:-1}])");
  h.tick();
  assert.ok(Math.abs(h.state().sim.deltaCmd - 0.2) < 1e-9);  // 首拍舵速限幅 0.2°；旧实现瞬时 25°
  h.tick(); h.tick();
  assert.equal(h.state().mv.done, true);
  assert.equal(h.state().mode, 'AUTO_HEADING');
  assert.ok(Math.abs(h.state().sim.deltaCmd - 0.2) < 1e-9);  // 完成拍限速归零路径；旧实现输出 0
  assert.equal(h.state().headingRef, h.state().sensor.headingDeg);  // 保持当前航向
});

test('RUDDER to HEADING leg switch keeps rate-limit baseline continuous', () => {
  const h = harness();
  h.click('simStartBtn');
  const r = JSON.parse(h.evaluate(`(function(){
    State.hist.maxLen = 5;
    startManeuver([{mode:'RUDDER', target:10, trigger:'TIME', threshold:0.5, next:1},
                   {mode:'HEADING', target:5, trigger:'NONE', threshold:0, next:-1}]);
    for (let i = 0; i < 25; i++) controlStep();
    const prevOut = State.pdState.prevOut;
    controlStep();
    return JSON.stringify([prevOut, State.sim.deltaCmd, State.mv.idx]);
  })()`));
  assert.ok(r[0] > 4);                                   // 基准随 RUDDER 段推进（≈5）；旧实现恒 0
  assert.ok(Math.abs(r[1] - r[0]) <= 0.2 + 1e-9);        // 切换拍相对基准连续；旧实现从 0 爬升
  assert.equal(r[2], 1);
});

test('PD update mirrors pd_controller.h: shortest-angle derivative, deadzone ramp-down, grid saturate, input guard', () => {
  const h = harness();
  const outWrap = h.evaluate(`(function(){
    const p = {Kp:1,Kd:0.6,dMax:35000,ddMax:1e9,deadzone:0.3,tau:0.2,quant:0.0001,dt:0.02};
    const st = {prevErr:0, prevDeriv:0, prevOut:0, first:true, status:'OK'};
    pdUpdate(0, -179.9, p, st);
    return pdUpdate(0, 179.9, p, st);
  })()`);
  assert.ok(outWrap > -200 && outWrap < -150);   // ±180° 跨界微分取最短角；旧实现 ≈ -1161
  const seq = JSON.parse(h.evaluate(`(function(){
    const p = {Kp:1.5,Kd:0.6,dMax:35,ddMax:10,deadzone:0.3,tau:0.2,quant:0.1,dt:0.02};
    const st = {prevErr:0, prevDeriv:0, prevOut:0, first:true, status:'OK'};
    for (let i = 0; i < 200; i++) pdUpdate(10, 0, p, st);
    const outs = [];
    for (let i = 0; i < 5; i++) outs.push(pdUpdate(0.1, 0, p, st));
    return JSON.stringify(outs);
  })()`));
  seq.forEach((v, i) => assert.ok(Math.abs(v - (14.8 - 0.2*i)) < 1e-6));  // 死区限速归零；旧实现瞬时 0
  const outQ = h.evaluate(`(function(){
    const p = {Kp:1.5,Kd:0,dMax:35,ddMax:10,deadzone:0.1,tau:0.2,quant:0.1,dt:0.02};
    const st = {prevErr:0, prevDeriv:0, prevOut:0.05, first:true, status:'OK'};
    return pdUpdate(0.2, 0, p, st);
  })()`);
  assert.ok(Math.abs(outQ - 0.2) < 1e-9);   // 量化=可行区间∩格点；旧实现限速后量化得 0.30 越限速
  const rej = JSON.parse(h.evaluate(`(function(){
    const p = {Kp:1.5,Kd:0.6,dMax:35,ddMax:10,deadzone:0.3,tau:0.2,quant:0.1,dt:0.02};
    const st = {prevErr:0, prevDeriv:0.7, prevOut:3.3, first:false, status:'OK'};
    const out = pdUpdate(NaN, 0, p, st);
    return JSON.stringify([out, st.first, st.prevDeriv]);
  })()`));
  assert.deepEqual(rej, [3.3, true, 0]);   // 非有限输入保持上次舵令并丢弃微分历史
});

test('normDeg uses remainder: huge finite angles cannot hang the page (angle_utils.h)', () => {
  const h = harness();
  const v = h.evaluate('normDeg(1e18)');   // 旧实现 while 循环在 1e18 尺度下死锁挂死页面
  assert.ok(Number.isFinite(v) && Math.abs(v) <= 180);
  assert.equal(h.evaluate('normDeg(720)'), 0);
  assert.equal(h.evaluate('normDeg(-270)'), 90);
  assert.ok(Number.isNaN(h.evaluate('normDeg(NaN)')));
  h.elements.get('pd_dt').value = '2';
  h.click('pdApplyBtn');
  assert.equal(h.state().pd.dt, 0.02);   // 离线仿真一阶滞后在 dt>0.5s 发散，拒绝（旧实现应用后 8s 溢出）
});

test('numeric inputs are validated; illegal values are rejected without polluting state', () => {
  const h = harness();
  h.elements.get('headingRef').value = '';
  h.click('applyHeadingBtn');
  assert.equal(h.state().headingRef, 0);   // 旧实现写入 NaN 并永久污染离线仿真
  assert.match(h.logs(), /航向目标非法/);
  h.elements.get('headingRef').value = '30';
  h.click('applyHeadingBtn');
  assert.equal(h.state().headingRef, 30);
  // PD：NaN 与 INFEASIBLE 组合（quant > ddMax·dt）拒绝并保留原配置
  h.elements.get('pd_Kp').value = 'abc';
  h.click('pdApplyBtn');
  assert.equal(h.state().pd.Kp, 1.5);
  assert.equal(Number(h.elements.get('pd_Kp').value), 1.5);   // 拒绝后回显原值
  h.elements.get('pd_Kp').value = '1.5';
  h.elements.get('pd_quant').value = '0.3';
  h.click('pdApplyBtn');
  assert.equal(h.state().pd.quant, 0.1);
  h.elements.get('pd_Kp').value = '2.5';
  h.click('pdApplyBtn');
  assert.equal(h.state().pd.Kp, 2.5);
  assert.equal(h.state().at.baselineKp, 2.5);                  // 手动增益写入建立人工标定基线
  assert.equal(h.state().at.baselineEstablished, true);
  h.elements.get('id_lambda').value = '1.5';
  h.click('idApplyBtn');
  assert.equal(h.state().id.lambda, 0.98);
  h.elements.get('at_escAmp').value = '1.5';
  h.click('atApplyBtn');
  assert.equal(h.state().at.escAmp, 0.05);
  h.evaluate('State.sched[0].Kp = 0');
  h.click('schedApplyBtn');
  assert.match(h.logs(), /调度表非法/);
});

test('identifier mirrors nomoto_identifier.h: beat decimation, dr_min excitation or-term, normalized regressors', () => {
  const h = harness();
  const r = JSON.parse(h.evaluate(`(function(){
    for (let i = 0; i < 50; i++) idUpdate(10, 1, 0.02, State.id, State.id);
    const k50 = State.id.K;
    idUpdate(10, 1, 0.02, State.id, State.id);
    return JSON.stringify([k50, State.id.K, State.id.excited]);
  })()`));
  assert.equal(r[0], 0);        // 首个样本播种后未满 1s beat 间隔不做 RLS 拍（旧实现每次调用一拍）
  assert.notEqual(r[1], 0);
  assert.equal(r[2], true);
  assert.ok(Math.abs(r[1] - (0.2/1.02)/50) < 1e-9);   // φ=[δ/dScale, -dr/drScale] 归一化
  const exc = h.evaluate(`(function(){
    Object.assign(State.id, {theta0:0, theta1:0, K:0, T:0, prevR:0, elapsed:0,
                             first:true, excited:false, P:[[1,0],[0,1]]});
    State.id.beatSec = 0.02;
    idUpdate(10, 0, 0.02, State.id, State.id);
    idUpdate(10, 0.05, 0.02, State.id, State.id);   // |r|<rMin 但 |dr|=2.5>drMin
    return State.id.excited;
  })()`);
  assert.equal(exc, true);      // 旧实现只有 |r|>rMin 与项，漏掉换向瞬态
  const rej = h.evaluate(`(function(){
    Object.assign(State.id, {theta0:0, theta1:0, K:0, T:0, prevR:0, elapsed:0,
                             first:true, excited:false, P:[[1,0],[0,1]]});
    idUpdate(10, 1, 0.02, State.id, State.id);
    return idUpdate(40, 1, 0.02, State.id, State.id) === false && State.id.excited === false;
  })()`);
  assert.equal(rej, true);      // |δ|>35 入口拒绝
});

test('tuner enable/disable is a real user override, sent to ECU in tuner scope', () => {
  const h = harness();
  h.click('simStartBtn');
  h.click('atDisableBtn');
  h.tick();
  assert.equal(h.state().at.enabled, false);   // 旧实现下一拍被强制覆盖回 true
  h.click('atEnableBtn');
  h.tick();
  assert.equal(h.state().at.enabled, true);
  h.evaluate('State.sensor.speedKn = 20');     // 高速门仍可去激活
  h.tick();
  assert.equal(h.state().at.enabled, false);
  h.evaluate('State.sensor.speedKn = 10');
  h.click('wsConnBtn'); const ws = h.sockets[0]; ws.open();
  h.click('atDisableBtn');
  assert.equal(ws.sent.at(-1).scope, 'tuner');   // 旧实现 ECU 模式发送 0 帧
  assert.equal(ws.sent.at(-1).tuner.enabled, false);
  h.click('atEnableBtn');
  assert.equal(ws.sent.at(-1).tuner.enabled, true);
});

test('ECU monitoring: apply-heading and mode-select send set_params mode scope (README §4.3)', () => {
  const h = harness();
  h.click('wsConnBtn'); const ws = h.sockets[0]; ws.open();
  h.elements.get('headingRef').value = '30';
  h.click('applyHeadingBtn');
  assert.equal(ws.sent.length, 1);   // 旧实现发送 0 帧
  assert.deepEqual([ws.sent[0].type, ws.sent[0].scope, ws.sent[0].headingRef],
                   ['set_params', 'mode', 30]);
  h.elements.get('modeSel').value = 'HOLD';
  h.elements.get('modeSel').onchange({target: {value: 'HOLD'}});
  assert.equal(ws.sent.length, 2);
  assert.deepEqual([ws.sent[1].scope, ws.sent[1].mode], ['mode', 'HOLD']);
  h.elements.get('headingRef').value = '';
  h.click('applyHeadingBtn');
  assert.equal(ws.sent.length, 2);   // 非法输入既不入状态也不下发
  assert.equal(h.state().headingRef, 30);
});

// 以下为包J（auto_tuner.h 语义重构）的 JS 镜像回归

test('tuner window default is one carrier period 2π/escFreq (auto_tuner_default_params)', () => {
  const h = harness();
  assert.ok(Math.abs(h.state().at.window - 2*Math.PI/0.05) < 1e-12);  // 旧默认 60（仅 0.477 个载波周期）
  assert.ok(Math.abs(Number(h.elements.get('at_window').value) - 125.66) < 0.01);
});

test('tunerTick validates every consumed param field on the first tick (auto_tuner.h:704-724)', () => {
  const h = harness();
  const good = JSON.parse(h.evaluate(`(function(){
    tunerResetRuntime(State.at); State.at.userEnabled = true;
    const c = tunerTick(State.at, {headingRefDeg:0, headingDeg:0, rudderDeg:0, speedKn:10, dt:0.02,
      schedKp:1.371, schedKd:0.557, idExcited:false, idValid:false, idK:0, idT:0});
    return JSON.stringify([c.valid, State.at.freezeReason]);
  })()`));
  assert.deepEqual(good, [true, 'NO_BASELINE']);
  const results = JSON.parse(h.evaluate(`(function(){
    const fields = ['escHPFtau', 'escStep', 'maxUpd', 'absMinUpdate', 'wU', 'wDu',
                    'zeta', 'wn', 'zetaMin', 'wnMax', 'oscMax', 'hsDeact', 'escLPFtau'];
    const values = [0, 0, NaN, -1, -0.01, NaN, 0, 0.6, 0, -0.5, 0, NaN, -1];
    // wn=0.6 命中 wn>wnMax(0.5)；wnMax=-0.5 命中 wnMax<=0；escHPFtau=0 命中 HPFtau<=0
    const out = [];
    for (let i = 0; i < fields.length; i++){
      tunerResetRuntime(State.at); State.at.userEnabled = true;
      const keep = State.at[fields[i]];
      State.at[fields[i]] = values[i];
      const c = tunerTick(State.at, {headingRefDeg:0, headingDeg:0, rudderDeg:0, speedKn:10, dt:0.02,
        schedKp:1.371, schedKd:0.557, idExcited:false, idValid:false, idK:0, idT:0});
      out.push([fields[i], c.valid, State.at.freezeReason]);
      State.at[fields[i]] = keep;
    }
    return JSON.stringify(out);
  })()`));
  for (const [field, valid, reason] of results){
    assert.equal(valid, false, field);              // 旧实现漏检这些字段，输出 valid
    assert.equal(reason, 'INVALID_INPUT', field);
  }
});

test('oscillation above oscMax deterministically falls back to baseline and freezes ESC as OSCILLATION', () => {
  const h = harness();
  h.click('simStartBtn');
  const r = JSON.parse(h.evaluate(`(function(){
    State.hist.maxLen = 5; drawPlots = function(){};
    State.id.K = 0.18; State.id.T = 8.5;
    tunerManualBaseline(State.at, 1.89, 10.5);
    State.simRunning = false; State.headingRef = 0;
    const drive = (hdg, n) => { State.sensor.headingDeg = hdg; for (let i = 0; i < n; i++) controlStep(); };
    drive(-6, 100); drive(6, 100); drive(-6, 100);   // 参考稳定未满 30s，振荡不喂入
    const gatedAmp = State.at.osc.amp, activeWhenCalm = State.at.escActive;
    drive(0, 1250);                                   // 喂满 30s
    drive(-6, 60); drive(6, 60); drive(-6, 60);       // ±6° 振荡，峰-峰 12 > oscMax 5
    return JSON.stringify([gatedAmp, activeWhenCalm, State.at.osc.amp, State.at.freezeReason,
                           State.at.escActive, State.pd.Kp, State.pd.Kd, State.recoveryPending]);
  })()`));
  assert.equal(r[0], 0);          // 30s 参考稳定门前振荡证据为零（旧实现无振荡检测器）
  assert.equal(r[1], true);       // 平静期 ESC 正常工作
  assert.ok(r[2] > 5);            // 峰-峰 12° 被测出
  assert.equal(r[3], 'OSCILLATION');
  assert.equal(r[4], false);      // ESC 冻结
  assert.ok(Math.abs(r[5] - 1.89) < 1e-9 && Math.abs(r[6] - 10.5) < 1e-9);  // 输出=基线增益且保持有效
  assert.equal(r[7], false);      // 无拒帧（旧语义同值否决全部候选 → invalid）
  assert.match(h.elements.get('atStatus').value, /OSCILLATION/);   // 冻结原因展示同步
});

test('oscillation fallback tiers: baseline unsafe -> sched; all unsafe -> UNSAFE_CENTER invalid', () => {
  const h = harness();
  let r = JSON.parse(h.evaluate(`(function(){
    tunerResetRuntime(State.at); State.at.userEnabled = true;
    tunerManualBaseline(State.at, 9.9, 1.1);   // ζ≈0.25（K=0.1,T=5 下），不安全
    State.at.osc.amp = 12;
    const c = tunerTick(State.at, {headingRefDeg:0, headingDeg:0, rudderDeg:0, speedKn:10, dt:0.02,
      schedKp:1.371, schedKd:0.557, idExcited:false, idValid:true, idK:0.1, idT:5});
    return JSON.stringify([c.valid, c.Kp, c.Kd, State.at.freezeReason]);
  })()`));
  assert.equal(r[0], true);                     // 调度值兜底，输出保持有效
  assert.ok(Math.abs(r[1] - 1.371) < 1e-12 && Math.abs(r[2] - 0.557) < 1e-12);
  assert.equal(r[3], 'OSCILLATION');
  r = JSON.parse(h.evaluate(`(function(){
    tunerResetRuntime(State.at); State.at.userEnabled = true;
    tunerManualBaseline(State.at, 9.9, 1.1);
    State.at.osc.amp = 12;
    const c = tunerTick(State.at, {headingRefDeg:0, headingDeg:0, rudderDeg:0, speedKn:10, dt:0.02,
      schedKp:1.371, schedKd:0.557, idExcited:false, idValid:true, idK:0.18, idT:8.5});
    return JSON.stringify([c.valid, State.at.freezeReason]);
  })()`));
  assert.deepEqual(r, [false, 'UNSAFE_CENTER']);   // 三候选 ζ 均 <0.6，代数条件全不过
});

test('recovery path mirrors autopilot_core.h:274-283: reject keeps last cmd; suspend_recovery preserves oscillation evidence', () => {
  const h = harness();
  h.click('simStartBtn');
  const r = JSON.parse(h.evaluate(`(function(){
    State.hist.maxLen = 5; drawPlots = function(){};
    State.id.K = 0.18; State.id.T = 8.5;
    tunerManualBaseline(State.at, 1.89, 10.5);
    State.simRunning = false; State.headingRef = 0;
    const drive = (hdg, n) => { State.sensor.headingDeg = hdg; for (let i = 0; i < n; i++) controlStep(); };
    drive(0, 1550);                                   // 参考稳定满 30s
    drive(-6, 60); drive(6, 60); drive(-6, 60);       // 振荡证据 amp≈12
    const ampBefore = State.at.osc.amp, refAgeBefore = State.at.refAge;
    State.sensor.rudderDeg = 3.3;
    State.headingRef = NaN; controlStep();            // 单拍拒帧（保持上一拍舵令）
    const rejected = [State.recoveryPending, State.sim.deltaCmd];
    State.headingRef = 0; controlStep();              // 恢复帧
    return JSON.stringify([rejected, ampBefore, refAgeBefore, State.at.osc.amp, State.at.refAge,
                           State.at.windowSamples, State.at.carrierApplied,
                           State.pdState.prevOut, State.pdState.first, State.recoveryPending]);
  })()`));
  assert.equal(r[0][0], true);      // 拒帧标记恢复（旧实现无此路径）
  assert.equal(r[3], r[1]);         // 振荡证据保留（suspend_recovery 不清零）
  assert.ok(r[4] >= r[2]);          // 参考稳定计时保留
  assert.equal(r[5], 0);            // 跨故障间隔的窗口/解调丢弃
  assert.equal(r[6], false);
  // 恢复帧以实际舵角 3.3 初始化舵速限幅基准，当拍限速推进到 3.5（旧实现无恢复，沿用旧基准）
  assert.ok(Math.abs(r[7] - 3.5) < 1e-9);
  assert.equal(r[8], false);        // 首拍微分复位后本拍正常闭环
  assert.equal(r[9], false);
  const cleared = JSON.parse(h.evaluate(
    '(function(){ setMode("HOLD"); return JSON.stringify([State.at.osc.amp, Number.isNaN(State.at.prevRef)]); })()'));
  assert.deepEqual(cleared, [0, true]);   // 对照：模式切换走全清 suspend
});
