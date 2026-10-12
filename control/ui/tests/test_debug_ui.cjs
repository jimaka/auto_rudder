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
