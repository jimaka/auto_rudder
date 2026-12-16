// Run with node --test control/tools/tests/test_bridge_view.js
const test = require("node:test");
const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const vm = require("node:vm");

const source = fs.readFileSync(path.join(__dirname, "../ros1_trial_ui/animation/bridge.js"), "utf8");
const env = {URL, HZ:20};
const {bridgeEndpoint, BridgeState, connectBridge, renderBridge} = vm.runInNewContext(
    source + "\n;({bridgeEndpoint, BridgeState, connectBridge, renderBridge})", env
);
function frame(tick, changes = {}) {
    return {type:"state", mode:"simulation", session:"test", valid:true, tick,
        x:30, y:12, yaw:1.2, u:1, v:0.3, r:0.2, command:[40, 25, 60, 10],
        feedback:[23, 20, 45, 10], rpm:[123,456], marks:[], ...changes};
}

test("only bridge HTTP pages open a socket at the same token path", () => {
    assert.equal(bridgeEndpoint("file:///tmp/index.html?bridge=1"), null);
    assert.equal(bridgeEndpoint("http://localhost/demo/"), null);
    assert.equal(bridgeEndpoint("http://localhost:8123/secret/?bridge=1"), "ws://localhost:8123/secret/ws");
    assert.equal(bridgeEndpoint("https://localhost/t/index.html?bridge=1"), "wss://localhost/t/ws");
});

test("bridge frames drive telemetry and preserve feedback and RPM independently of commands", () => {
    const state = new BridgeState();
    assert.equal(state.status, "connecting");
    assert.equal(state.tick, undefined);
    for (let tick=0; tick<4000; tick+=2) state.accept(frame(tick));
    assert.equal(state.status, "live");
    assert.deepEqual(state.rpm, [123,456]);
    assert.deepEqual(state.feedback, [23,20,45,10]);
    assert.equal(state.history.length, 300);
    assert.equal(state.trail.length, 1800);
    assert.equal(state.accept(frame(3998, {x:444})), false);
    assert.equal(state.x, 30);
    state.accept(frame(0, {session:"restart", mode:"monitor", command:null}));
    assert.equal(state.status, "live");
    assert.equal(state.command, null);
    assert.equal(state.trail.length, 1);
    assert.equal(state.history.length, 1);
});

test("missing feedback freezes the last position and does not bridge history gaps", () => {
    const state = new BridgeState();
    state.accept(frame(1));
    state.accept(frame(2, {x:60, valid:false}));
    assert.equal(state.status, "invalid");
    assert.equal(state.x, 30);
    state.accept(frame(3, {feedback:[10,20,15,Infinity]}));
    assert.equal(state.status, "invalid");
    state.accept(frame(4, {x:60, marks:[null, {x:60,y:12,tick:4}]}));
    assert.equal(state.status, "live");
    assert.equal(state.trail.length, 1);
    assert.equal(state.markers.length, 1);
    assert.equal(state.x, 60);
});

test("idle commands stay neutral, expired targets are hidden, disconnect clears recording status", () => {
    const fields = {};
    const byId = key => fields[key] ??= {dataset:{}, classList:{toggle(){}}};
    const engine = {rpm:{}, cells:[{}, {}, {}, {}]};
    Object.assign(env, {
        document:{body:byId("body")}, byId, topics:[{count:{}}, {count:{}}, {count:{}}],
        engines:[engine], series:[], clock: String, drawDial(){}, updateTelemetry(){}
    });
    const state = new BridgeState();
    for (const [tick, command] of [null, [0,0,0,0], [35,8,35,8]].entries()) {
        state.accept(frame(tick, {command, command_stale:true, recording:true}));
        renderBridge(state);
        assert.equal(fields.commandState.textContent, tick < 2 ? "等待指令" : "超时，模拟目标归零");
        assert.equal(engine.cells[0].textContent, "—");
        assert.equal(engine.cells[1].textContent, "23.0%");
        assert.equal(fields.recStatus.textContent, "采集中");
    }
    state.status = "disconnected";
    renderBridge(state);
    assert.equal(fields.status.dataset.connection, "disconnected");
    assert.equal(fields.recStatus.textContent, "采集状态未知");
    assert.equal(engine.cells[1].textContent, "—");
});

test("a silent or stuck source expires and reconnects without any publisher", () => {
    let now = 0, timer, reconnect;
    const sockets = [];
    Object.assign(env, {
        WebSocket:class {
            constructor(url) { this.url=url; sockets.push(this); }
            close() { this.onclose(); }
        },
        performance:{now:()=>now},
        setInterval:fn=>{timer=fn;}, clearInterval:()=>{},
        setTimeout:fn=>{reconnect=fn;}
    });
    const state = new BridgeState();
    connectBridge("ws://localhost/test/ws", state);
    const data = JSON.stringify(frame(90));
    sockets[0].onmessage({data});
    now=2000;
    sockets[0].onmessage({data});
    timer();
    assert.equal(state.status, "stale");
    now=6000;
    timer();
    assert.equal(state.status, "disconnected");
    reconnect();
    assert.equal(sockets[1].url, sockets[0].url);
    sockets[1].onmessage({data:JSON.stringify(frame(220))});
    assert.equal(state.status, "live");
    assert.equal(state.tick, 220);
});
