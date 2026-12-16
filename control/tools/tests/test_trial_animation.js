// Run with node --test control/tools/tests/test_trial_animation.js
const test = require("node:test");
const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const vm = require("node:vm");

const source = ["plans.js", "model.js"].map(file =>
    fs.readFileSync(path.join(__dirname, "../ros1_trial_ui/animation", file), "utf8")
).join("\n");
const {TrialSimulation, TRIAL_PLANS} = vm.runInNewContext(
    source + "\n;({TrialSimulation, TRIAL_PLANS})"
);

function drive(target) {
    const sim = new TrialSimulation();
    if (target) sim.setTarget(target);
    for (let i = 0; i < 160; i++) sim.step();
    return sim;
}

test("zero input holds position and straight motion follows the ENU x axis", () => {
    const idle = drive();
    assert.equal(idle.tick, 160);
    assert.deepEqual([idle.x, idle.y, idle.yaw, idle.u, idle.v, idle.r], [0, 0, 0, 0, 0, 0]);
    const forward = drive([35, 0, 35, 0]);
    assert.ok(forward.u > 0 && forward.x > 0);
    assert.ok(Math.abs(forward.y) < 1e-8 && Math.abs(forward.r) < 1e-8);
});

test("opposite azimuths produce mirrored turns", () => {
    const left = drive([35, 30, 35, 30]);
    const right = drive([35, -30, 35, -30]);
    assert.ok(left.r > 0 && right.r < 0);
    assert.ok(Math.abs(left.x - right.x) < 1e-8);
    assert.ok(Math.abs(left.y + right.y) < 1e-8);
    assert.ok(Math.abs(left.r + right.r) < 1e-8);
});

test("direction signs match D01 reverse, F01 port sway and F03 clockwise yaw", () => {
    assert.ok(drive([10, 180, 10, 180]).u < 0);
    assert.ok(drive([10, -90, 10, -90]).v > 0);
    assert.ok(drive([10, 0, 10, 180]).r < 0);
});

test("every trial visits all stages, stays finite and returns to a zero target", () => {
    assert.equal(Object.keys(TRIAL_PLANS).length, 66);
    for (const [id, {stages}] of Object.entries(TRIAL_PLANS)) {
        const sim = new TrialSimulation();
        sim.play(id);
        const visited = [];
        for (let i = 0; sim.plan && i < 50000; i++) {
            if (sim.plan.index !== visited[visited.length - 1]) visited.push(sim.plan.index);
            sim.step();
            assert.ok([sim.x, sim.y, sim.yaw, sim.u, sim.v, sim.r].every(Number.isFinite), id);
        }
        assert.equal(sim.plan, null, id);
        assert.deepEqual(visited, Array.from(stages.keys()), id);
        assert.deepEqual(Array.from(sim.target), [0, 0, 0, 0], id);
    }
});

test("capture stores aligned 20 Hz samples, 10 Hz commands and separate timestamped events", () => {
    const sim = new TrialSimulation();
    sim.startRecording(true);
    sim.play("B03");
    for (let i = 0; i < 100; i++) sim.step();
    sim.mark();
    sim.setTarget([0, 0, 0, 0]);
    sim.stopRecording();
    const {rows, samples, commands} = sim.run;
    const [header, ...data] = rows.map(line => line.split(","));
    assert.equal(samples, 100);
    assert.equal(commands, 50);
    assert.ok(data.every(row => row.length === header.length));
    const frames = data.filter(row => !row[4]);
    const cmd = header.indexOf("cmd_port_thruster_throttle");
    assert.equal(frames.length, samples);
    frames.forEach((row, i) => {
        assert.equal(Number(row[1]), (i + 1) / 20);
        assert.equal(row[cmd], i % 2 ? "" : "35");
    });
    assert.deepEqual(data.filter(row => row[4]).map(row => row[4]), [
        "run_start", "trial_sequence_start", "trial_sequence_stage_start",
        "trial_sequence_stage_start", "custom_1", "trial_sequence_cancel", "run_end"
    ]);
    assert.deepEqual(data.find(row => row[4] === "custom_1").slice(1, 7),
        ["5.00", "B03", "turn", "custom_1", sim.x.toFixed(6), sim.y.toFixed(6)]);
    const count = rows.length;
    sim.step();
    sim.mark();
    assert.equal(rows.length, count);
});

test("a new recording can exclude commands and starts with empty counters", () => {
    const sim = drive([20, 5, 20, 5]);
    sim.startRecording(true);
    sim.step();
    sim.mark();
    sim.stopRecording();
    sim.startRecording(false);
    for (let i = 0; i < 20; i++) sim.step();
    sim.stopRecording();
    assert.equal(sim.run.samples, 20);
    assert.equal(sim.run.commands, 0);
    assert.equal(sim.run.marks.length, 0);
    assert.ok(!sim.run.header.some(name => name.startsWith("cmd_")));
    assert.ok(sim.run.rows.every(line => line.split(",").length === sim.run.header.length));
});
