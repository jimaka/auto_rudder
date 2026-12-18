"use strict";

const byId = id => document.getElementById(id);
const bridgeURL = bridgeEndpoint(location.href);
document.body.classList.toggle("bridge", Boolean(bridgeURL));
const view = new SeaView(byId("scene"));
let sim = bridgeURL ? new BridgeState() : new TrialSimulation();
let paused = false, speed = 1;
let accumulator = 0, previous = performance.now(), noticeTimer;

// Open on a moving ship with a real history of simulated inputs. Reset always
// starts a new clock at rest and keeps the last finished recording available.
if (!bridgeURL) {
  for (const [throttle, angle, seconds] of [[20, 0, 6], [45, 14, 8], [35, 8, 12]]) {
    sim.setTarget([throttle, angle, throttle, angle]);
    for (let i = 0; i < seconds * HZ; i++) sim.step();
  }
}

function notice(message) {
  const element = byId("notice");
  clearTimeout(noticeTimer);
  element.textContent = message;
  element.hidden = false;
  noticeTimer = setTimeout(() => { element.hidden = true; }, 2800);
}

function clock(tick) {
  const s = Math.floor(tick / HZ);
  const fields = [Math.floor(s / 3600), Math.floor(s / 60) % 60, s % 60];
  const fraction = String((tick % HZ) * 100 / HZ).padStart(2, "0");
  return fields.map(n => String(n).padStart(2, "0")).join(":") + "." + fraction;
}

function buttonIcon(id, icon) {
  byId(id).querySelector("use").setAttribute("href", "#" + icon);
}

function pause(value) {
  paused = value;
  previous = performance.now();
  accumulator = 0;
  byId("status").classList.toggle("paused", paused);
  byId("mode").textContent = paused ? "已暂停" : "运行中";
  buttonIcon("toggle", paused ? "play" : "pause");
  const label = paused ? "继续" : "暂停";
  byId("toggle").title = label + "（空格）";
  byId("toggle").setAttribute("aria-label", label);
  render();
}

byId("toggle").onclick = () => pause(!paused);
byId("next").onclick = () => {
  pause(true);
  advance();
  render();
};
byId("resetSim").onclick = () => {
  const run = sim.run;
  sim = new TrialSimulation();
  sim.run = run;
  view.reset();
  pause(false);
  notice("已重置船位、推进器和仿真时钟");
};
byId("zoomIn").onclick = () => view.zoom(1.33);
byId("zoomOut").onclick = () => view.zoom(1 / 1.33);
byId("follow").onclick = () => view.reset();
byId("trail").onchange = () => { view.dirty = true; };
byId("clearTrack").onclick = () => {
  sim.trail.length = 0;
  view.dirty = true;
};
byId("showHelp").onclick = () => byId("helpDialog").showModal();
document.addEventListener("keydown", e => {
  if (!bridgeURL && e.code === "Space" && !e.repeat && !byId("helpDialog").open &&
      !e.target.closest("input,select,button")) {
    e.preventDefault();
    pause(!paused);
  }
});
const rates = document.querySelectorAll("[data-rate]");
for (const button of rates) {
  button.onclick = () => {
    speed = Number(button.dataset.rate);
    for (const other of rates) other.setAttribute("aria-pressed", String(button === other));
  };
}

function drawDial(canvas, angle, color) {
  const ctx = canvas.getContext("2d");
  ctx.clearRect(0, 0, 168, 168);
  ctx.save();
  ctx.translate(84, 84);
  dot(ctx, 0, 0, 81, "#e4ecf0");
  dot(ctx, 0, 0, 79, "#f5f8fa");
  for (let i = 0; i < 36; i++) {
    ctx.fillStyle = i % 9 === 0 ? "#587287" : "#b9c9d1";
    ctx.fillRect(-1.6, -73, 3.2, i % 9 === 0 ? 14 : 7);
    ctx.rotate(circle / 36);
  }
  ctx.rotate(angle * RAD);
  ctx.fillStyle = color;
  ctx.fill(new Path2D("M0 -59L16 13L0 6L-16 13Z"));
  ctx.fillStyle = "#adbdc7";
  ctx.fill(new Path2D("M0 50L-11 16L0 11L11 16Z"));
  dot(ctx, 0, 0, 11, "white");
  dot(ctx, 0, 0, 7, color);
  ctx.restore();
}

const engines = ["左机", "右机"].map((name, side) => {
  const panel = byId("engine").content.firstElementChild.cloneNode(true);
  const color = side === 0 ? "#e46b59" : "#009c8c";
  panel.style.setProperty("--accent", color);
  panel.querySelector("strong").append(name);
  byId("engines").append(panel);
  const inputs = [...panel.querySelectorAll("input")];
  inputs.forEach((input, i) => {
    const index = 2 * side + Math.floor(i / 2);
    input.setAttribute("aria-label", name + (index % 2 ? "方位角" : "油门") +
      (i % 2 ? "滑块" : "数值"));
    input.addEventListener(i % 2 ? "input" : "change", () => {
      const target = [...sim.target];
      if (Number.isFinite(input.valueAsNumber)) target[index] = input.valueAsNumber;
      if (byId("link").checked) target.splice(2, 2, ...target.slice(0, 2));
      sim.setTarget(target);
      input.value = sim.target[index];
      updateEngines();
    });
  });
  return {inputs, color, canvas: panel.querySelector("canvas"), rpm: panel.querySelector(".gauge b"),
    cells: panel.querySelectorAll(".engine-data b")};
});

let manualLink = true;
byId("link").onchange = () => {
  manualLink = byId("link").checked;
  if (manualLink) sim.setTarget([...sim.target.slice(0, 2), ...sim.target.slice(0, 2)]);
  updateEngines();
};
byId("straight").onclick = () => {
  sim.setTarget([sim.target[0], 0, sim.target[2], 0]);
  updateEngines();
};
byId("zero").onclick = () => { sim.setTarget(ZERO); render(); };

function updateEngines() {
  const auto = Boolean(sim.plan);
  const link = byId("link");
  link.checked = auto ? sim.target[0] === sim.target[2] && sim.target[1] === sim.target[3] : manualLink;
  link.disabled = byId("straight").disabled = auto;
  for (const [side, engine] of engines.entries()) {
    const {inputs, color, canvas, rpm} = engine;
    inputs.forEach((input, i) => {
      const value = sim.target[2 * side + Math.floor(i / 2)];
      input.disabled = auto || (side === 1 && link.checked);
      if (i % 2 === 0 && document.activeElement === input && !input.disabled) return;
      if (Number(input.value) !== value || !input.value) input.value = value;
      if (i % 2) {
        const center = i === 1 ? 0 : 50;
        const fraction = i === 1 ? value : value / 3.6 + 50;
        input.style.setProperty("--start", Math.min(center, fraction) + "%");
        input.style.setProperty("--end", Math.max(center, fraction) + "%");
      }
    });
    const actual = sim.feedback.slice(2 * side);
    rpm.textContent = Math.round(actual[0] * 20);
    drawDial(canvas, actual[1], color);
    canvas.title = "反馈 " + actual[0] + "% / " + actual[1] + "°";
  }
}

const action = byId("action");
const groups = {A:"直航与变速", B:"回转", C:"组合操纵", D:"倒航与换向",
  E:"独立与差速", F:"横移与回转", G:"扫描与连续组合"};
for (const [prefix, label] of Object.entries(groups)) {
  const group = document.createElement("optgroup");
  group.label = prefix + " · " + label;
  for (const [id, plan] of Object.entries(TRIAL_PLANS)) {
    if (id[0] !== prefix) continue;
    const label = plan.description.split(/[；：]/)[0];
    group.append(new Option(id + "  " + (prefix === "B" ? label.split("→")[0] : label), id));
  }
  action.append(group);
}
action.value = "B03";
action.onchange = () => { action.title = TRIAL_PLANS[action.value].description; };
action.onchange();

byId("demo").onclick = () => {
  if (sim.plan) {
    sim.setTarget(ZERO);
    render();
  } else {
    sim.play(action.value);
    pause(false);
  }
};

// Show the intent of the active stage. The CSV keeps its exact catalog name.
function stageLabel([name, , pt, pa, st, sa]) {
  if (name === "baseline") return "静止基线";
  if (name.endsWith("prepare")) return "调整方位";
  if (name.endsWith("brake")) return "制动";
  if (name.endsWith("coast")) return "滑行";
  if (!pt && !st) return "恢复";
  if (name.startsWith("yaw")) return pa === 0 ? "顺时针回转" : "逆时针回转";
  if (pa !== sa) return "独立调角";
  if (pt !== st) return "差速推进";
  if (Math.abs(pa) === 180) return "倒航";
  if (Math.abs(pa) === 90) return pa < 0 ? "左移" : "右移";
  if (pa === 0) return "直航";
  return (Math.abs(pa) > 90 ? "倒航" : "") + (pa > 0 ? "左转" : "右转");
}

function updateDemo() {
  const auto = Boolean(sim.plan);
  action.disabled = auto;
  byId("stageInfo").hidden = !auto;
  byId("demo").querySelector("span").textContent = auto ? "中止" : "演示";
  buttonIcon("demo", auto ? "stop" : "play");
  if (auto) {
    const {id, index, ticks} = sim.plan;
    const seconds = Math.ceil((stageTicks(sim.stage) - ticks) / HZ);
    byId("stageInfo").textContent = id + " · " + (index + 1) + "/" +
      TRIAL_PLANS[id].stages.length + "　" + stageLabel(sim.stage) + "　" + seconds + " s";
  }
}

const topics = ["pose", "feedback", "command"].map((key, index) => {
  const row = document.createElement("label");
  row.className = "topic";
  const box = document.createElement("input");
  box.type = "checkbox";
  box.checked = true;
  box.disabled = index < 2;
  const count = document.createElement("span");
  row.append(box, TRIAL_TOPICS[key], count);
  byId("topics").append(row);
  return {box, count};
});

byId("recording").onclick = () => {
  if (sim.run?.active) {
    sim.stopRecording();
    notice("采集结束，可导出 CSV");
  } else {
    if (sim.run && !sim.run.exported && !confirm("新采集将覆盖上次未导出的记录，确定继续？")) return;
    sim.startRecording(topics[2].box.checked);
    if (paused) notice("已开始采集，仿真暂停中");
  }
  view.dirty = true;
  updateRecording();
};
byId("mark").onclick = () => {
  sim.mark();
  view.dirty = true;
  notice("已标记 #" + sim.run.marks.length + "　" + clock(sim.tick));
  updateRecording();
};
byId("download").onclick = () => {
  const blob = new Blob([sim.run.rows.join("\r\n") + "\r\n"], {type:"text/csv;charset=utf-8"});
  const anchor = document.createElement("a");
  anchor.download = sim.run.id + ".csv";
  anchor.href = URL.createObjectURL(blob);
  anchor.click();
  setTimeout(() => URL.revokeObjectURL(anchor.href), 10000);
  sim.run.exported = true;
};

function updateRecording() {
  const run = sim.run, active = Boolean(run?.active);
  const status = byId("recStatus");
  status.classList.toggle("active", active);
  status.textContent = !run ? "未采集" :
    (active ? (paused ? "采集暂停" : "采集中") : "已停止") + " · " + run.marks.length + " 标记";
  topics[2].box.disabled = active;
  topics.forEach(({count}, i) => {
    const samples = i < 2 ? run?.samples : run?.commands;
    count.textContent = (i < 2 ? "20" : "10") + " Hz" +
      (run ? " · " + samples + " 帧" : "");
  });
  byId("resetSim").disabled = active;
  byId("resetSim").title = active ? "请先停止采集" : "从静止状态重新开始";
  byId("mark").disabled = !active;
  byId("download").disabled = active || !run;
  byId("recording").classList.toggle("active", active);
  byId("recording").querySelector("span").textContent = active ? "停止采集" : "开始采集";
  buttonIcon("recording", active ? "stop" : "record");
}

const series = [...document.querySelectorAll(".series>div")];
function updateTelemetry() {
  for (const [i, key] of ["u", "v", "r", "yaw"].entries()) {
    const cell = series[i];
    // Tk shows the signed ROS yaw in degrees, including complete turns.
    let value = i >= 2 ? sim[key] * 180 / Math.PI : sim[key];
    if (i === 3 && !bridgeURL) value = (value % 360 + 360) % 360;
    const digits = bridgeURL ? 3 : i === 3 ? 1 : 2;
    cell.querySelector("b").textContent = (Math.abs(value) < .5 * 10 ** -digits ? 0 : value).toFixed(digits);
    const color = cell.style.getPropertyValue("--line");
    const {ctx, w, h} = prepareCanvas(cell.querySelector("canvas"));
    const data = sim.history.map(sample => sample[key]);
    const minRange = [.2, .04, .2 * RAD, 2 * RAD][i];
    const low = Math.min(...data, sim[key]), high = Math.max(...data, sim[key]);
    const range = Math.max(minRange, high - low);
    ctx.fillStyle = "#eaf0f4";
    for (const y of [3, h/2, h-3]) ctx.fillRect(0, y, w, 1);
    if (!data.length) continue;
    const graph = new Path2D();
    const dx = (w - 6) / (30 * HZ - 1);
    const pointX = index => w - 3 - dx * (bridgeURL ?
      sim.tick - sim.history[index].tick : data.length - 1 - index);
    let y;
    data.forEach((n, index) => {
      y = h/2 - (n - (low + high)/2) / range * (h - 12);
      graph.lineTo(pointX(index), y);
    });
    stroke(ctx, graph, color, 2);
    dot(ctx, w - 3, y, 3, color);
    graph.lineTo(w - 3, h);
    graph.lineTo(pointX(0), h);
    const fill = ctx.createLinearGradient(0, 0, 0, h);
    fill.addColorStop(0, color + "30");
    fill.addColorStop(1, color + "02");
    ctx.fillStyle = fill;
    ctx.fill(graph);
  }
}

function advance() {
  const plan = sim.plan;
  sim.step();
  if (plan && !sim.plan) notice(plan.id + " 演示完成，双机目标已归零");
  if (sim.run?.active && sim.run.samples >= HZ * 1800) {
    sim.stopRecording();
    notice("已采集 30 分钟，自动停止，请导出 CSV");
  }
}

function render() {
  if (bridgeURL) return renderBridge(sim);
  byId("clock").textContent = clock(sim.tick);
  byId("position").textContent = "X " + sim.x.toFixed(1) + " m   Y " + sim.y.toFixed(1) + " m";
  updateDemo();
  updateEngines();
  updateRecording();
  updateTelemetry();
}

let lastRender = 0, drawnTick = -1;
function frame(now) {
  if (!bridgeURL && !paused) {
    accumulator += Math.max(0, Math.min(250, now - previous)) * speed;
    while (accumulator >= 1000 / HZ) {
      advance();
      accumulator -= 1000 / HZ;
    }
  }
  previous = now;
  if ((!bridgeURL || sim.poseLive) && (drawnTick !== sim.tick || view.dirty)) {
    view.draw(sim, byId("trail").checked);
    drawnTick = sim.tick;
  }
  if (!paused && now - lastRender >= 100) {
    render();
    lastRender = now;
  }
  requestAnimationFrame(frame);
}
if (bridgeURL) {
  for (const field of document.querySelectorAll("button,input,select")) {
    if (field.closest(".offline-only, .topic")) field.disabled = true;
  }
  connectBridge(bridgeURL, sim);
}
render();
requestAnimationFrame(frame);
