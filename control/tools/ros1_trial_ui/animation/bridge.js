"use strict";

// Only a bridge-served HTTP page can enter live mode. Local files and ordinary
// static previews must not discover, connect to, or publish to a ROS network.
function bridgeEndpoint(href) {
  const page = new URL(href);
  if (!["http:", "https:"].includes(page.protocol) || page.searchParams.get("bridge") !== "1") return null;
  const endpoint = new URL("ws", page);
  endpoint.protocol = page.protocol === "https:" ? "wss:" : "ws:";
  return endpoint.href;
}

// No dynamics or local clock in this view. Only incoming frames can move it.
class BridgeState {
  constructor() {
    this.status = "connecting";
    this.trail = [];
    this.history = [];
    this.markers = [];
  }

  accept(frame) {
    const tuple = (a, n) => Array.isArray(a) && a.length === n && a.every(Number.isFinite);
    if (frame?.type !== "state" || typeof frame.session !== "string" || !frame.session ||
        !Number.isSafeInteger(frame.tick) ||
        frame.tick < 0 || !["simulation", "monitor"].includes(frame.mode)) {
      this.status = "invalid";
      return false;
    }
    if (frame.session === this.packet?.session && frame.tick <= this.packet.tick) return false;
    const gap = this.status !== "live" || frame.session !== this.packet?.session ||
      frame.tick - this.tick > HZ;
    this.packet = frame;
    if (frame.valid !== true || !tuple([frame.x, frame.y, frame.yaw, frame.u, frame.v, frame.r], 6) ||
        Math.abs(frame.x) > 1e10 || Math.abs(frame.y) > 1e10 ||
        !tuple(frame.feedback, 4) || !tuple(frame.rpm, 2) ||
        !(frame.command === null || tuple(frame.command, 4))) {
      this.status = "invalid";
      return true;
    }
    if (gap) {
      this.trail.length = 0;
      this.history.length = 0;
    }
    const {tick, x, y, yaw, u, v, r, feedback, rpm, command} = frame;
    Object.assign(this, {tick, x, y, yaw, u, v, r, feedback, rpm, command});
    this.status = "live";
    this.history.push({tick, u, v, r, yaw});
    while (tick - this.history[0].tick >= 30 * HZ) this.history.shift();
    if (!this.trail.length || tick - this.trail[this.trail.length-1].tick >= 2) {
      this.trail.push({tick, x, y});
      while (tick - this.trail[0].tick >= 180 * HZ) this.trail.shift();
    }
    this.markers = Array.isArray(frame.marks) ?
      frame.marks.filter(m => m && tuple([m.x, m.y, m.tick], 3)) : [];
    return true;
  }
}

function connectBridge(endpoint, state) {
  function reconnect() {
    state.status = "disconnected";
    setTimeout(open, 1200);
  }
  function open() {
    let socket;
    try {
      socket = new WebSocket(endpoint);
    } catch {
      reconnect();
      return;
    }
    let last = performance.now();
    const watchdog = setInterval(() => {
      const age = performance.now() - last;
      if (age > 1500) state.status = "stale";
      if (age > 5000) socket.close();
    }, 500);
    socket.onmessage = message => {
      try {
        if (state.accept(JSON.parse(message.data))) last = performance.now();
      } catch {
        state.status = "invalid";
      }
    };
    socket.onclose = () => {
      clearInterval(watchdog);
      reconnect();
    };
  }
  open();
}

function renderBridge(state) {
  const live = state.status === "live";
  const labels = {
    connecting: ["连接中", "等待桥接数据"],
    live: ["已连接", ""],
    invalid: ["反馈失效", "定位或推进器反馈缺失，等待有效数据"],
    stale: ["数据超时", "未收到新数据，画面已冻结"],
    disconnected: ["连接中断", "正在重新连接桥接程序"]
  };
  const [label, warning] = labels[state.status];
  const packet = state.packet;
  document.body.classList.toggle("live", live);
  byId("status").dataset.connection = state.status;
  byId("mode").textContent = label;
  byId("bridgeMode").textContent = !packet ? "ROS1 只读" :
    packet.mode === "simulation" ? "ROS1 闭环仿真" : "ROS1 只读监视";
  byId("clock").textContent = live ? clock(state.tick) : "--:--:--.--";
  byId("position").textContent = live ?
    "X " + state.x.toFixed(1) + " m   Y " + state.y.toFixed(1) + " m" : "";
  byId("stageInfo").hidden = live;
  byId("stageInfo").textContent = warning;

  const connected = live || state.status === "invalid";
  const meta = connected ? packet : null;
  for (const [id, key] of Object.entries({
    runId: "run_id", actionId: "action_id", segmentId: "segment_id",
    stageName: "stage", eventName: "event"
  })) {
    byId(id).textContent = meta?.[key] || "—";
  }
  byId("recStatus").textContent = !meta ? "采集状态未知" : meta.recording ? "采集中" : "未采集";
  byId("recStatus").classList.toggle("active", Boolean(meta?.recording));
  ["pose", "feedback", "command"].forEach((key, i) => {
    const count = meta?.counts?.[key];
    topics[i].count.textContent = Number.isSafeInteger(count) ? count + " 帧" : "—";
  });

  const current = live && state.command && !packet.command_stale;
  const expired = live && packet.command_stale && state.command?.some(value => value !== 0);
  const status = byId("commandState");
  status.textContent = !live ? "等待反馈" : current ? "指令正常" :
    expired ? (packet.mode === "simulation" ? "超时，模拟目标归零" : "指令超时") : "等待指令";
  status.classList.toggle("warning", Boolean(expired));
  for (const [side, engine] of engines.entries()) {
    const {canvas, rpm, color, cells} = engine;
    rpm.textContent = live ? state.rpm[side] : "—";
    if (live) drawDial(canvas, state.feedback[side * 2 + 1], color);
    ["%", "°"].forEach((unit, i) => {
      const index = side * 2 + i;
      cells[i * 2].textContent = current ? state.command[index] + unit : "—";
      cells[i * 2 + 1].textContent = live ? state.feedback[index].toFixed(1) + unit : "—";
    });
  }
  if (live) updateTelemetry();
  else for (const cell of series) cell.querySelector("b").textContent = "—";
}
