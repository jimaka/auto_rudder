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

  get connected() {
    return this.status === "live" || this.status === "invalid";
  }

  get poseLive() {
    return this.connected && this.poseValid;
  }

  accept(frame) {
    const tuple = (a, n) => Array.isArray(a) && a.length === n && a.every(Number.isFinite);
    if (frame?.type !== "state" || typeof frame.session !== "string" || !frame.session ||
        !Number.isSafeInteger(frame.tick) ||
        frame.tick < 0 || !["simulation", "monitor"].includes(frame.mode)) {
      this.status = "malformed";
      return false;
    }
    if (frame.session === this.packet?.session && frame.tick <= this.packet.tick) return false;
    const gap = !this.poseLive || frame.session !== this.packet?.session ||
      frame.tick - this.tick > HZ;
    this.packet = frame;
    const {tick, x, y, yaw, u, v, r, feedback, rpm, command} = frame;
    const poseOk = tuple([x, y, yaw, u, v, r], 6) && Math.abs(x) <= 1e10 && Math.abs(y) <= 1e10;
    const feedbackOk = tuple(feedback, 4) && tuple(rpm, 2);
    // Older bridges only report freshness for the whole pose/feedback pair.
    const pairOk = frame.valid === true && poseOk && feedbackOk;
    this.poseValid = poseOk && (frame.pose_valid ?? pairOk) === true;
    this.feedbackValid = feedbackOk && (frame.feedback_valid ?? pairOk) === true;
    this.feedback = this.feedbackValid ? feedback : null;
    this.rpm = this.feedbackValid ? rpm : null;
    this.command = tuple(command, 4) ? command : null;
    this.status = this.poseValid && this.feedbackValid ? "live" : "invalid";
    if (!this.poseValid) return true;
    if (gap) {
      this.trail.length = 0;
      this.history.length = 0;
    }
    Object.assign(this, {tick, x, y, yaw, u, v, r});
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
        state.status = "malformed";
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
  const packet = state.packet;
  const meta = state.connected ? packet : null;
  const feedbackLive = state.connected && state.feedbackValid;
  const current = meta && state.command && !meta.command_stale;
  const expired = meta?.command_stale && state.command?.some(value => value !== 0);
  const rejected = meta && !state.command && (meta.command !== null || meta.counts?.command > 0);
  const simulation = meta?.mode === "simulation";
  const reconnect = "正在自动重连。若已重启仿真，请打开终端本次打印的 BRIDGE_URL。";
  const labels = {
    connecting: ["连接中", "等待桥接数据"],
    live: ["已连接", ""],
    invalid: ["反馈失效", state.poseLive ? "推进器反馈缺失或超时" :
      feedbackLive ? "定位缺失或超时，船位已冻结" : "定位和推进器反馈均缺失或超时"],
    malformed: ["数据异常", "桥接数据格式无效，等待有效数据"],
    stale: ["数据超时", "未收到新数据，画面已冻结。" + reconnect],
    disconnected: [packet ? "连接中断" : "连接失败", reconnect]
  };
  const [label, warning] = labels[state.status];
  let hint = warning;
  if (!warning && simulation) {
    if (expired) hint = "超过 0.5 秒未收到新指令，模拟双机目标已归零。";
    else if (rejected) hint = "收到无效指令，模拟双机目标已归零。";
    else if (!state.command) {
      hint = "网页只读。请在【隔离仿真】Tk 采集台的“控制输出”中设置油门，点击“启用手动输出”。";
    }
  }
  document.body.classList.toggle("live", state.status === "live");
  document.body.classList.toggle("pose-live", state.poseLive);
  document.body.classList.toggle("feedback-live", feedbackLive);
  byId("status").dataset.connection = state.status;
  byId("mode").textContent = label;
  byId("bridgeMode").textContent = !packet ? "ROS1 只读" :
    packet.mode === "simulation" ? "ROS1 闭环仿真" : "ROS1 只读监视";
  byId("clock").textContent = meta ? clock(meta.tick) : "--:--:--.--";
  byId("position").textContent = state.poseLive ?
    "X " + state.x.toFixed(1) + " m   Y " + state.y.toFixed(1) + " m" : "";
  byId("stageInfo").hidden = !hint;
  byId("stageInfo").textContent = hint;
  byId("stageInfo").classList.toggle("warning", Boolean(expired || rejected));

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

  const status = byId("commandState");
  status.textContent = !meta ? "等待连接" : current ? "指令正常" :
    rejected ? "指令无效" : expired ? (simulation ? "超时，模拟目标归零" : "指令超时") : "等待指令";
  status.classList.toggle("warning", Boolean(expired || rejected));
  for (const [side, engine] of engines.entries()) {
    const {canvas, rpm, color, cells} = engine;
    rpm.textContent = feedbackLive ? state.rpm[side] : "—";
    if (feedbackLive) drawDial(canvas, state.feedback[side * 2 + 1], color);
    ["%", "°"].forEach((unit, i) => {
      const index = side * 2 + i;
      cells[i * 2].textContent = current ? state.command[index] + unit : "—";
      cells[i * 2 + 1].textContent = feedbackLive ? state.feedback[index].toFixed(1) + unit : "—";
    });
  }
  if (state.poseLive) updateTelemetry();
  else for (const cell of series) cell.querySelector("b").textContent = "—";
}
