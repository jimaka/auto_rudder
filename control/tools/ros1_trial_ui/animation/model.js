"use strict";

const HZ = 20;
const RAD = Math.PI / 180;
const ZERO = [0, 0, 0, 0];
const clamp = (value, min, max) => Math.max(min, Math.min(max, value));

// The ROS simulator compresses the trials for interface tests. Stretch the short
// stages for the animation, including stages with no minimum holding time.
function stageTicks(stage) {
  return Math.round(Math.max(4, 12 * stage[1]) * HZ);
}

class TrialSimulation {
  constructor() {
    this.tick = 0;
    this.x = this.y = this.yaw = this.u = this.v = this.r = 0;
    this.target = this.command = this.feedback = ZERO;
    this.plan = null;
    this.history = [];
    this.trail = [];
    this.markers = [];
    this.run = null;
  }

  setTarget(values) {
    if (this.plan) this.event("trial_sequence_cancel");
    this.plan = null;
    this.target = values.map((value, i) =>
      Math.round(i % 2 ? clamp(value, -180, 180) : clamp(value, 0, 100)));
  }

  play(id) {
    this.plan = {id, index: 0, ticks: 0};
    this.event("trial_sequence_start");
    this.beginStage();
  }

  get stage() {
    return this.plan && TRIAL_PLANS[this.plan.id].stages[this.plan.index];
  }

  beginStage() {
    this.plan.ticks = 0;
    this.target = this.stage.slice(2);
    this.event("trial_sequence_stage_start");
  }

  step() {
    // Latch a new command every other sample, as in the 10 Hz manual publisher.
    const commandFrame = this.tick % 2 === 0;
    if (commandFrame) this.command = this.target;
    this.tick++;
    this.feedback = this.command.map((value, i) => {
      const old = this.feedback[i];
      if (i % 2 === 0) return old + clamp(value - old, -50 / HZ, 50 / HZ);
      // Follow the shorter path across the ±180° seam.
      let delta = value - old;
      if (Math.abs(delta) > 180) delta -= Math.sign(delta) * 360;
      if (Math.abs(delta) <= 150 / HZ) return value;
      const angle = old + Math.sign(delta) * 150 / HZ;
      return Math.abs(angle) > 180 ? angle - Math.sign(angle) * 360 : angle;
    });
    this.move();
    if (this.run?.active) this.run.sample(this, commandFrame);
    this.history.push({u: this.u, v: this.v, r: this.r, yaw: this.yaw});
    if (this.history.length > 30 * HZ) this.history.shift();
    if (this.tick % 2 === 0) {
      this.trail.push({x: this.x, y: this.y, tick: this.tick});
      if (this.trail.length > 180 * HZ / 2) this.trail.shift();
    }
    if (this.plan && ++this.plan.ticks >= stageTicks(this.stage)) {
      if (this.plan.index + 1 < TRIAL_PLANS[this.plan.id].stages.length) {
        this.plan.index++;
        this.beginStage();
      } else {
        this.event("trial_sequence_complete");
        this.plan = null;
        this.target = ZERO;
      }
    }
  }

  move() {
    // Illustrative first-order response. Positive azimuth steers the stern
    // towards starboard. Pure lateral commands are decoupled from yaw (F01/02).
    const [pt, pa, st, sa] = this.feedback;
    const px = pt * Math.cos(pa * RAD), sx = st * Math.cos(sa * RAD);
    const py = -pt * Math.sin(pa * RAD), sy = -st * Math.sin(sa * RAD);
    const steer = -py * Math.abs(Math.cos(pa * RAD)) - sy * Math.abs(Math.cos(sa * RAD));
    const turn = clamp(0.18 * steer + 0.24 * (sx - px), -14, 14) * RAD;
    this.u += (0.034 * (px + sx) - this.u) / (2 * HZ);
    this.v += (0.011 * (py + sy) - this.v) / (1.3 * HZ);
    this.r += (turn - this.r) / (1.5 * HZ);
    const mid = this.yaw + this.r / (2 * HZ);
    this.x += (this.u * Math.cos(mid) - this.v * Math.sin(mid)) / HZ;
    this.y += (this.u * Math.sin(mid) + this.v * Math.cos(mid)) / HZ;
    this.yaw += this.r / HZ;
  }

  event(name) {
    if (this.run?.active) this.run.event(this, name);
  }

  startRecording(includeCommand) {
    this.run = new Recording(includeCommand);
    this.markers = this.run.marks;
    this.event("run_start");
  }

  stopRecording() {
    this.event("run_end");
    this.run.active = false;
  }

  mark() {
    if (!this.run?.active) return;
    this.run.marks.push({x: this.x, y: this.y, tick: this.tick});
    this.event("custom_" + this.run.marks.length);
  }
}

// A wide sample row keeps pose and feedback together. Command columns are
// empty between 10 Hz ticks. Events have their own rows, even while paused.
class Recording {
  constructor(includeCommand) {
    this.active = true;
    this.includeCommand = includeCommand;
    this.id = "SIM_" + new Date().toISOString().replace(/\D/g, "");
    this.samples = this.commands = 0;
    this.marks = [];
    const fields = ["port_thruster_throttle", "port_thruster_angle",
      "starboard_thruster_throttle", "starboard_thruster_angle"];
    this.header = ["run_id", "t_s", "action_id", "stage", "event",
      "x_m", "y_m", "yaw_rad", "u_mps", "v_mps", "r_radps", ...fields,
      "port_thruster_rpm", "starboard_thruster_rpm"];
    if (includeCommand) this.header.push(...fields.map(k => "cmd_" + k));
    this.rows = [this.header.join(",")];
  }

  append(sim, event, data) {
    const row = [this.id, (sim.tick / HZ).toFixed(2), sim.plan?.id || "manual",
      sim.stage?.[0] || "", event, ...data];
    row.length = this.header.length;
    this.rows.push(row.join(","));
  }

  event(sim, name) {
    this.append(sim, name, [sim.x.toFixed(6), sim.y.toFixed(6)]);
  }

  sample(sim, commandFrame) {
    const data = [sim.x, sim.y, sim.yaw, sim.u, sim.v, sim.r].map(n => n.toFixed(6));
    data.push(...sim.feedback, Math.round(sim.feedback[0] * 20), Math.round(sim.feedback[2] * 20));
    if (commandFrame && this.includeCommand) {
      data.push(...sim.command);
      this.commands++;
    }
    this.append(sim, "", data);
    this.samples++;
  }
}
