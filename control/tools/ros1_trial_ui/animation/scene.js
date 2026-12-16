"use strict";

const circle = Math.PI * 2;

function prepareCanvas(canvas) {
  const w = canvas.clientWidth, h = canvas.clientHeight;
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  if (canvas.width !== Math.round(w * dpr) || canvas.height !== Math.round(h * dpr)) {
    canvas.width = Math.round(w * dpr);
    canvas.height = Math.round(h * dpr);
  }
  const ctx = canvas.getContext("2d");
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, w, h);
  return {ctx, w, h};
}

function dot(ctx, x, y, radius, color) {
  ctx.fillStyle = color;
  ctx.beginPath();
  ctx.arc(x, y, radius, 0, circle);
  ctx.fill();
}

function stroke(ctx, path, color, width = 1) {
  ctx.strokeStyle = color;
  ctx.lineWidth = width;
  ctx.stroke(path);
}

// Cache a seamless, fictional bathymetric chart. World coordinates are in
// meters, with 8 texture pixels per meter. The chart never supplies telemetry.
function makeWater() {
  const canvas = document.createElement("canvas");
  const w = canvas.width = 1600, h = canvas.height = 1120;
  const ctx = canvas.getContext("2d");
  ctx.fillStyle = "#0c3651";
  ctx.fillRect(0, 0, w, h);
  for (const [cx, cy, a, b] of [[20,85,570,360], [1150,850,625,415], [1470,185,185,120]]) {
    for (let k = 0; k < 9; k++) {
      const path = new Path2D();
      for (let j = 0; j <= 240; j++) {
        const t = j * circle / 240;
        const wave = 1 + .1 * Math.sin(4 * t + cx) + .04 * Math.sin(8 * t + 0.2 * k)
          + .03 * Math.cos(13 * t) + .018 * Math.sin(19 * t);
        const r = (1 - k * .099) * wave;
        path.lineTo(cx + a * r * Math.cos(t), cy + b * r * Math.sin(t));
      }
      path.closePath();
      ctx.fillStyle = "#23a3ab12";
      for (const dx of [-w, 0, w]) for (const dy of [-h, 0, h]) {
        ctx.setTransform(1, 0, 0, 1, dx, dy);
        ctx.fill(path);
        stroke(ctx, path, "#79e2e82c", 1.2);
      }
      ctx.resetTransform();
    }
  }
  // Seeded, sparse soundings and wind ripples, fixed to the chart.
  let seed = 27;
  const rand = () => (seed = seed * 16807 % 2147483647) / 2147483647;
  for (let i = 0; i < 12000; i++) {
    ctx.fillStyle = i % 2 ? "#75c4d715" : "#031b361f";
    ctx.fillRect(rand() * w, rand() * h, rand() * 11 + 1, rand() + .4);
  }
  ctx.font = "italic 13px monospace";
  ctx.fillStyle = "#b8e8fa60";
  for (let x = 0; x < w; x += 200) for (let y = 0; y < h; y += 160) {
    ctx.fillText((8 + rand() * 15).toFixed(1), x + 30 + rand() * 120, y + 30 + rand() * 90);
  }
  return canvas;
}

function drawShip(ctx) {
  // Local coordinates: bow at the top, port on the left.
  function fill(d, color, edge, width = 1) {
    const path = new Path2D(d);
    ctx.fillStyle = color;
    ctx.fill(path);
    if (edge) stroke(ctx, path, edge, width);
  }
  function rect(x, y, w, h, color) {
    ctx.fillStyle = color;
    ctx.fillRect(x, y, w, h);
  }
  ctx.save();
  ctx.shadowColor = "#011425cc";
  ctx.shadowBlur = 8;
  ctx.shadowOffsetY = 5;
  const hull = "M0 -83 Q19 -67 19 -39 V65 Q18 74 12 74 H-12 Q-18 74 -19 65 V-39 Q-19 -67 0 -83Z";
  fill(hull, "#102a39", "#071e32", 3);
  ctx.restore();
  fill(hull, "#b94e2c", "#e99c67", 1);
  fill("M0 -80 Q17 -64 17 -39 V65 Q16 71 11 71 H-11 Q-16 71 -17 65 V-39 Q-17 -64 0 -80",
    "#456272", "#cedde0", 1.8);
  fill("M-13 -49 Q-9 -68 0 -77 Q9 -68 13 -49Z", "#aebdc0");
  dot(ctx, 0, -65, 2, "#273d4a");
  rect(-9, -57, 18, 2, "#eaf2ed");
  for (const x of [-12, 12]) {
    for (const y of [-46, -19, 8, 35, 65]) dot(ctx, x, y, 1.6, "#e2f1ee");
  }
  for (let y = -44; y <= 10; y += 27) {
    rect(-14, y, 28, 25, "#273f4d");
    rect(-13, y, 26, 23, "#ad4820");
    rect(-13, y, 24, 21, "#e27636");
    for (let x = -11; x <= 10; x += 4) {
      rect(x, y + 1, 1.8, 19, "#bc5325");
      rect(x - 1, y + 1, 1.2, 19, "#ffa459");
    }
    rect(-13, y, 26, 1.5, "#ffc28e");
  }
  rect(-14, 39, 28, 24, "#172e42");
  rect(-12, 40, 24, 21, "#d3e1e7");
  rect(-16, 38, 32, 12, "#f6f8ed");
  rect(-14, 39, 28, 4, "#1b475e");
  for (let x = -10; x < 13; x += 5) rect(x, 39, 1, 4, "#ebf6fa");
  rect(-7, 45, 14, 8, "#adc1c7");
  rect(-6, 44, 12, 7, "white");
  dot(ctx, 0, 47, 2.5, "#344a58");
  rect(-4, 54, 8, 9, "#ea702e");
  rect(-3, 56, 6, 6, "#182f42");
  for (const side of [-1, 1]) {
    rect(side * 12 - 1.5, 52, 3, 7, "#f7a351");
    dot(ctx, side * 17, 44, 2.4, side < 0 ? "#ff565c" : "#31ecaf");
  }
}

function drawWake(ctx, sim, time) {
  const speed = Math.min(1, Math.hypot(sim.u, sim.v) / 2.8);
  if (speed < .01) return;
  ctx.save();
  ctx.globalAlpha = speed;
  ctx.rotate(-Math.atan2(sim.v, sim.u));
  for (const side of [-1, 1]) {
    ctx.save();
    ctx.scale(side, 1);
    const foam = ctx.createLinearGradient(0, -79, 0, 174);
    foam.addColorStop(0, "#f0ffffeb");
    foam.addColorStop(.36, "#bbfaff59");
    foam.addColorStop(1, "#bbfaff00");
    stroke(ctx, new Path2D("M1 -80Q23 -61 23 -23Q31 47 72 178"), foam, 2.1);
    stroke(ctx, new Path2D("M6 -77Q24 -57 30 -19T84 182"), foam, 1.15);
    for (let i = 0; i < 240; i++) {
      const fraction = (i * .618 + time * (.17 + .06 * speed)) % 1;
      const spread = Math.sin(i * 78 + side * 11);
      const center = i % 3;
      const x = center ? 10 + 4 * fraction + spread * (6 + 13 * fraction)
        : 20 + 50 * fraction * fraction + spread * 5;
      const y = center ? 66 + fraction * 120 : -52 + fraction * 226;
      ctx.fillStyle = "rgba(207,255,255," + .62 * (1 - fraction) ** 2 + ")";
      ctx.fillRect(x, y, 1.1 + fraction, 2 + spread);
    }
    ctx.restore();
  }
  ctx.restore();
}

function compass(ctx, x, y, yaw) {
  ctx.save();
  ctx.translate(x, y);
  dot(ctx, 0, 0, 34, "#08243788");
  for (let i = 0; i < 32; i++) {
    ctx.fillStyle = i % 8 ? "#a2d0e28f" : "#e1f4ff";
    ctx.fillRect(-.65, -33, 1.3, i % 8 ? 3 : 6);
    ctx.rotate(circle / 32);
  }
  ctx.textAlign = "center";
  ctx.font = "bold 12px system-ui";
  ctx.fillStyle = "#e1f4ff";
  ctx.fillText("N", 0, -39);
  ctx.rotate(Math.PI / 2 - yaw);
  ctx.fillStyle = "#61ecda";
  ctx.fill(new Path2D("M0 -23L8 6L0 2L-8 6Z"));
  ctx.fillStyle = "#e6f3fe88";
  ctx.fill(new Path2D("M0 23L5 8L0 6L-5 8Z"));
  ctx.restore();
}

class SeaView {
  constructor(canvas) {
    this.canvas = canvas;
    this.water = makeWater();
    new ResizeObserver(() => { this.dirty = true; }).observe(canvas);
    this.reset();
    let drag;
    canvas.onpointerdown = e => {
      canvas.setPointerCapture(e.pointerId);
      drag = [e.clientX, e.clientY];
    };
    canvas.onpointermove = e => {
      if (!drag) return;
      this.center = [this.cx - (e.clientX - drag[0]) / this.scale,
        this.cy + (e.clientY - drag[1]) / this.scale];
      [this.cx, this.cy] = this.center;
      this.dirty = true;
      drag = [e.clientX, e.clientY];
    };
    canvas.onlostpointercapture = () => { drag = null; };
    canvas.onwheel = e => {
      e.preventDefault();
      this.zoom(e.deltaY < 0 ? 1.2 : 1 / 1.2);
    };
  }

  zoom(factor) {
    this.scale = clamp(this.scale * factor, 1, 32);
    this.dirty = true;
  }

  reset() {
    this.center = null;
    this.scale = window.innerWidth < 740 ? 5 : 7;
    this.dirty = true;
  }

  draw(sim, showTrail) {
    this.dirty = false;
    const {ctx, w, h} = prepareCanvas(this.canvas);
    const scale = this.scale;
    [this.cx, this.cy] = this.center || [sim.x, sim.y];
    const ox = w / 2 - this.cx * scale, oy = h / 2 + this.cy * scale;
    const time = sim.tick / HZ;
    const X = x => ox + x * scale, Y = y => oy - y * scale;
    ctx.save();
    ctx.translate(ox, oy);
    ctx.scale(scale / 8, scale / 8);
    ctx.translate(-240, -430);
    ctx.fillStyle = ctx.createPattern(this.water, "repeat");
    ctx.fillRect(-ox * 8 / scale + 240, -oy * 8 / scale + 430, w * 8 / scale, h * 8 / scale);
    ctx.restore();

    const meters = [2, 5, 10, 20, 50, 100].find(d => d * scale >= 52);
    const grid = meters * scale;
    ctx.fillStyle = "#a8e1f21a";
    for (let x = ox % grid; x <= w; x += grid) ctx.fillRect(x, 0, 1, h);
    for (let y = oy % grid; y <= h; y += grid) ctx.fillRect(0, y, w, 1);
    // Paired floating channel marks. Fixed ENU positions, blinking lights.
    for (let i = Math.floor(-ox / scale / 80); i <= (w - ox) / scale / 80; i++) {
      for (let j = Math.floor((oy - h) / scale / 80); j <= oy / scale / 80; j++) {
        for (const port of [true, false]) {
          const x = X(i * 80 + (port ? 21 : 76)), y = Y(j * 80 + (port ? 18 : 73));
          const color = port ? "#ff8977" : "#55edd2";
          dot(ctx, x, y, 10 + 2 * Math.sin(time * 2), color + "24");
          dot(ctx, x, y, 4, "#082033");
          dot(ctx, x, y, 2.8, Math.sin(time * 3) > .6 ? "#ffffff" : color);
          ctx.fillStyle = color;
          ctx.fillRect(x - 1, y - 10, 2, 6);
        }
      }
    }
    if (showTrail && sim.trail.length) {
      const path = new Path2D();
      for (const point of sim.trail) path.lineTo(X(point.x), Y(point.y));
      path.lineTo(X(sim.x), Y(sim.y));
      stroke(ctx, path, "#35d5dd30", 7);
      stroke(ctx, path, "#52e9df", 2.3);
      for (const point of sim.trail) {
        if (point.tick % (5 * HZ) === 0) dot(ctx, X(point.x), Y(point.y), 3, "#b7fcf5");
      }
    }

    ctx.save();
    ctx.translate(X(sim.x), Y(sim.y));
    ctx.rotate(Math.PI / 2 - sim.yaw);
    const size = clamp(Math.min(w, h) / 445, .67, 1.22) * clamp(Math.sqrt(scale / 8), .5, 1.35);
    ctx.scale(size, size);
    const ahead = new Path2D("M0 -88V-171");
    ctx.setLineDash([6, 5]);
    stroke(ctx, ahead, "#c5fffbcc", 1.6);
    ctx.setLineDash([]);
    stroke(ctx, new Path2D("M-5 -167L0 -176L5 -167"), "#baf9f5", 1.7);
    drawWake(ctx, sim, time);
    drawShip(ctx);
    ctx.restore();

    if (showTrail) {
      for (const [index, mark] of sim.markers.entries()) {
        if (sim.tick - mark.tick > 180 * HZ) continue;
        const x = X(mark.x), y = Y(mark.y);
        dot(ctx, x, y, 6, "#122c41");
        dot(ctx, x, y, 4, "#ffd175");
        ctx.font = "600 13px system-ui";
        ctx.strokeStyle = "#122c41";
        ctx.lineWidth = 3;
        ctx.strokeText("#" + (index + 1), x + 6, y - 6);
        ctx.fillText("#" + (index + 1), x + 6, y - 6);
      }
    }
    compass(ctx, w - 57, 67, sim.yaw);
    ctx.fillStyle = "#d4e7ed";
    ctx.font = "12px monospace";
    ctx.fillText(meters + " m", 22, h - 35);
    stroke(ctx, new Path2D("M22 " + (h-30) + "v6h" + grid + "v-6"), "#d4e7ed", 1.6);
  }
}
