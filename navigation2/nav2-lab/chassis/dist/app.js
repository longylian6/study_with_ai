'use strict';

const $ = s => document.querySelector(s);
const $$ = s => Array.prototype.slice.call(document.querySelectorAll(s));
const K = ChassisKinematics;
const M = ChassisModels;
const P = Object.assign({}, K.DEFAULTS);
const DT = 1 / P.controlFrequency;

const state = {
  modelId: 'four_wheel_steer',
  direction: 'inverse',
  cmd: {vx: 0.5, vy: 0, omega: 0},
  fb: {},
  policy: 'continuous',
  quantize: false,
  pose: {x: 0, y: 0, yaw: 0},
  trail: [{x: 0, y: 0}],
  elapsed: 0,
  playing: false,
  timer: null,
  frame: 0
};

const model = () => M.byId(state.modelId);

/* ---------------- 数值格式 ---------------- */
const fx = M.fx;
const sgn = M.sgn;
const deg = M.deg;
const degT = M.degT;

const mathBlock = latex => `<div class="math-block">$$${latex}$$</div>`;

/* 渲染容器内的 $...$ / $$...$$；KaTeX 没加载成功时就保持原文 */
function renderMath(root) {
  if (typeof renderMathInElement !== 'function') return;
  renderMathInElement(root, {
    delimiters: [
      {left: '$$', right: '$$', display: true},
      {left: '$', right: '$', display: false}
    ],
    throwOnError: false,
    strict: false
  });
}

/* ---------------- 画布 ---------------- */
const stage = $('#stage');
const sctx = stage.getContext('2d');
const SW = stage.width;
const SH = stage.height;
const SCALE = 560;              // px / m
const CX = SW / 2;
const CY = SH / 2;
const VS = 200;                 // px / (m/s)
let OFF = {x: 0, y: 0};         // 部分底盘（阿克曼）base_link 不在几何中心
const PX = x => CX + (x + OFF.x) * SCALE;
const PY = y => CY - (y + OFF.y) * SCALE;

const track = $('#track');
const tctx = track.getContext('2d');

function arrow(ctx, x0, y0, x1, y1, color, width = 2.4, dash = null, head = 9) {
  const dx = x1 - x0;
  const dy = y1 - y0;
  const len = Math.hypot(dx, dy);
  if (len < 2) return;
  const a = Math.atan2(dy, dx);
  const h = Math.min(head, len * 0.5);
  ctx.save();
  ctx.strokeStyle = color;
  ctx.fillStyle = color;
  ctx.lineWidth = width;
  ctx.setLineDash(dash || []);
  ctx.beginPath();
  ctx.moveTo(x0, y0);
  ctx.lineTo(x1 - Math.cos(a) * h * 0.85, y1 - Math.sin(a) * h * 0.85);
  ctx.stroke();
  ctx.setLineDash([]);
  ctx.beginPath();
  ctx.moveTo(x1, y1);
  ctx.lineTo(x1 - Math.cos(a - 0.4) * h, y1 - Math.sin(a - 0.4) * h);
  ctx.lineTo(x1 - Math.cos(a + 0.4) * h, y1 - Math.sin(a + 0.4) * h);
  ctx.closePath();
  ctx.fill();
  ctx.restore();
}

function text(ctx, str, x, y, color, align = 'center', font = '15px monospace') {
  ctx.save();
  ctx.fillStyle = color;
  ctx.font = font;
  ctx.textAlign = align;
  ctx.textBaseline = 'middle';
  ctx.lineWidth = 3;
  ctx.strokeStyle = 'rgba(247,249,252,.92)';
  ctx.strokeText(str, x, y);
  ctx.fillText(str, x, y);
  ctx.restore();
}

function roundRect(ctx, x, y, w, h, r) {
  ctx.beginPath();
  ctx.moveTo(x + r, y);
  ctx.arcTo(x + w, y, x + w, y + h, r);
  ctx.arcTo(x + w, y + h, x, y + h, r);
  ctx.arcTo(x, y + h, x, y, r);
  ctx.arcTo(x, y, x + w, y, r);
  ctx.closePath();
}

function drawBackground(ctx, w, h, px, py, minor, major, rangeX, rangeY) {
  ctx.fillStyle = '#f7f9fc';
  ctx.fillRect(0, 0, w, h);
  const every = Math.max(1, Math.round(major / minor));
  ctx.lineWidth = 1;
  for (let i = Math.ceil(rangeX[0] / minor); i * minor <= rangeX[1]; i += 1) {
    const x = px(i * minor);
    ctx.strokeStyle = i % every === 0 ? 'rgba(60,80,110,.14)' : 'rgba(60,80,110,.06)';
    ctx.beginPath();
    ctx.moveTo(x, 0);
    ctx.lineTo(x, h);
    ctx.stroke();
  }
  for (let j = Math.ceil(rangeY[0] / minor); j * minor <= rangeY[1]; j += 1) {
    const y = py(j * minor);
    ctx.strokeStyle = j % every === 0 ? 'rgba(60,80,110,.14)' : 'rgba(60,80,110,.06)';
    ctx.beginPath();
    ctx.moveTo(0, y);
    ctx.lineTo(w, y);
    ctx.stroke();
  }
}

/* 轮子本体：kind = fixed / steer / mecanum / caster */
function drawWheel(ctx, x, y, angle, beta, kind) {
  if (kind === 'caster') {
    ctx.save();
    ctx.beginPath();
    ctx.arc(PX(x), PY(y), 0.022 * SCALE, 0, Math.PI * 2);
    ctx.fillStyle = 'rgba(91,101,120,.18)';
    ctx.fill();
    ctx.strokeStyle = 'rgba(71,85,105,.6)';
    ctx.lineWidth = 1.4;
    ctx.stroke();
    ctx.restore();
    return;
  }
  const halfLen = P.wheelRadius * SCALE;
  const halfWid = 0.026 * SCALE;
  ctx.save();
  ctx.translate(PX(x), PY(y));
  ctx.rotate(-(angle || 0));
  roundRect(ctx, -halfLen, -halfWid, halfLen * 2, halfWid * 2, 5);
  ctx.fillStyle = '#33465f';
  ctx.fill();
  ctx.strokeStyle = '#172033';
  ctx.lineWidth = 1.6;
  ctx.stroke();
  if (kind === 'mecanum') {
    /* 辊子：与轮面成 45°，画三条斜纹表示辊子轴方向 */
    ctx.strokeStyle = '#b45309';
    ctx.lineWidth = 1.5;
    const bStep = halfLen * 0.55;
    for (const dx of [-bStep, 0, bStep]) {
      const dir = Math.sign(Math.sin(beta)) || 1;
      ctx.beginPath();
      ctx.moveTo(dx - halfWid * dir * 0.9, -halfWid + 2);
      ctx.lineTo(dx + halfWid * dir * 0.9, halfWid - 2);
      ctx.stroke();
    }
  } else {
    ctx.strokeStyle = 'rgba(51,70,95,.35)';
    ctx.lineWidth = 1;
    for (const dx of [-10, 0, 10]) {
      ctx.beginPath();
      ctx.moveTo(dx, -halfWid + 2);
      ctx.lineTo(dx, halfWid - 2);
      ctx.stroke();
    }
  }
  ctx.restore();
}

/* 车身轮廓：按轮子外包围盒画 */
function drawChassis(ctx, layout) {
  const xs = layout.map(w => w.x);
  const ys = layout.map(w => w.y);
  const x0 = PX(Math.min.apply(null, xs) - 0.05);
  const x1 = PX(Math.max.apply(null, xs) + 0.05);
  const y0 = PY(Math.max.apply(null, ys) + 0.05);
  const y1 = PY(Math.min.apply(null, ys) - 0.05);
  ctx.save();
  roundRect(ctx, x0, y0, x1 - x0, y1 - y0, 14);
  ctx.fillStyle = 'rgba(36,87,167,.08)';
  ctx.fill();
  ctx.strokeStyle = '#475569';
  ctx.lineWidth = 1.5;
  ctx.stroke();
  ctx.beginPath();
  ctx.moveTo(x1 - 8, y0 + (y1 - y0) / 2 - 10);
  ctx.lineTo(x1 + 12, y0 + (y1 - y0) / 2);
  ctx.lineTo(x1 - 8, y0 + (y1 - y0) / 2 + 10);
  ctx.closePath();
  ctx.fillStyle = '#475569';
  ctx.fill();
  ctx.restore();
  text(ctx, 'base_link', CX, CY + 1, 'rgba(91,101,120,.8)', 'center', '14px monospace');
}

function drawIcr(ctx, icr, layout) {
  if (!icr) return;
  if (Math.hypot(icr.x, icr.y) > 2.2) {
    text(ctx, '瞬心在视野外 → 局部接近直线运动', CX, SH - 26, 'rgba(180,83,9,.9)', 'center', '15px monospace');
    return;
  }
  ctx.save();
  ctx.strokeStyle = 'rgba(180,83,9,.45)';
  ctx.setLineDash([4, 4]);
  layout.forEach(w => {
    ctx.beginPath();
    ctx.moveTo(PX(icr.x), PY(icr.y));
    ctx.lineTo(PX(w.x), PY(w.y));
    ctx.stroke();
  });
  ctx.restore();
  const ix = PX(icr.x);
  const iy = PY(icr.y);
  ctx.save();
  ctx.strokeStyle = '#c2410c';
  ctx.lineWidth = 1.8;
  ctx.beginPath();
  ctx.arc(ix, iy, 7, 0, Math.PI * 2);
  ctx.stroke();
  ctx.beginPath();
  ctx.moveTo(ix - 12, iy);
  ctx.lineTo(ix + 12, iy);
  ctx.moveTo(ix, iy - 12);
  ctx.lineTo(ix, iy + 12);
  ctx.stroke();
  ctx.restore();
  text(ctx, 'ICR', ix + 16, iy - 12, '#b45309', 'left', '14px monospace');
}

function drawBodyTwist(ctx, vx, vy, omega, label) {
  const bvx = vx * VS;
  const bvy = -vy * VS;
  arrow(ctx, CX, CY, CX + bvx, CY + bvy, '#2457a7', 3.4, null, 11);
  text(ctx, label, CX + bvx * 0.5 + 10, CY + bvy * 0.5 - 14, '#2457a7', 'left', '15px monospace');
  if (Math.abs(omega) > 0.05) {
    const r = 74;
    ctx.save();
    ctx.strokeStyle = '#a21caf';
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.arc(CX, CY, r, -0.35 * Math.PI, 0.95 * Math.PI, omega < 0);
    ctx.stroke();
    ctx.restore();
    const aEnd = omega > 0 ? 0.95 * Math.PI : -0.35 * Math.PI;
    const tx = -Math.sin(aEnd) * (omega > 0 ? 1 : -1);
    const ty = Math.cos(aEnd) * (omega > 0 ? 1 : -1);
    arrow(ctx, CX + Math.cos(aEnd) * r - tx * 10, CY + Math.sin(aEnd) * r - ty * 10,
      CX + Math.cos(aEnd) * r + tx * 12, CY + Math.sin(aEnd) * r + ty * 12,
      '#a21caf', 1.8, null, 7);
    text(ctx, `ω ${fx(omega)} rad/s`, CX, CY + 104, '#a21caf', 'center', '15px monospace');
  }
}

function drawStage() {
  const m = model();
  const layout = m.layout(P);
  OFF = m.drawOffset ? m.drawOffset(P) : {x: 0, y: 0};
  const ctx = sctx;
  drawBackground(ctx, SW, SH, PX, PY, 0.1, 0.5, [-0.85, 0.85], [-0.62, 0.62]);
  arrow(ctx, CX, CY, CX + 128, CY, 'rgba(71,85,105,.55)', 1.3, null, 7);
  arrow(ctx, CX, CY, CX, CY - 128, 'rgba(71,85,105,.55)', 1.3, null, 7);
  text(ctx, '+x 前', CX + 150, CY, 'rgba(71,85,105,.9)', 'left', '14px monospace');
  text(ctx, '+y 左', CX + 6, CY - 138, 'rgba(71,85,105,.9)', 'left', '14px monospace');

  if (state.direction === 'inverse') drawInverseStage(ctx, m, layout);
  else drawForwardStage(ctx, m, layout);

  /* 轮子标注 */
  layout.forEach(w => {
    if (w.kind === 'caster') return;
    const lx = w.x > 0 ? PX(w.x + 0.1) : PX(w.x - 0.1);
    text(ctx, w.key, lx, PY(w.y) + (w.y > 0 ? -20 : 20), 'rgba(71,85,105,.9)', 'center', '14px monospace');
  });
}

function drawInverseStage(ctx, m, layout) {
  const res = inverseResult();
  drawIcr(ctx, res.icr, layout);
  drawChassis(ctx, layout);

  layout.forEach(w => {
    if (w.kind === 'caster') {
      drawWheel(ctx, w.x, w.y, 0, 0, 'caster');
      return;
    }
    const out = res.wheels.find(x => x.key === w.key);
    if (!out) return;
    const angle = w.kind === 'mecanum' ? 0 : (out.steer || 0);
    drawWheel(ctx, w.x, w.y, angle, w.beta, w.kind);
    const x0 = PX(w.x);
    const y0 = PY(w.y);
    const dir = w.kind === 'mecanum' ? w.beta : (out.steer || 0);
    const len = Math.abs(out.speed) * VS;
    const dx = Math.cos(dir) * len;
    const dy = -Math.sin(dir) * len;
    arrow(ctx, x0, y0, x0 + dx, y0 + dy, out.speed >= 0 ? '#0f766e' : '#b91c1c', 2.6);
    text(ctx, `${w.kind === 'mecanum' ? fx(out.speed, 3) + ' m/s' : deg(out.steer || 0) + ' · ' + fx(out.speed, 3) + ' m/s'}`,
      x0 + dx * 0.55, y0 + dy * 0.55 - 12, '#33465f', 'center', '14px monospace');
    /* 麦轮：把轮心的真实速度也画出来，两条不一样才是"横向借力"的直观体现 */
    if (w.kind === 'mecanum' && Math.hypot(out.px, out.py) > 0.02) {
      arrow(ctx, x0, y0, x0 + out.px * VS, y0 - out.py * VS, '#b45309', 1.8, [5, 4], 8);
    }
  });

  drawBodyTwist(ctx, state.cmd.vx, state.cmd.vy, state.cmd.omega,
    `v (${fx(state.cmd.vx)}, ${fx(state.cmd.vy)})`);
}

function drawForwardStage(ctx, m, layout) {
  const solved = forwardResult();
  const disp = m.fbWheels(effectiveFb(), solved, P);
  drawChassis(ctx, layout);

  layout.forEach(w => {
    if (w.kind === 'caster') {
      drawWheel(ctx, w.x, w.y, 0, 0, 'caster');
      return;
    }
    const d = disp.find(x => x.key === w.key);
    if (!d) return;
    const angle = w.kind === 'mecanum' ? 0 : (d.steer || 0);
    drawWheel(ctx, w.x, w.y, angle, w.beta, w.kind);
    const x0 = PX(w.x);
    const y0 = PY(w.y);
    const dir = w.kind === 'mecanum' ? w.beta : (d.dir || 0);
    const len = (d.speed || 0) * VS;
    arrow(ctx, x0, y0, x0 + Math.cos(dir) * len, y0 - Math.sin(dir) * len,
      (d.speed || 0) >= 0 ? '#0f766e' : '#b91c1c', 2.6);
    text(ctx, fx(d.speed || 0, 3), x0 + Math.cos(dir) * len * 0.55, y0 - Math.sin(dir) * len * 0.55 - 12,
      '#33465f', 'center', '14px monospace');
    if (d.fitted !== null && d.fitted !== undefined && Math.abs(d.fitted) > 0.02) {
      const pa = w.kind === 'mecanum' ? w.beta : (d.dir || 0);
      const plen = d.fitted * VS;
      arrow(ctx, x0, y0, x0 + Math.cos(pa) * plen, y0 - Math.sin(pa) * plen, '#a16207', 2, [5, 4], 8);
    }
  });

  drawBodyTwist(ctx, solved.vx, solved.vy, solved.omega,
    `解出 (${fx(solved.vx)}, ${fx(solved.vy)}) · ω ${fx(solved.omega)}`);
  text(ctx, '实线：轮子反馈的速度　虚线：最小二乘拟合出的刚体速度', CX, SH - 24,
    'rgba(71,85,105,.9)', 'center', '15px monospace');
}

/* ---------------- 轨迹画布 ---------------- */
function predictedPath(cmd) {
  const trail = [{x: 0, y: 0}];
  let pose = {x: 0, y: 0, yaw: 0};
  for (let i = 0; i < 150; i += 1) {
    pose = K.integrateOdometry(pose, cmd.vx, cmd.vy, cmd.omega, DT);
    trail.push({x: pose.x, y: pose.y});
  }
  return {pose, trail, seconds: 3};
}

function drawTrackCanvas() {
  const W = track.width;
  const H = track.height;
  const view = state.direction === 'inverse'
    ? predictedPath(state.cmd)
    : {pose: state.pose, trail: state.trail, seconds: state.elapsed};
  const pts = view.trail.concat([{x: view.pose.x, y: view.pose.y}]);
  let minX = Infinity;
  let maxX = -Infinity;
  let minY = Infinity;
  let maxY = -Infinity;
  for (const p of pts) {
    minX = Math.min(minX, p.x); maxX = Math.max(maxX, p.x);
    minY = Math.min(minY, p.y); maxY = Math.max(maxY, p.y);
  }
  const padM = 0.45;
  minX -= padM; maxX += padM; minY -= padM; maxY += padM;
  const spanX = Math.max(maxX - minX, 0.9);
  const spanY = Math.max(maxY - minY, 0.5);
  const scale = Math.min((W - 60) / spanX, (H - 34) / spanY, 240);
  const mx = (minX + maxX) / 2;
  const my = (minY + maxY) / 2;
  const px = x => W / 2 + (x - mx) * scale;
  const py = y => H / 2 - (y - my) * scale;

  const step = [0.1, 0.25, 0.5, 1, 2, 5].find(s => s * scale > 42) || 5;
  const halfX = W / 2 / scale;
  const halfY = H / 2 / scale;
  drawBackground(tctx, W, H, px, py, step, step * 5, [mx - halfX, mx + halfX], [my - halfY, my + halfY]);

  if (view.trail.length > 1) {
    tctx.save();
    tctx.strokeStyle = '#2457a7';
    tctx.lineWidth = 2.4;
    tctx.lineJoin = 'round';
    tctx.beginPath();
    view.trail.forEach((p, i) => {
      if (i === 0) tctx.moveTo(px(p.x), py(p.y));
      else tctx.lineTo(px(p.x), py(p.y));
    });
    tctx.stroke();
    tctx.restore();
  }

  tctx.save();
  tctx.strokeStyle = '#172033';
  tctx.lineWidth = 1.6;
  tctx.beginPath();
  tctx.arc(px(0), py(0), 5, 0, Math.PI * 2);
  tctx.stroke();
  tctx.restore();
  text(tctx, 'O', px(0) + 10, py(0) - 10, '#33465f', 'left', '14px monospace');

  tctx.save();
  tctx.translate(px(view.pose.x), py(view.pose.y));
  tctx.rotate(-view.pose.yaw);
  const L = P.wheelbase * scale;
  const Wd = P.trackWidth * scale;
  tctx.strokeStyle = '#172033';
  tctx.lineWidth = 2;
  tctx.strokeRect(-L / 2, -Wd / 2, L, Wd);
  tctx.beginPath();
  tctx.moveTo(L / 2, 0);
  tctx.lineTo(L / 2 + Math.max(8, L * 0.4), 0);
  tctx.strokeStyle = '#2457a7';
  tctx.stroke();
  tctx.restore();

  text(tctx, `x ${fx(view.pose.x)} m · y ${fx(view.pose.y)} m · yaw ${deg(view.pose.yaw)} · t ${fx(view.seconds, 1)} s`,
    W - 14, 16, '#4a5768', 'right', '14px monospace');
}

/* ---------------- 解算 ---------------- */
function inverseResult() {
  return model().inverse(state.cmd, P, {policy: state.policy});
}

/* 反馈量：勾选"编码器量化"时按 tick 量化 */
function effectiveFb() {
  const fb = Object.assign({}, state.fb);
  if (!state.quantize) return fb;
  model().fbSpec.forEach(spec => {
    if (spec.unit === 'm/s') fb[spec.id] = K.quantizeSpeed(fb[spec.id], DT, P);
  });
  return fb;
}

function forwardResult() {
  return model().forward(effectiveFb(), P);
}

/* ---------------- 控制条 ---------------- */
function sliderHtml(id, label, unit, min, max, step, value) {
  return `<label class="slider"><span>${label}<em>${unit}</em></span>
    <input id="${id}" type="range" min="${min}" max="${max}" step="${step}" value="${value}">
    <output id="${id}Out">${fx(value, unit === '°' ? 0 : 2)}</output></label>`;
}

function buildControls() {
  const m = model();
  $('#ikSliders').innerHTML = m.inputs.map(i =>
    sliderHtml('cmd_' + i.key, i.label, i.unit, i.min, i.max, i.step, state.cmd[i.key] || 0)).join('');
  $('#presets').innerHTML = m.presets.map(p => `<button data-preset="${p.id}">${p.name}</button>`).join('');
  $('#policyRow').hidden = m.id !== 'four_wheel_steer';

  /* 正解滑杆：一列一个轮子，列内上舵角下轮速（与输入表同一布局） */
  const g = m.fbGrid;
  const specOf = {};
  m.fbSpec.forEach(s => { specOf[s.id] = s; });
  $('#fkSliders').innerHTML = `<div class="fb-grid">` + g.cols.map((c, i) => {
    const sliders = g.rows.map(rw => {
      const id = rw.ids[i];
      if (!id) return '';
      const s = specOf[id];
      return sliderHtml('fb_' + id, rw.label, s.unit, s.min, s.max, s.step, state.fb[id]);
    }).join('');
    return `<div class="fb-col"><div class="fb-col-head">${c.key}${c.sub ? `<span>${c.sub}</span>` : ''}</div>${sliders}</div>`;
  }).join('') + '</div>';

  m.inputs.forEach(i => {
    $('#cmd_' + i.key).addEventListener('input', e => {
      state.cmd[i.key] = Number(e.target.value);
      $('#cmd_' + i.key + 'Out').textContent = fx(state.cmd[i.key], i.unit === '°' ? 0 : 2);
      drawStage();
      drawTrackCanvas();
      renderPanel();
    });
  });
  m.fbSpec.forEach(s => {
    $('#fb_' + s.id).addEventListener('input', e => {
      state.fb[s.id] = Number(e.target.value);
      $('#fb_' + s.id + 'Out').textContent = fx(state.fb[s.id], s.unit === '°' ? 0 : 2);
      drawStage();
      renderPanel();
    });
  });
}

function syncInputs() {
  const m = model();
  m.inputs.forEach(i => {
    const el = $('#cmd_' + i.key);
    if (!el) return;
    el.value = state.cmd[i.key] || 0;
    $('#cmd_' + i.key + 'Out').textContent = fx(state.cmd[i.key] || 0, i.unit === '°' ? 0 : 2);
  });
  m.fbSpec.forEach(s => {
    const el = $('#fb_' + s.id);
    if (!el) return;
    el.value = state.fb[s.id];
    $('#fb_' + s.id + 'Out').textContent = fx(state.fb[s.id], s.unit === '°' ? 0 : 2);
  });
}

function resetFb() {
  const m = model();
  state.fb = {};
  m.fbSpec.forEach(s => { state.fb[s.id] = s.def; });
}

/* ---------------- 输入 / 输出面板 ---------------- */
/* 一张表：左边几列是输入，右边几列是输出。
 * groups: [{title, note, head: [...], rows: [[cell, ...], ...]}]
 * cell 可以是字符串，也可以是 [内容, class] */
function comboTable(groups) {
  const widths = groups.map(g => g.head.length);
  const nRows = Math.max.apply(null, groups.map(g => g.rows.length));
  const cellHtml = (c, cls) => Array.isArray(c)
    ? `<td class="${(cls ? cls + ' ' : '') + (c[1] || '')}">${c[0]}</td>`
    : `<td class="${cls || ''}">${c}</td>`;
  const titleRow = groups.map((g, i) =>
    `<th colspan="${widths[i]}" class="io-group">${g.title}<em>${g.note}</em></th>`).join('');
  const headRow = groups.map(g => g.head.map(h => `<th>${h}</th>`).join('')).join('');
  const body = [];
  for (let i = 0; i < nRows; i += 1) {
    body.push('<tr>' + groups.map(g => {
      if (!g.rows[i]) return g.head.map(() => '<td></td>').join('');
      return g.rows[i].map((c, j) => cellHtml(c, j === 0 ? 'wheel' : '')).join('');
    }).join('') + '</tr>');
  }
  return `<div class="io-wrap"><table class="io-table">
    <thead><tr>${titleRow}</tr><tr>${headRow}</tr></thead>
    <tbody>${body.join('')}</tbody></table></div>`;
}

function renderPanel() {
  const m = model();
  const inverse = state.direction === 'inverse';
  let html;
  if (inverse) {
    const res = inverseResult();
    const keys = res.wheels.map(w => w.key);
    const num = v => (v === null || v === undefined ? '—' : fx(v, 3));
    const inGroup = {
      title: '输入 · 底盘速度指令', note: 'cmd_vel，机体系',
      head: ['量', '数值', '单位'],
      rows: m.inputs.map(i => [i.label, fx(state.cmd[i.key] || 0, 3), i.unit])
    };
    const outGroup = {
      title: '输出 · 每个轮子的目标', note: '一列一个轮子，两行分别是舵角与轮速',
      head: ['量'].concat(keys),
      rows: [
        ['舵角 α (°)'].concat(res.wheels.map(w =>
          w.steer === null || w.steer === undefined ? '—' : deg(w.steer))),
        ['轮速 s (m/s)'].concat(res.wheels.map(w => [fx(w.speed, 3), w.speed < 0 ? 'neg' : 'pos'])),
        ['关节 (rad/s)'].concat(res.wheels.map(w => num(w.joint)))
      ]
    };
    const icrNote = res.icr
      ? `瞬心 (${fx(res.icr.x)}, ${fx(res.icr.y)}) m · 转弯半径 ${fx(res.icr.radius)} m`
      : '$|\\omega| \\approx 0$：无瞬心，局部近似直线';
    html = `<div class="calc-head"><span class="section-index">02</span><b>输入 → 输出</b>
        <span class="tag">逆解 · ${m.short} · twist → 轮子</span></div>
      ${mathBlock(m.formula.inverse)}
      ${comboTable([inGroup, outGroup])}
      <p class="params-note">${icrNote}</p>`;
  } else {
    const solved = forwardResult();
    const fb = effectiveFb();
    const worst = Math.max.apply(null, solved.residuals.map(r => Math.abs(r.err)));
    /* 输入：一列一个轮子，两行分别是转向反馈与驱动反馈 */
    const g = m.fbGrid;
    const inGroup = {
      title: '输入 · 电机反馈', note: '舵角来自转向编码器，轮速来自驱动编码器',
      head: ['量'].concat(g.cols.map(c =>
        `${c.key}${c.sub ? `<span class="th-sub">${c.sub}</span>` : ''}`)),
      rows: g.rows.map(rw => [`${rw.label} (${rw.unit})`].concat(g.cols.map((c, i) => {
        const id = rw.ids[i];
        return id ? fx(fb[id], rw.digits || 3) : '—';
      })))
    };
    const outGroup = {
      title: '输出 · 解出的底盘速度', note: '最小二乘拟合后的刚体运动',
      head: ['量', '数值', '单位'],
      rows: [
        ['v_x', fx(solved.vx, 4), 'm/s'],
        ['v_y', fx(solved.vy, 4), 'm/s'],
        ['ω_z', fx(solved.omega, 4), 'rad/s'],
        ['x, y', `${fx(state.pose.x)}, ${fx(state.pose.y)}`, 'm'],
        ['yaw', deg(state.pose.yaw), '°'],
        ['最大残差', [fx(worst, 3), worst > 0.05 ? 'neg' : ''], 'm/s']
      ]
    };
    html = `<div class="calc-head"><span class="section-index">02</span><b>输入 → 输出</b>
        <span class="tag">正解 · ${m.short} · 编码器 → twist</span></div>
      ${mathBlock(m.formula.forward)}
      ${comboTable([inGroup, outGroup])}
      <p class="params-note">残差不为零说明这组反馈不属于同一个刚体运动——打滑、舵角误差、编码器量化都会造成它。</p>`;
  }
  $('#calc').innerHTML = html;
  renderMath($('#calc'));
}

/* ---------------- 模式 / 方向切换 ---------------- */
function setDirection(dir) {
  state.direction = dir;
  $$('#dirTabs button').forEach(b => {
    const on = b.dataset.dir === dir;
    b.classList.toggle('active', on);
    b.setAttribute('aria-pressed', String(on));
  });
  const inverse = dir === 'inverse';
  $('#ikControls').hidden = !inverse;
  $('#fkControls').hidden = inverse;
  $('#fkPlayback').hidden = inverse;
  $('#stageTitle').textContent = `车身俯视图 · ${inverse ? '逆解' : '正解'}`;
  $('#stageNote').textContent = inverse
    ? '实线为轮速矢量，虚线为轮心真实速度'
    : '实线为轮子反馈，黄色虚线为拟合值';
  $('#trackTitle').textContent = inverse ? '预期轨迹' : 'odom 轨迹';
  $('#trackNote').textContent = inverse ? '按当前 twist 积分 3 s' : '50 Hz 积分，实时更新';
  $('#trackHead').textContent = inverse ? '预期轨迹（理想闭环）' : 'odom 轨迹';
  $('#trackSub').textContent = inverse
    ? '假设无打滑、无噪声、舵角已到位——只用来看形状'
    : '每 20 ms 用解出的 (vx, vy, ω) 积分一次，再按 yaw 旋到世界系';
  if (!inverse) stopPlayback();
  drawStage();
  drawTrackCanvas();
  renderPanel();
}

function renderGeometry() {
  const m = model();
  const radius = `$r=${P.wheelRadius.toFixed(3)}\,\mathrm{m}$`;
  const halfTrack = `$b=${(P.trackWidth / 2).toFixed(2)}\,\mathrm{m}$`;
  const descriptions = {
    differential: `参考点 $O$ 位于两驱动轮轴中心。${halfTrack} 为半轮距，${radius} 为轮半径；万向轮只作支撑，不参与解算。`,
    ackermann: `参考点 $O$ 位于后轴中心。轴距 $L=${P.wheelbase.toFixed(2)}\,\mathrm{m}$，${halfTrack} 为半轮距，${radius} 为轮半径。后轮 $x=0$，前轮 $x=L$。`,
    mecanum: `参考点 $O$ 位于车体中心。半轴距 $a=${(P.wheelbase / 2).toFixed(2)}\,\mathrm{m}$，${halfTrack} 为半轮距，${radius} 为轮半径。四轮固定，辊子按 X 型布置。`,
    four_wheel_steer: `参考点 $O$ 位于车体中心。半轴距 $a=${(P.wheelbase / 2).toFixed(2)}\,\mathrm{m}$，${halfTrack} 为半轮距，${radius} 为轮半径。四轮分别转向、驱动。`
  };
  $('#geometryDescription').innerHTML = descriptions[m.id];
  $('#geometryRows').innerHTML = m.layout(P).filter(w => w.kind !== 'caster').map(w => {
    const x = w.x.toFixed(2), y = w.y.toFixed(2);
    return `<tr><td class="wheel">${w.key} ${w.label}</td><td>$${x}$</td><td>$${y}$</td><td>$(${x},\,${y})$</td></tr>`;
  }).join('');
  renderMath($('#geometryDescription'));
  renderMath($('#geometryRows'));
}

function setModel(id) {
  state.modelId = M.byId(id).id;
  const m = model();
  $$('#modelTabs button').forEach(b => {
    const on = b.dataset.model === state.modelId;
    b.classList.toggle('active', on);
    b.setAttribute('aria-pressed', String(on));
  });
  $$('section[data-model]').forEach(sec => { sec.hidden = sec.dataset.model !== state.modelId; });
  renderGeometry();
  $('#modelSummary').innerHTML = m.summary;
  state.cmd = {vx: 0, vy: 0, omega: 0};
  m.inputs.forEach(i => { state.cmd[i.key] = i.def; });
  resetFb();
  resetPose();
  buildControls();
  syncInputs();
  renderMath($('#modelSummary'));
  drawStage();
  drawTrackCanvas();
  renderPanel();
}

function resetPose() {
  state.pose = {x: 0, y: 0, yaw: 0};
  state.trail = [{x: 0, y: 0}];
  state.elapsed = 0;
  updatePlayStatus();
}

function updatePlayStatus() {
  $('#fkStatus').textContent = `位姿 x ${fx(state.pose.x)} · y ${fx(state.pose.y)} · yaw ${deg(state.pose.yaw)} · t ${fx(state.elapsed, 1)} s`;
}

/* ---------------- 正解积分播放 ---------------- */
function startPlayback() {
  if (state.playing) return;
  state.playing = true;
  $('#fkPlay').textContent = '⏸ 暂停积分';
  state.timer = setInterval(() => {
    const solved = forwardResult();
    state.pose = K.integrateOdometry(state.pose, solved.vx, solved.vy, solved.omega, DT);
    state.elapsed += DT;
    state.trail.push({x: state.pose.x, y: state.pose.y});
    if (state.trail.length > 600) state.trail.shift();
    state.frame += 1;
    updatePlayStatus();
    drawTrackCanvas();
    if (state.frame % 10 === 0) renderPanel();
  }, 40);
}

function stopPlayback() {
  state.playing = false;
  if (state.timer) clearInterval(state.timer);
  state.timer = null;
  const btn = $('#fkPlay');
  if (btn) btn.textContent = '▶ 开始积分';
}

/* ---------------- 交互绑定 ---------------- */
$('#modelTabs').addEventListener('click', e => {
  const btn = e.target.closest('button[data-model]');
  if (btn) setModel(btn.dataset.model);
});
$('#dirTabs').addEventListener('click', e => {
  const btn = e.target.closest('button[data-dir]');
  if (btn) setDirection(btn.dataset.dir);
});
$('#presets').addEventListener('click', e => {
  const btn = e.target.closest('button[data-preset]');
  if (!btn) return;
  const preset = model().presets.find(p => p.id === btn.dataset.preset);
  if (!preset) return;
  state.cmd = Object.assign({vx: 0, vy: 0, omega: 0}, preset.cmd);
  syncInputs();
  drawStage();
  drawTrackCanvas();
  renderPanel();
});
$('#policy').addEventListener('change', e => {
  state.policy = e.target.value;
  drawStage();
  renderPanel();
});
$('#fkFromIk').addEventListener('click', () => {
  const res = inverseResult();
  state.fb = model().fbFromInverse(res);
  syncInputs();
  drawStage();
  renderPanel();
});
$('#fkPerturb').addEventListener('click', () => {
  const spec = model().fbSpec.find(s => s.unit === 'm/s');
  if (!spec) return;
  state.fb[spec.id] = Number((state.fb[spec.id] + 0.15).toFixed(3));
  syncInputs();
  drawStage();
  renderPanel();
});
$('#fkZero').addEventListener('click', () => {
  model().fbSpec.forEach(s => { state.fb[s.id] = 0; });
  syncInputs();
  drawStage();
  renderPanel();
});
$('#fkQuantize').addEventListener('change', e => {
  state.quantize = e.target.checked;
  drawStage();
  renderPanel();
});
$('#fkPlay').addEventListener('click', () => {
  if (state.playing) stopPlayback();
  else startPlayback();
});
$('#fkReset').addEventListener('click', () => {
  resetPose();
  drawTrackCanvas();
  renderPanel();
});

/* ---------------- 启动 ---------------- */
const query = new URLSearchParams(location.search);
const startModel = query.get('model');
setModel(M.byId(startModel).id);
setDirection(query.get('dir') === 'forward' ? 'forward' : 'inverse');
renderMath(document.body);
