const {test} = require('node:test');
const assert = require('node:assert/strict');

const K = require('../dist/kinematics.js');
const M = require('../dist/models.js');

const P = K.DEFAULTS;
const a = P.wheelbase / 2;      // 0.20
const b = P.trackWidth / 2;     // 0.18
const near = (x, y, eps = 1e-9) => assert.ok(Math.abs(x - y) <= eps, `${x} ≉ ${y}`);

const IDS = ['differential', 'ackermann', 'mecanum', 'four_wheel_steer'];

/* 每个模型：IK 算出的轮子目标 → 填回反馈 → FK 应该还原出原来的 twist */
function roundTrip(id, cmd, opts) {
  const m = M.byId(id);
  const res = m.inverse(cmd, P, opts);
  const solved = m.forward(m.fbFromInverse(res), P);
  return {m, res, solved};
}

test('四个模型都齐备：布局 / 逆解 / 正解 / 反馈量 / 公式', () => {
  IDS.forEach(id => {
    const m = M.byId(id);
    assert.equal(m.id, id);
    assert.ok(m.layout(P).length >= 2);
    assert.ok(m.inputs.length >= 2 && m.fbSpec.length >= 2);
    assert.ok(m.presets.length >= 1);
    assert.ok(m.formula.inverse.length > 10 && m.formula.forward.length > 10);
    assert.equal(typeof m.fbFromInverse, 'function');
    assert.equal(typeof m.fbWheels, 'function');

    /* 反馈量定义与 fbFromInverse 的键必须一一对应 */
    const probe = m.inverse({vx: 0.3, vy: 0.1, omega: 0.4}, P, {policy: 'continuous'});
    const fb = m.fbFromInverse(probe);
    m.fbSpec.forEach(s => assert.ok(typeof fb[s.id] === 'number', `${id} 缺少反馈量 ${s.id}`));
    /* 逆解的每个轮子都要给出 steer（无转向的底盘为 null），面板靠它显示舵角 */
    probe.wheels.forEach(w => assert.ok('steer' in w, `${id} 的轮子结果缺少 steer 字段`));
  });
});

/* ---------------- 差速 ---------------- */
test('差速：直行两轮等速、自转两轮反号', () => {
  const m = M.byId('differential');
  const straight = m.inverse({vx: 0.5, vy: 0, omega: 0}, P);
  near(straight.wheels[0].speed, 0.5);
  near(straight.wheels[1].speed, 0.5);
  assert.equal(straight.icr, null, 'ω = 0 时没有瞬心');

  const spin = m.inverse({vx: 0, vy: 0, omega: 1.5}, P);
  near(spin.wheels[0].speed, -1.5 * b);
  near(spin.wheels[1].speed, 1.5 * b);
  near(spin.icr.y, 0);      // 原地自转时瞬心就在两轮连线的中点上
});

test('差速：IK → FK 往返还原 (v_x, ω_z)，闭式解 = 矩阵解', () => {
  const m = M.byId('differential');
  [[0.5, 0], [0.4, 1.0], [-0.3, -0.8], [0, 1.5]].forEach(([v, w]) => {
    const {solved} = roundTrip('differential', {vx: v, vy: 0, omega: w});
    near(solved.vx, v, 1e-12);
    near(solved.omega, w, 1e-12);
    assert.equal(solved.vy, 0, '差速底盘 v_y ≡ 0');
    near(solved.closed.vx, solved.vx, 1e-12);
    near(solved.closed.omega, solved.omega, 1e-12);
    solved.residuals.forEach(r => near(r.err, 0, 1e-12));
  });
});

/* ---------------- 阿克曼 ---------------- */
test('阿克曼：单车模型 δ = arctan(ωL/v)，内侧轮转角更大', () => {
  const m = M.byId('ackermann');
  const L = P.wheelbase;
  const res = m.inverse({vx: 0.5, vy: 0, omega: 0.6}, P);
  near(res.extra.delta, Math.atan2(0.6 * L, 0.5), 1e-12);
  near(res.extra.radius, 0.5 / 0.6, 1e-12);

  const dL = res.wheels[0].steer;      // 左前：R > 0 时为内侧
  const dR = res.wheels[1].steer;
  assert.ok(dL > dR, '左转时左轮（内侧）转角更大');
  near(dL, Math.atan2(L, 0.5 / 0.6 - b), 1e-12);
  near(dR, Math.atan2(L, 0.5 / 0.6 + b), 1e-12);

  /* 后轮差速 */
  near(res.wheels[2].speed, 0.5 - 0.6 * b, 1e-12);
  near(res.wheels[3].speed, 0.5 + 0.6 * b, 1e-12);
});

test('阿克曼：IK → FK 往返还原 (v, ω_z)', () => {
  [[0.5, 0.6], [0.3, 1.2], [-0.4, -0.5], [0.5, 0]].forEach(([v, w]) => {
    const {solved} = roundTrip('ackermann', {vx: v, vy: 0, omega: w});
    near(solved.vx, v, 1e-9);
    near(solved.omega, w, 1e-9);
    /* 差速与转角两个独立估计应当一致（数据来自 IK，无打滑） */
    near(solved.closed.omegaDiff, w, 1e-9);
    near(solved.closed.omegaSteer, w, 1e-9);
  });
});

/* ---------------- 麦克纳姆轮 ---------------- */
test('麦轮：横移时对角同号、自转时左右反号', () => {
  const m = M.byId('mecanum');
  const strafe = m.inverse({vx: 0, vy: 0.4, omega: 0}, P);
  const s = strafe.wheels.map(w => w.speed);
  near(s[0], -0.4 * Math.cos(Math.PI / 4), 1e-12);   // FL
  near(s[1], 0.4 * Math.cos(Math.PI / 4), 1e-12);    // FR
  near(s[2], s[1], 1e-12);
  near(s[3], s[0], 1e-12);

  /* 原地自转：左侧两轮反转、右侧两轮正转 */
  const spin = m.inverse({vx: 0, vy: 0, omega: 1.0}, P);
  near(spin.wheels[0].speed, spin.wheels[2].speed, 1e-12);      // FL = RL
  near(spin.wheels[1].speed, spin.wheels[3].speed, 1e-12);      // FR = RR
  near(spin.wheels[0].speed, -spin.wheels[1].speed, 1e-12);     // 左 = −右
  near(spin.wheels[0].speed, -Math.cos(Math.PI / 4) * (a + b), 1e-12);
});

test('麦轮：IK → FK 往返还原 (v_x, v_y, ω_z)，闭式解 = 最小二乘解', () => {
  [[0.5, 0, 0], [0, 0.4, 0], [0.35, 0.35, 0], [0, 0, 1.0], [0.5, -0.2, 0.6]].forEach(([vx, vy, w]) => {
    const {solved} = roundTrip('mecanum', {vx, vy, omega: w});
    near(solved.vx, vx, 1e-9);
    near(solved.vy, vy, 1e-9);
    near(solved.omega, w, 1e-9);
    near(solved.closed.vx, solved.vx, 1e-9);
    near(solved.closed.vy, solved.vy, 1e-9);
    near(solved.closed.omega, solved.omega, 1e-9);
  });
});

/* ---------------- 四轮四转 ---------------- */
test('4WIS4WID：IK → FK 往返还原 (v_x, v_y, ω_z)', () => {
  [[0.5, 0, 0], [0, 0.4, 0], [0, 0, 1.0], [0.35, 0.35, 0], [0.5, -0.2, 0.6]].forEach(([vx, vy, w]) => {
    /* continuous / fold 只是换了一条等价支路，往返应当严格还原；
     * mechanical 会硬限幅到 ±90°，所以允许一点偏差 */
    [{policy: 'continuous', eps: 1e-9}, {policy: 'fold', eps: 1e-9}, {policy: 'mechanical', eps: 5e-3}]
      .forEach(({policy, eps}) => {
        const {solved} = roundTrip('four_wheel_steer', {vx, vy, omega: w}, {policy});
        near(solved.vx, vx, eps);
        near(solved.vy, vy, eps);
        near(solved.omega, w, eps);
        near(solved.closed.vx, solved.vx, 1e-9);
        near(solved.closed.vy, solved.vy, 1e-9);
        near(solved.closed.omega, solved.omega, 1e-9);
      });
  });
});

test('4WIS4WID：扰动一个轮子后残差不为零（最小二乘在折中）', () => {
  const m = M.byId('four_wheel_steer');
  const res = m.inverse({vx: 0.5, vy: 0, omega: 0}, P, {policy: 'continuous'});
  const fb = m.fbFromInverse(res);
  const clean = m.forward(fb, P);
  near(clean.residuals.reduce((s, r) => s + Math.abs(r.err), 0), 0, 1e-12);

  const fb2 = Object.assign({}, fb, {s0: fb.s0 + 0.15});
  const perturbed = m.forward(fb2, P);
  assert.ok(perturbed.residuals.reduce((s, r) => s + Math.abs(r.err), 0) > 1e-3,
    '打滑 / 误差应当体现在残差上');
  /* 一个轮子多走 0.15 m/s，最小二乘把它摊到四个轮子上：v_x 只涨 0.15/4 */
  near(perturbed.vx, 0.5 + 0.15 / 4, 1e-9);
  assert.ok(perturbed.vx < 0.5 + 0.15, '误差被摊开，而不是照抄某一个轮子');
});

test('Odom：四种底盘都能把解出的速度积成位姿', () => {
  IDS.forEach(id => {
    const m = M.byId(id);
    const cmd = {vx: 0.4, vy: 0, omega: 0.5};
    const {solved} = roundTrip(id, cmd);
    let pose = {x: 0, y: 0, yaw: 0};
    for (let i = 0; i < 50; i += 1) {
      pose = K.integrateOdometry(pose, solved.vx, solved.vy, solved.omega, 0.02);
    }
    assert.ok(Math.hypot(pose.x, pose.y) > 0.1, `${id} 一秒后应当有明显位移`);
    near(pose.yaw, 0.5, 1e-9);
  });
});
