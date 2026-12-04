const {test} = require('node:test');
const assert = require('node:assert/strict');
const K = require('../dist/kinematics.js');

const P = K.DEFAULTS;
const near = (a, b, eps = 1e-6) => assert.ok(Math.abs(a - b) < eps, `${a} ≉ ${b}`);

test('轮心偏距：对称布置，轮序 FL FR RL RR', () => {
  const o = K.wheelOffsets(P);
  near(o[0].x, 0.2); near(o[0].y, 0.18);
  near(o[1].x, 0.2); near(o[1].y, -0.18);
  near(o[2].x, -0.2); near(o[2].y, 0.18);
  near(o[3].x, -0.2); near(o[3].y, -0.18);
});

test('逆解：纯前进时四轮同向同速', () => {
  const r = K.inverseKinematics(0.5, 0, 0, P);
  for (const w of r.wheels) {
    near(w.angle, 0);
    near(w.speed, 0.5);
  }
  assert.equal(r.icr, null);
});

test('逆解：纯横移时四个舵角都是 +90°', () => {
  const r = K.inverseKinematics(0, 0.4, 0, P);
  for (const w of r.wheels) {
    near(w.angle, Math.PI / 2, 1e-9);
    near(w.speed, 0.4);
  }
});

test('逆解：原地自转时轮速等于 ω × 轮心半径', () => {
  const r = K.inverseKinematics(0, 0, 1.2, P);
  for (const w of r.wheels) {
    near(w.speed, 1.2 * Math.hypot(w.xOff, w.yOff), 1e-6);
    near(w.angle, Math.atan2(w.yOff * 0 + 1.2 * w.xOff, -1.2 * w.yOff), 1e-9);
  }
  near(r.icr.x, 0, 1e-9);
  near(r.icr.y, 0, 1e-9);
});

test('逆解：单轮缘速度受 max_linear_velocity 限幅', () => {
  const r = K.inverseKinematics(3, 0, 3, P);
  for (const w of r.wheels) {
    assert.ok(Math.abs(w.speed) <= P.maxLinearVelocity + 1e-9);
    assert.ok(w.rawSpeed > P.maxLinearVelocity || w.clamped === false);
  }
});

test('正解：逆解结果回代能还原车体速度', () => {
  const cases = [
    {vx: 0.5, vy: 0, omega: 0},
    {vx: 0, vy: 0, omega: 1},
    {vx: 0.3, vy: -0.2, omega: -0.7},
    {vx: 0, vy: 0.5, omega: 0.4}
  ];
  for (const c of cases) {
    const ik = K.inverseKinematics(c.vx, c.vy, c.omega, P);
    const speeds = ik.wheels.map(w => w.speed);
    const angles = ik.wheels.map(w => w.angle);
    const fk = K.solveBodyVelocity(speeds, angles, P);
    assert.equal(fk.ok, true);
    near(fk.vx, c.vx, 1e-5);
    near(fk.vy, c.vy, 1e-5);
    near(fk.omega, c.omega, 1e-5);
    near(fk.closed.vx, c.vx, 1e-5);
    near(fk.closed.omega, c.omega, 1e-5);
    for (const r of fk.residuals) assert.ok(r.magnitude < 1e-5);
  }
});

test('正解：法方程在对称底盘下是对角阵', () => {
  const speeds = [0.5, 0.5, 0.5, 0.5];
  const angles = [0, 0, 0, 0];
  const fk = K.solveBodyVelocity(speeds, angles, P);
  near(fk.ata[0][1], 0); near(fk.ata[1][0], 0);
  near(fk.ata[0][2], 0, 1e-9);
  near(fk.ata[1][2], 0, 1e-9);
  near(fk.ata[0][0], 4);
  near(fk.ata[1][1], 4);
  near(fk.ata[2][2], 4 * (0.2 * 0.2 + 0.18 * 0.18));
  near(fk.det, 16 * 0.2896, 1e-6);
  /* 3×3 求逆与单位阵互逆 */
  const m = fk.ata;
  const inv = fk.inv;
  for (let i = 0; i < 3; i += 1) {
    for (let j = 0; j < 3; j += 1) {
      let s = 0;
      for (let k = 0; k < 3; k += 1) s += m[i][k] * inv[k][j];
      near(s, i === j ? 1 : 0, 1e-9);
    }
  }
});

test('正解：一个轮子不自洽时最小二乘给出折中并留下残差', () => {
  const angles = [K.degToRad(12), 0, 0, 0];
  const speeds = [0.35, 0.5, 0.5, 0.5];
  const fk = K.solveBodyVelocity(speeds, angles, P);
  assert.equal(fk.ok, true);
  assert.ok(fk.residuals[0].magnitude > 0.05, '左前轮应留下明显残差');
  assert.ok(Math.abs(fk.vx - 0.5) < 0.1, '其余三个轮子应把 vx 拉回 0.5 附近');
  assert.ok(fk.omega > 0, '左前轮指向左前方，对应轻微逆时针（左转）');
});

test('正解：少于两个轮子时退化为无解标记', () => {
  const fk = K.solveBodyVelocity([], [], P);
  assert.equal(fk.ok, false);
  assert.equal(fk.vx, 0);
  assert.equal(fk.omega, 0);
});

test('wrapPi 与最短角差', () => {
  near(K.wrapPi(3 * Math.PI), -Math.PI, 1e-9);
  near(K.wrapPi(-3 * Math.PI), -Math.PI, 1e-9);
  near(K.wrapPi(0.5), 0.5);
  near(K.wrapPi(1.5 * Math.PI), -0.5 * Math.PI, 1e-9);
  near(K.shortestAngularDifference(K.degToRad(170), K.degToRad(-170)), K.degToRad(20), 1e-9);
  near(K.shortestAngularDifference(0, Math.PI / 2), Math.PI / 2, 1e-9);
});

test('折返策略：超过 ±90° 才折角并反号轮速', () => {
  const base = K.inverseKinematics(0.5, 0, 0, P);
  /* ±90° 附近有一个 ±margin 的平台，直接锁到 90°，不折到对侧 */
  const at100 = base.wheels.map(w => Object.assign({}, w, {angle: K.degToRad(100), speed: 0.5}));
  const plateau = K.applyFold(at100, P.steerFoldMargin);
  near(plateau[0].angle, Math.PI / 2, 1e-9);
  near(plateau[0].speed, 0.5);

  const at120 = base.wheels.map(w => Object.assign({}, w, {angle: K.degToRad(120), speed: 0.5}));
  const folded = K.applyFold(at120, P.steerFoldMargin);
  near(folded[0].angle, K.degToRad(-60), 1e-6);
  near(folded[0].speed, -0.5);
  assert.equal(folded[0].flipped, true);

  const at175 = base.wheels.map(w => Object.assign({}, w, {angle: K.degToRad(175), speed: 0.5}));
  const dfolded = K.applyFold(at175, P.steerFoldMargin);
  near(dfolded[0].angle, 0);
  near(dfolded[0].speed, -0.5);
});

test('机械限位策略：超限翻到 θ+π 并反号', () => {
  const base = K.inverseKinematics(0.5, 0, 0, P);
  const wheels = base.wheels.map(w => Object.assign({}, w, {angle: K.degToRad(100), speed: 0.5}));
  const limited = K.applyMechanicalLimited(wheels, -1.57, 1.57);
  near(limited[0].angle, K.degToRad(-80), 1e-6);
  near(limited[0].speed, -0.5);
  assert.equal(limited[0].flipped, true);
});

test('单位换算：轮缘速度 → 关节 rad/s → 电机 rpm', () => {
  near(K.wheelToJointRadPerSec(0.55, P), 10, 1e-9);
  near(K.wheelToJointRadPerSec(2.0, P), P.maxWheelSpeed);
  near(K.jointToMotorRpm(Math.PI, P), 30, 1e-9);
  near(K.jointToMotorRpm(10, P), 10 * 60 / (2 * Math.PI), 1e-9);
});

test('编码器量化：每 tick 位移与量化后的速度', () => {
  assert.equal(P.encoderResolution, 10000, '实车码盘是 10000 pulse/rev');
  const tick = K.distancePerTick(P);
  near(tick, 2 * Math.PI * P.wheelRadius / P.encoderResolution, 1e-15);
  assert.ok(Math.abs(tick - 3.4558e-5) < 1e-8);

  const dt = 0.02;
  const step = tick / dt;
  const q = K.quantizeSpeed(0.5, dt, P);
  near(q, Math.round(0.5 / step) * step, 1e-12);
  assert.ok(Math.abs(q - 0.5) <= step / 2 + 1e-12);
});

test('位姿积分：先转 90°，再前进应走 +y', () => {
  let pose = {x: 0, y: 0, yaw: 0};
  for (let i = 0; i < 50; i += 1) pose = K.integrateOdometry(pose, 0, 0, Math.PI / 2, 0.02);
  near(pose.yaw, Math.PI / 2, 1e-9);
  for (let i = 0; i < 50; i += 1) pose = K.integrateOdometry(pose, 1, 0, 0, 0.02);
  near(pose.x, 0, 1e-9);
  near(pose.y, 1, 1e-9);

  /* 横移同样成立：vy 在局部系，积分后要旋到世界系 */
  let strafe = {x: 0, y: 0, yaw: Math.PI / 2};
  for (let i = 0; i < 50; i += 1) strafe = K.integrateOdometry(strafe, 0, 1, 0, 0.02);
  near(strafe.x, -1, 1e-9);
  near(strafe.y, 0, 1e-9);
});

test('积分：yaw 保持在 (−π, π]', () => {
  let pose = {x: 0, y: 0, yaw: 0};
  for (let i = 0; i < 200; i += 1) pose = K.integrateOdometry(pose, 0, 0, 3, 0.02);
  assert.ok(pose.yaw > -Math.PI - 1e-9 && pose.yaw <= Math.PI + 1e-9);
});
