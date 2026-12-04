/* 四种底盘的正解 / 逆解模型。
 * 统一约定：机体系 x 前、y 左、z 上，ω 逆时针为正；轮心位置 (±a, ±b)，a = L/2，b = W/2。
 * 每个模型给出：轮系布局 layout(P)、逆解 inverse()、正解 forward()、反馈量定义 fbSpec()、
 * 以及一句"输入 → 输出"的核心公式 formula.inverse / formula.forward。
 * 纯函数，可在 Node 中直接测试；不连接 ROS。 */
(function (root) {
  'use strict';

  const K = root.ChassisKinematics;
  const PI = K.PI;
  const TAU = K.TAU;
  const wrap = K.wrapPi;

  /* ---------------- 数值 / LaTeX 小工具 ---------------- */
  const fx = (v, d = 2) => (Math.abs(v) < 0.5 * Math.pow(10, -d) ? (0).toFixed(d) : v.toFixed(d));
  const sgn = (v, d = 2) => `${v < 0 ? '−' : '+'}${Math.abs(v).toFixed(d)}`;
  const deg = a => `${K.radToDeg(a).toFixed(0)}°`;
  const degT = a => `${K.radToDeg(a).toFixed(1)}^{\\circ}`;
  const sciT = v => v.toExponential(2).replace(/e([+-]\d+)/, (m, e) => `\\times 10^{${Number(e)}}`);
  const bmat = (m, d = 4) => '\\begin{bmatrix}'
    + m.map(row => row.map(v => (Math.abs(v) < 1e-12 ? '0' : v.toFixed(d))).join(' & ')).join(' \\\\ ')
    + '\\end{bmatrix}';
  const bvec = (v, d = 4) => '\\begin{bmatrix}'
    + v.map(x => (Math.abs(x) < 1e-12 ? '0' : x.toFixed(d))).join(' \\\\ ')
    + '\\end{bmatrix}';
  const geom = P => ({a: P.wheelbase / 2, b: P.trackWidth / 2, r: P.wheelRadius, L: P.wheelbase, W: P.trackWidth});

  /* 通用最小二乘：A (m×n) 与 b (m) → x，同时给出 AᵀA、Aᵀb、det、残差（n = 2 或 3） */
  function leastSquares(A, b) {
    const n = A[0].length;
    const ata = [];
    const atb = [];
    for (let i = 0; i < n; i += 1) {
      ata.push(new Array(n).fill(0));
      atb.push(0);
    }
    for (let r = 0; r < A.length; r += 1) {
      for (let i = 0; i < n; i += 1) {
        atb[i] += A[r][i] * b[r];
        for (let j = 0; j < n; j += 1) ata[i][j] += A[r][i] * A[r][j];
      }
    }
    let x = new Array(n).fill(0);
    let inv = null;
    let det = NaN;
    let ok = false;
    if (n === 3) {
      const s = K.invertMatrix3x3(ata);
      det = s.det; inv = s.inv; ok = s.ok;
      if (ok) x = [0, 1, 2].map(i => inv[i][0] * atb[0] + inv[i][1] * atb[1] + inv[i][2] * atb[2]);
    } else if (n === 2) {
      det = ata[0][0] * ata[1][1] - ata[0][1] * ata[1][0];
      if (Math.abs(det) > 1e-12) {
        inv = [[ata[1][1] / det, -ata[0][1] / det], [-ata[1][0] / det, ata[0][0] / det]];
        x = [inv[0][0] * atb[0] + inv[0][1] * atb[1], inv[1][0] * atb[0] + inv[1][1] * atb[1]];
        ok = true;
      }
    }
    const residuals = A.map((row, r) => {
      const pred = row.reduce((s, v, i) => s + v * x[i], 0);
      return {index: r, obs: b[r], pred, err: b[r] - pred};
    });
    return {x, ata, atb, det, ok, inv, residuals};
  }

  /* ---------------- 一、差速（两轮差分） ---------------- */
  const differential = {
    id: 'differential',
    name: '差速 · 两轮差分',
    short: '差速',
    tag: '2 自由度 · 非完整约束',
    holonomic: false,
    summary: '两个同轴驱动轮 + 前后万向轮。轮子只能沿自身滚动方向走，横向被"非完整约束"锁死：$v_y \\equiv 0$，所以只有 $(v_x,\\ \\omega_z)$ 两个自由度。',
    /* 轮系：驱动轮同轴在车体中心，前后各一个万向轮 */
    layout(P) {
      const {a, b} = geom(P);
      return [
        {key: 'L', label: '左驱动轮', x: 0, y: b, kind: 'fixed', dir: 0},
        {key: 'R', label: '右驱动轮', x: 0, y: -b, kind: 'fixed', dir: 0},
        {key: 'CF', label: '前万向轮', x: a, y: 0, kind: 'caster'},
        {key: 'CR', label: '后万向轮', x: -a, y: 0, kind: 'caster'}
      ];
    },
    inputs: [
      {key: 'vx', label: 'v_x', unit: 'm/s', min: -1, max: 1, step: 0.02, def: 0.5},
      {key: 'omega', label: 'ω', unit: 'rad/s', min: -3, max: 3, step: 0.05, def: 0}
    ],
    presets: [
      {id: 'forward', name: '直行', cmd: {vx: 0.5, vy: 0, omega: 0}},
      {id: 'arc', name: '走圆弧', cmd: {vx: 0.4, vy: 0, omega: 1.0}},
      {id: 'spin', name: '原地自转', cmd: {vx: 0, vy: 0, omega: 1.5}},
      {id: 'stop', name: '停车', cmd: {vx: 0, vy: 0, omega: 0}}
    ],
    fbSpec: [
      {id: 'sL', label: '左轮 s_L', unit: 'm/s', min: -1.2, max: 1.2, step: 0.02, def: 0.5},
      {id: 'sR', label: '右轮 s_R', unit: 'm/s', min: -1.2, max: 1.2, step: 0.02, def: 0.5}
    ],
    formula: {
      inverse: String.raw`v_L = v_x - \omega_z\, b,\qquad v_R = v_x + \omega_z\, b,\qquad \dot\phi_i = \frac{v_i}{r},\qquad v_y \equiv 0`,
      forward: String.raw`\begin{bmatrix} 1 & -b \\ 1 & +b \end{bmatrix}\begin{bmatrix} v_x \\ \omega_z \end{bmatrix} = \begin{bmatrix} s_L \\ s_R \end{bmatrix}\ \Rightarrow\ v_x = \frac{s_L+s_R}{2},\ \omega_z = \frac{s_R-s_L}{2b}`
    },
    fbGrid: {
      cols: [{key: '左轮 L'}, {key: '右轮 R'}],
      rows: [{label: '轮速', unit: 'm/s', ids: ['sL', 'sR'], digits: 3}]
    },

    inverse(cmd, P) {
      const {b, r} = geom(P);
      const vL = cmd.vx - cmd.omega * b;
      const vR = cmd.vx + cmd.omega * b;
      const wheels = [
        {key: 'L', label: '左驱动轮', x: 0, y: b, steer: 0, speed: vL, joint: K.wheelToJointRadPerSec(vL, P)},
        {key: 'R', label: '右驱动轮', x: 0, y: -b, steer: 0, speed: vR, joint: K.wheelToJointRadPerSec(vR, P)}
      ];
      return {
        cmd: {vx: cmd.vx, vy: 0, omega: cmd.omega},
        wheels,
        icr: K.instantCenter(cmd.vx, 0, cmd.omega),
        extra: {radius: Math.abs(cmd.omega) > 1e-6 ? cmd.vx / cmd.omega : null, b, r}
      };
    },

    forward(fb, P) {
      const {b} = geom(P);
      const A = [[1, -b], [1, b]];
      const rhs = [fb.sL, fb.sR];
      const s = leastSquares(A, rhs);
      return {
        vx: s.x[0], vy: 0, omega: s.x[1],
        ata: s.ata, atb: s.atb, det: s.det, ok: s.ok, inv: s.inv,
        residuals: s.residuals.map((r, i) => Object.assign({}, r, {key: ['L', 'R'][i]})),
        closed: {vx: (fb.sL + fb.sR) / 2, omega: (fb.sR - fb.sL) / (2 * b)},
        extra: {b}
      };
    },

    /* 用当前逆解结果把正解的反馈量填成"理想无噪声"值 */
    fbFromInverse(res) {
      return {sL: res.wheels[0].speed, sR: res.wheels[1].speed};
    },

    /* 正解视图里每个轮子画什么：dir 是箭头方向，speed 是反馈，fitted 是刚体拟合值 */
    fbWheels(fb, solved, P) {
      const {b} = geom(P);
      return [
        {key: 'L', x: 0, y: b, steer: 0, dir: 0, speed: fb.sL, fitted: solved.vx - solved.omega * b},
        {key: 'R', x: 0, y: -b, steer: 0, dir: 0, speed: fb.sR, fitted: solved.vx + solved.omega * b}
      ];
    },

  };

  /* ---------------- 二、阿克曼（前轮转向 + 后轮差速） ---------------- */
  const ackermann = {
    id: 'ackermann',
    name: '阿克曼 · 前轮转向',
    short: '阿克曼',
    tag: '2 自由度 · 非完整约束',
    holonomic: false,
    summary: '前轮转向、后轮驱动（带差速器）。base_link 取在后轴中心（车辆动力学习惯），$v_y \\equiv 0$；四个轮子都近似纯滚动的关键在于"内侧轮转角更大"。',
    /* base_link = 后轴中心：后轮 (0, ±b)，前轮 (L, ±b) */
    layout(P) {
      const {b, L} = geom(P);
      return [
        {key: 'FL', label: '左前（转向）', x: L, y: b, kind: 'steer'},
        {key: 'FR', label: '右前（转向）', x: L, y: -b, kind: 'steer'},
        {key: 'RL', label: '左后（驱动）', x: 0, y: b, kind: 'fixed', dir: 0},
        {key: 'RR', label: '右后（驱动）', x: 0, y: -b, kind: 'fixed', dir: 0}
      ];
    },
    drawOffset(P) {
      return {x: -P.wheelbase / 2, y: 0};
    },
    inputs: [
      {key: 'vx', label: 'v', unit: 'm/s', min: -1, max: 1, step: 0.02, def: 0.5},
      {key: 'omega', label: 'ω', unit: 'rad/s', min: -2, max: 2, step: 0.02, def: 0.6}
    ],
    presets: [
      {id: 'forward', name: '直行', cmd: {vx: 0.5, vy: 0, omega: 0}},
      {id: 'arc', name: '左转弧线', cmd: {vx: 0.5, vy: 0, omega: 0.6}},
      {id: 'turn', name: '小半径转弯', cmd: {vx: 0.3, vy: 0, omega: 1.2}},
      {id: 'stop', name: '停车', cmd: {vx: 0, vy: 0, omega: 0}}
    ],
    fbSpec: [
      {id: 'sRL', label: '左后 s_RL', unit: 'm/s', min: -1.2, max: 1.2, step: 0.02, def: 0.41},
      {id: 'sRR', label: '右后 s_RR', unit: 'm/s', min: -1.2, max: 1.2, step: 0.02, def: 0.59},
      {id: 'delta', label: '前轮转角 δ', unit: '°', min: -45, max: 45, step: 1, def: 13}
    ],
    formula: {
      inverse: String.raw`\delta = \arctan\frac{\omega_z L}{v},\quad \delta_{L,R} = \arctan\frac{L}{R \mp b},\quad s_{RL,RR} = v \mp \omega_z\, b`,
      forward: String.raw`\begin{bmatrix} 1 & -b \\ 1 & +b \\ \tan\delta & -L \end{bmatrix}\begin{bmatrix} v \\ \omega_z \end{bmatrix} = \begin{bmatrix} s_{RL} \\ s_{RR} \\ 0 \end{bmatrix}`
    },
    fbGrid: {
      cols: [{key: '左后 RL'}, {key: '右后 RR'}, {key: '前轮转向'}],
      rows: [
        {label: '舵角', unit: '°', ids: [null, null, 'delta'], digits: 1},
        {label: '轮速', unit: 'm/s', ids: ['sRL', 'sRR', null], digits: 3}
      ]
    },

    inverse(cmd, P) {
      const {b, L, r} = geom(P);
      const v = cmd.vx;
      const w = cmd.omega;
      const radius = Math.abs(w) > 1e-6 ? v / w : null;       // 后轴中心到瞬心的距离（有符号）
      const delta = Math.abs(v) > 1e-6 ? Math.atan2(w * L, v) : 0;   // 单车模型 δ = atan(ωL/v)
      let dL = 0;
      let dR = 0;
      if (radius !== null) {
        dL = Math.atan2(L, radius - b);     // 左轮：内侧（R>0 时）
        dR = Math.atan2(L, radius + b);
      }
      const vRL = v - w * b;
      const vRR = v + w * b;
      /* 前轮是被拖着走的自由滚动轮：速度沿轮子方向的分量 */
      const frontSpeed = (d, y) => {
        const px = v - w * y;
        const py = w * L;
        return px * Math.cos(d) + py * Math.sin(d);
      };
      return {
        cmd: {vx: v, vy: 0, omega: w},
        wheels: [
          {key: 'FL', label: '左前', x: L, y: b, steer: dL, speed: frontSpeed(dL, b), joint: null, driven: false},
          {key: 'FR', label: '右前', x: L, y: -b, steer: dR, speed: frontSpeed(dR, -b), joint: null, driven: false},
          {key: 'RL', label: '左后', x: 0, y: b, steer: 0, speed: vRL, joint: K.wheelToJointRadPerSec(vRL, P), driven: true},
          {key: 'RR', label: '右后', x: 0, y: -b, steer: 0, speed: vRR, joint: K.wheelToJointRadPerSec(vRR, P), driven: true}
        ],
        icr: K.instantCenter(v, 0, w),
        extra: {radius, delta, L, b, r}
      };
    },

    forward(fb, P) {
      const {b, L} = geom(P);
      const d = K.degToRad(fb.delta);
      /* 3 个观测、2 个未知：后两轮各一条 + 转向几何一条（ω L = v tanδ） */
      const A = [[1, -b], [1, b], [Math.tan(d), -L]];
      const rhs = [fb.sRL, fb.sRR, 0];
      const s = leastSquares(A, rhs);
      const v = s.x[0];
      return {
        vx: v, vy: 0, omega: s.x[1],
        ata: s.ata, atb: s.atb, det: s.det, ok: s.ok, inv: s.inv,
        residuals: s.residuals.map((r, i) => Object.assign({}, r, {key: ['RL', 'RR', 'δ'][i]})),
        closed: {omegaDiff: (fb.sRR - fb.sRL) / (2 * b), omegaSteer: (v * Math.tan(d)) / L},
        extra: {b, L, delta: d}
      };
    },

    fbFromInverse(res) {
      return {sRL: res.wheels[2].speed, sRR: res.wheels[3].speed, delta: K.radToDeg(res.extra.delta)};
    },

    fbWheels(fb, solved, P) {
      const {b, L} = geom(P);
      const R = Math.abs(solved.omega) > 1e-6 ? solved.vx / solved.omega : null;
      const dL = R === null ? 0 : Math.atan2(L, R - b);
      const dR = R === null ? 0 : Math.atan2(L, R + b);
      const frontSpeed = (d, y) => (solved.vx - solved.omega * y) * Math.cos(d) + (solved.omega * L) * Math.sin(d);
      return [
        {key: 'FL', x: L, y: b, steer: dL, dir: dL, speed: frontSpeed(dL, b), fitted: null},
        {key: 'FR', x: L, y: -b, steer: dR, dir: dR, speed: frontSpeed(dR, -b), fitted: null},
        {key: 'RL', x: 0, y: b, steer: 0, dir: 0, speed: fb.sRL, fitted: solved.vx - solved.omega * b},
        {key: 'RR', x: 0, y: -b, steer: 0, dir: 0, speed: fb.sRR, fitted: solved.vx + solved.omega * b}
      ];
    },

  };

  /* ---------------- 三、麦克纳姆轮（全向） ---------------- */
  const mecanum = {
    id: 'mecanum',
    name: '全向 · 麦克纳姆轮',
    short: '麦轮',
    tag: '3 自由度 · 完整约束',
    holonomic: true,
    summary: '四个轮子固定不转向，靠辊子 45° 布置把横向运动"借"出来：轮子转速不变、方向不变，也能横移和斜行。整车是完整约束，$v_y \\neq 0$。',
    layout(P) {
      const {a, b} = geom(P);
      /* β 为有效滚动方向（垂直于辊子轴）与 +x 的夹角，X 型布置 */
      return [
        {key: 'FL', label: '左前', x: a, y: b, kind: 'mecanum', beta: -PI / 4},
        {key: 'FR', label: '右前', x: a, y: -b, kind: 'mecanum', beta: PI / 4},
        {key: 'RL', label: '左后', x: -a, y: b, kind: 'mecanum', beta: PI / 4},
        {key: 'RR', label: '右后', x: -a, y: -b, kind: 'mecanum', beta: -PI / 4}
      ];
    },
    inputs: [
      {key: 'vx', label: 'v_x', unit: 'm/s', min: -1, max: 1, step: 0.02, def: 0.5},
      {key: 'vy', label: 'v_y', unit: 'm/s', min: -1, max: 1, step: 0.02, def: 0},
      {key: 'omega', label: 'ω', unit: 'rad/s', min: -3, max: 3, step: 0.05, def: 0}
    ],
    presets: [
      {id: 'forward', name: '直行', cmd: {vx: 0.5, vy: 0, omega: 0}},
      {id: 'strafe', name: '横移', cmd: {vx: 0, vy: 0.4, omega: 0}},
      {id: 'diag', name: '斜行', cmd: {vx: 0.35, vy: 0.35, omega: 0}},
      {id: 'spin', name: '原地自转', cmd: {vx: 0, vy: 0, omega: 1.0}},
      {id: 'arc', name: '边走边转', cmd: {vx: 0.5, vy: 0, omega: 0.6}},
      {id: 'stop', name: '停车', cmd: {vx: 0, vy: 0, omega: 0}}
    ],
    fbSpec: [
      {id: 's0', label: 'FL 轮速', unit: 'm/s', min: -1.5, max: 1.5, step: 0.02, def: 0.5},
      {id: 's1', label: 'FR 轮速', unit: 'm/s', min: -1.5, max: 1.5, step: 0.02, def: 0.5},
      {id: 's2', label: 'RL 轮速', unit: 'm/s', min: -1.5, max: 1.5, step: 0.02, def: 0.5},
      {id: 's3', label: 'RR 轮速', unit: 'm/s', min: -1.5, max: 1.5, step: 0.02, def: 0.5}
    ],
    formula: {
      inverse: String.raw`s_i = \hat n_i\cdot\vec v_i,\quad \hat n_i = (\cos\beta_i,\ \sin\beta_i),\quad \beta_i = \pm 45^{\circ},\quad \dot\phi_i = \frac{s_i}{r\cos45^{\circ}}`,
      forward: String.raw`\boldsymbol{\xi} = (A^{\top}\!A)^{-1}A^{\top}\!b,\quad v_y = \frac{-s_0+s_1+s_2-s_3}{4\cos45^{\circ}}`
    },
    fbGrid: {
      cols: [{key: 'FL'}, {key: 'FR'}, {key: 'RL'}, {key: 'RR'}],
      rows: [{label: '轮速', unit: 'm/s', ids: ['s0', 's1', 's2', 's3'], digits: 3}]
    },

    /* 有效滚动方向 n̂_i = (cos β, sin β)，有效半径 r_eff = r cos45° */
    inverse(cmd, P) {
      const {a, b, r} = geom(P);
      const rEff = r * Math.cos(PI / 4);
      const wheels = this.layout(P).map(wheel => {
        const px = cmd.vx - cmd.omega * wheel.y;
        const py = cmd.vy + cmd.omega * wheel.x;
        const s = Math.cos(wheel.beta) * px + Math.sin(wheel.beta) * py;   // 沿有效滚动方向的线速度
        return {
          key: wheel.key, label: wheel.label, x: wheel.x, y: wheel.y,
          beta: wheel.beta, steer: null, speed: s,
          joint: s / rEff, rEff, px, py
        };
      });
      return {
        cmd: {vx: cmd.vx, vy: cmd.vy, omega: cmd.omega},
        wheels,
        icr: K.instantCenter(cmd.vx, cmd.vy, cmd.omega),
        extra: {rEff, betaDeg: 45}
      };
    },

    forward(fb, P) {
      const layout = this.layout(P);
      const speeds = [fb.s0, fb.s1, fb.s2, fb.s3];
      const A = layout.map(w => [
        Math.cos(w.beta),
        Math.sin(w.beta),
        w.x * Math.sin(w.beta) - w.y * Math.cos(w.beta)
      ]);
      const s = leastSquares(A, speeds);
      const residuals = s.residuals.map((r, i) => Object.assign({}, r, {key: layout[i].key}));
      /* 经典闭式解：4 轮转速的加减组合（注意 1/cos45°，因为 s_i 用的是有效半径） */
      const k = 1 / (4 * Math.cos(PI / 4));
      const ab = geom(P).a + geom(P).b;
      return {
        vx: s.x[0], vy: s.x[1], omega: s.x[2],
        ata: s.ata, atb: s.atb, det: s.det, ok: s.ok, inv: s.inv,
        residuals,
        closed: {
          vx: (speeds[0] + speeds[1] + speeds[2] + speeds[3]) * k,
          vy: (-speeds[0] + speeds[1] + speeds[2] - speeds[3]) * k,
          omega: (-speeds[0] + speeds[1] - speeds[2] + speeds[3]) * k / ab
        },
        extra: {speeds}
      };
    },

    fbFromInverse(res) {
      return {s0: res.wheels[0].speed, s1: res.wheels[1].speed, s2: res.wheels[2].speed, s3: res.wheels[3].speed};
    },

    fbWheels(fb, solved, P) {
      return this.layout(P).map((w, i) => ({
        key: w.key, x: w.x, y: w.y, steer: null, dir: w.beta,
        speed: fb['s' + i], fitted: solved.residuals[i] ? solved.residuals[i].pred : null,
        total: {x: solved.vx - solved.omega * w.y, y: solved.vy + solved.omega * w.x}
      }));
    },

  };

  /* ---------------- 四、四轮独立转向 + 独立驱动（4WIS4WID） ---------------- */
  const fourWheelSteer = {
    id: 'four_wheel_steer',
    name: '全向 · 四轮四转',
    short: '4WIS4WID',
    tag: '3 自由度 · 8 电机',
    holonomic: true,
    summary: '每个轮子一个驱动电机 + 一个转向电机：舵角决定"往哪滚"，轮速决定"滚多快"。任意平面运动都能实现，代价是正解必须靠最小二乘把 8 个观测拟合到 3 个未知量。',
    layout(P) {
      const {a, b} = geom(P);
      return [
        {key: 'FL', label: '左前', x: a, y: b, kind: 'steer', drive: 'drive_2', steerMotor: 'steer_6'},
        {key: 'FR', label: '右前', x: a, y: -b, kind: 'steer', drive: 'drive_1', steerMotor: 'steer_5'},
        {key: 'RL', label: '左后', x: -a, y: b, kind: 'steer', drive: 'drive_3', steerMotor: 'steer_7'},
        {key: 'RR', label: '右后', x: -a, y: -b, kind: 'steer', drive: 'drive_4', steerMotor: 'steer_8'}
      ];
    },
    inputs: [
      {key: 'vx', label: 'v_x', unit: 'm/s', min: -1, max: 1, step: 0.02, def: 0.5},
      {key: 'vy', label: 'v_y', unit: 'm/s', min: -1, max: 1, step: 0.02, def: 0},
      {key: 'omega', label: 'ω', unit: 'rad/s', min: -3, max: 3, step: 0.05, def: 0}
    ],
    presets: [
      {id: 'forward', name: '直行', cmd: {vx: 0.5, vy: 0, omega: 0}},
      {id: 'strafe', name: '横移', cmd: {vx: 0, vy: 0.4, omega: 0}},
      {id: 'spin', name: '原地自转', cmd: {vx: 0, vy: 0, omega: 1.0}},
      {id: 'diag', name: '斜行', cmd: {vx: 0.35, vy: 0.35, omega: 0}},
      {id: 'arc', name: '边走边转', cmd: {vx: 0.5, vy: 0, omega: 0.6}},
      {id: 'stop', name: '停车', cmd: {vx: 0, vy: 0, omega: 0}}
    ],
    fbSpec: [
      {id: 'a0', label: 'FL 舵角', unit: '°', min: -180, max: 180, step: 1, def: 0},
      {id: 's0', label: 'FL 轮速', unit: 'm/s', min: -1.2, max: 1.2, step: 0.02, def: 0.5},
      {id: 'a1', label: 'FR 舵角', unit: '°', min: -180, max: 180, step: 1, def: 0},
      {id: 's1', label: 'FR 轮速', unit: 'm/s', min: -1.2, max: 1.2, step: 0.02, def: 0.5},
      {id: 'a2', label: 'RL 舵角', unit: '°', min: -180, max: 180, step: 1, def: 0},
      {id: 's2', label: 'RL 轮速', unit: 'm/s', min: -1.2, max: 1.2, step: 0.02, def: 0.5},
      {id: 'a3', label: 'RR 舵角', unit: '°', min: -180, max: 180, step: 1, def: 0},
      {id: 's3', label: 'RR 轮速', unit: 'm/s', min: -1.2, max: 1.2, step: 0.02, def: 0.5}
    ],
    formula: {
      inverse: String.raw`\vec v_i = \vec v_O + \vec\omega\times\vec r_i,\quad \alpha_i = \operatorname{atan2}(v_{iy},\ v_{ix}),\quad \dot\phi_i = \frac{\|\vec v_i\|}{r}`,
      forward: String.raw`A\,\boldsymbol{\xi} = \mathbf b,\quad \boldsymbol{\xi} = A^{+} \mathbf b = \begin{bmatrix} v_x \\ v_y \\ \omega_z \end{bmatrix}`
    },
    fbGrid: {
      cols: [
        {key: 'FL', sub: 'drive_2 / steer_6'},
        {key: 'FR', sub: 'drive_1 / steer_5'},
        {key: 'RL', sub: 'drive_3 / steer_7'},
        {key: 'RR', sub: 'drive_4 / steer_8'}
      ],
      rows: [
        {label: '舵角 α', unit: '°', ids: ['a0', 'a1', 'a2', 'a3'], digits: 1},
        {label: '轮速 s', unit: 'm/s', ids: ['s0', 's1', 's2', 's3'], digits: 3}
      ]
    },

    inverse(cmd, P, opts) {
      const policy = (opts && opts.policy) || 'continuous';
      const raw = K.inverseKinematics(cmd.vx, cmd.vy, cmd.omega, P);
      const out = K.applySteerPolicy(raw, policy, P);
      return {
        cmd: {vx: cmd.vx, vy: cmd.vy, omega: cmd.omega},
        wheels: out.wheels.map(w => Object.assign({}, w, {
          x: w.xOff, y: w.yOff, steer: w.angle, joint: K.wheelToJointRadPerSec(w.speed, P)
        })),
        icr: raw.icr,
        extra: {policy, flipped: out.wheels.filter(w => w.flipped).length}
      };
    },

    forward(fb, P) {
      const angles = [0, 1, 2, 3].map(i => K.degToRad(fb['a' + i]));
      const speeds = [0, 1, 2, 3].map(i => fb['s' + i]);
      const solved = K.solveBodyVelocity(speeds, angles, P);
      return {
        vx: solved.vx, vy: solved.vy, omega: solved.omega,
        ata: solved.ata, atb: solved.atb, det: solved.det, ok: solved.ok, inv: solved.inv,
        residuals: solved.residuals.map((r, i) => Object.assign({}, r, {
          key: this.layout(P)[i].key,
          obs: Math.hypot(r.obsX, r.obsY),
          pred: Math.hypot(r.predX, r.predY),
          err: r.magnitude
        })),
        closed: solved.closed,
        extra: {angles, speeds}
      };
    },

    fbFromInverse(res) {
      const fb = {};
      res.wheels.forEach((w, i) => {
        fb['a' + i] = K.radToDeg(w.angle);
        fb['s' + i] = w.speed;
      });
      return fb;
    },

    fbWheels(fb, solved, P) {
      return this.layout(P).map((w, i) => {
        const r = solved.residuals[i];
        return {
          key: w.key, x: w.x, y: w.y, steer: K.degToRad(fb['a' + i]), dir: K.degToRad(fb['a' + i]),
          speed: fb['s' + i], fitted: r ? Math.hypot(r.predX, r.predY) : null
        };
      });
    },

  };

  const MODELS = [differential, ackermann, mecanum, fourWheelSteer];

  const API = {
    MODELS,
    byId: id => MODELS.find(m => m.id === id) || fourWheelSteer,
    leastSquares, geom,
    fx, sgn, deg, degT, bmat, bvec
  };

  root.ChassisModels = API;
  if (typeof module !== 'undefined' && module.exports) module.exports = API;
})(typeof globalThis !== 'undefined' ? globalThis : this);
