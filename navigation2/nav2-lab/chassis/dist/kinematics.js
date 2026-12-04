/* 四轮独立转向（4WS）全向底盘运动学 —— 浏览器教学实现。
 * 公式与 src/qilin_robot/chassis_node + chassis_base.cpp 一致：
 *   逆解 kinematics3D():  vx_i = vx - w*y_i, vy_i = vy + w*x_i, theta_i = atan2(vy_i, vx_i), v_i = |v_i|
 *   正解 solveBodyVelocityFromWheelTwist(): 四组 (theta_i, v_i) 对 (vx, vy, w) 做最小二乘
 * 纯函数，可在 Node 中直接测试；不连接 ROS。 */
(function (root) {
  'use strict';

  const DEFAULTS = Object.freeze({
    wheelbase: 0.40,            // m，轴距 L
    trackWidth: 0.36,           // m，轮距 W
    wheelRadius: 0.055,         // m，轮半径 r
    encoderResolution: 10000,   // pulse / rev（实车码盘确认值；chassis_base 的 C++ 默认仍是 8192，需在 yaml 显式覆盖）
    gearRatio: 1.0,             // 轮电机减速比
    maxLinearVelocity: 1.0,     // m/s，同时用作单轮缘线速度限幅
    maxAngularVelocity: 3.0,    // rad/s
    maxWheelSpeed: 25.0,        // rad/s，轮关节角速度上限
    controlFrequency: 50.0,     // Hz
    cmdTimeout: 0.5,            // s
    steerFoldMargin: 0.18,      // rad，折返策略边界裕量
    steerBranchHysteresis: 0.22 // rad，theta / theta+pi 支路迟滞
  });

  /* 轮序与电机拓扑：0 FL, 1 FR, 2 RL, 3 RR（与 kinematics3D 的数组索引一致）。
   * drive_ / steer_ 编号来自 qilin_chassis_keya.yaml: node 布局 FR=1/5, FL=2/6, RL=3/7, RR=4/8。 */
  const WHEELS = Object.freeze([
    Object.freeze({index: 0, key: 'FL', label: '左前', drive: 'drive_2', steer: 'steer_6'}),
    Object.freeze({index: 1, key: 'FR', label: '右前', drive: 'drive_1', steer: 'steer_5'}),
    Object.freeze({index: 2, key: 'RL', label: '左后', drive: 'drive_3', steer: 'steer_7'}),
    Object.freeze({index: 3, key: 'RR', label: '右后', drive: 'drive_4', steer: 'steer_8'})
  ]);

  const PI = Math.PI;
  const TAU = 2 * PI;
  const clamp = (v, lo, hi) => (v < lo ? lo : v > hi ? hi : v);
  const radToDeg = rad => (rad * 180) / PI;
  const degToRad = deg => (deg * PI) / 180;

  /* 归一到 [-pi, pi)；与 C++ wrap_pi 只差 ±pi 这一点（两侧等价） */
  function wrapPi(a) {
    let r = (a + PI) % TAU;
    if (r < 0) r += TAU;
    return r - PI;
  }

  /* 与 C++ shortestAngularDifference 相同：比 remainder 更稳 */
  function shortestAngularDifference(from, to) {
    return Math.atan2(Math.sin(to - from), Math.cos(to - from));
  }

  function withParams(params) {
    return Object.assign({}, DEFAULTS, params || {});
  }

  /* computeWheelOffsets(): x 前、y 左；对称近似，实车 CAD 前后不对称未建模 */
  function wheelOffsets(params) {
    const p = withParams(params);
    const halfTrack = p.trackWidth / 2;
    const halfBase = p.wheelbase / 2;
    return [
      {side: 'L', end: 'F', x: halfBase, y: halfTrack},
      {side: 'R', end: 'F', x: halfBase, y: -halfTrack},
      {side: 'L', end: 'R', x: -halfBase, y: halfTrack},
      {side: 'R', end: 'R', x: -halfBase, y: -halfTrack}
    ];
  }

  /* 瞬心（ICR）：车体速度为零的点。vx - w*y = 0, vy + w*x = 0 */
  function instantCenter(vx, vy, omega) {
    if (Math.abs(omega) < 1e-6) return null;
    return {x: -vy / omega, y: vx / omega, radius: Math.hypot(vx, vy) / Math.abs(omega)};
  }

  /* ---------------- 逆解：cmd_vel -> 4 舵角 + 4 轮速 ---------------- */
  function inverseKinematics(vx, vy, omega, params) {
    const p = withParams(params);
    const offsets = wheelOffsets(p);
    const wheels = offsets.map((offset, i) => {
      const vxPoint = vx - omega * offset.y;
      const vyPoint = vy + omega * offset.x;
      const raw = Math.hypot(vxPoint, vyPoint);
      const angle = raw > 1e-6 ? Math.atan2(vyPoint, vxPoint) : 0;
      return {
        index: i,
        key: WHEELS[i].key,
        xOff: offset.x,
        yOff: offset.y,
        vxPoint,
        vyPoint,
        angle,
        speed: clamp(raw, -p.maxLinearVelocity, p.maxLinearVelocity),
        rawSpeed: raw,
        clamped: raw > p.maxLinearVelocity,
        flipped: false
      };
    });
    return {vx, vy, omega, wheels, icr: instantCenter(vx, vy, omega)};
  }

  /* steering_limit_enable = true -> MechanicalLimited：
   * 超出 [min, max] 就翻到 theta+pi 并反号轮速，再硬限幅。 */
  function applyMechanicalLimited(wheels, minAngle, maxAngle) {
    return wheels.map(w => {
      let angle = wrapPi(w.angle);
      let speed = w.speed;
      let flipped = false;
      if (angle > maxAngle || angle < minAngle) {
        angle = wrapPi(angle + PI);
        speed = -speed;
        flipped = true;
        if (angle > maxAngle) angle = maxAngle;
        if (angle < minAngle) angle = minAngle;
      }
      return Object.assign({}, w, {angle, speed, flipped});
    });
  }

  /* steering_fold_position = true -> FoldedMinimalRotation：
   * 折到 ±90° 以内并反号轮速；±90° 附近留平台，避免 +89 与 -89 之间来回大回转。 */
  function applyFold(wheels, foldMarginRad) {
    const halfPi = PI / 2;
    const margin = Math.max(foldMarginRad, 0);
    return wheels.map(w => {
      let a = wrapPi(w.angle);
      let speed = w.speed;
      let flipped = false;
      if (a > PI - margin) return Object.assign({}, w, {angle: 0, speed: -speed, flipped: true});
      if (a < -PI + margin) return Object.assign({}, w, {angle: 0, speed: -speed, flipped: true});
      if (a > halfPi - margin && a < halfPi + margin) return Object.assign({}, w, {angle: halfPi, speed});
      if (a < -halfPi + margin && a > -halfPi - margin) return Object.assign({}, w, {angle: -halfPi, speed});
      if (a > halfPi + margin) { a -= PI; speed = -speed; flipped = true; }
      else if (a < -halfPi - margin) { a += PI; speed = -speed; flipped = true; }
      return Object.assign({}, w, {angle: a, speed, flipped});
    });
  }

  /* 默认策略 ContinuousJoint：保留 atan2 的真实角度，轮速不反号（0–360° 连续舵关节）。 */
  function applySteerPolicy(result, policy, params) {
    const p = withParams(params);
    const minAngle = p.minSteeringAngle !== undefined ? p.minSteeringAngle : -1.57;
    const maxAngle = p.maxSteeringAngle !== undefined ? p.maxSteeringAngle : 1.57;
    let wheels = result.wheels;
    if (policy === 'mechanical') wheels = applyMechanicalLimited(wheels, minAngle, maxAngle);
    else if (policy === 'fold') wheels = applyFold(wheels, p.steerFoldMargin);
    return Object.assign({}, result, {policy: policy || 'continuous', wheels});
  }

  /* 轮缘线速度 m/s -> 关节角速度 rad/s（chassis_node: wheel_speed / wheel_radius，再限幅） */
  function wheelToJointRadPerSec(speed, params) {
    const p = withParams(params);
    return clamp(speed / p.wheelRadius, -p.maxWheelSpeed, p.maxWheelSpeed);
  }

  /* 关节 rad/s -> 电机 rpm（keya_joint_units.hpp: joint_rad_s * gear_ratio -> rpm） */
  function jointToMotorRpm(jointRadPerSec, params) {
    const p = withParams(params);
    return (jointRadPerSec * p.gearRatio * 60) / TAU;
  }

  /* ---------------- 正解：4 组 (theta, v) -> (vx, vy, w) ---------------- */

  /* 与 C++ invertMatrix3x3 逐行等价，返回行列式；inv 就地写入 */
  function invertMatrix3x3(m) {
    const inv = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
    const det =
      m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) -
      m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
      m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    if (Math.abs(det) < 1e-9) return {det, inv, ok: false};
    const id = 1 / det;
    inv[0][0] = (m[1][1] * m[2][2] - m[1][2] * m[2][1]) * id;
    inv[0][1] = (m[0][2] * m[2][1] - m[0][1] * m[2][2]) * id;
    inv[0][2] = (m[0][1] * m[1][2] - m[0][2] * m[1][1]) * id;
    inv[1][0] = (m[1][2] * m[2][0] - m[1][0] * m[2][2]) * id;
    inv[1][1] = (m[0][0] * m[2][2] - m[0][2] * m[2][0]) * id;
    inv[1][2] = (m[0][2] * m[1][0] - m[0][0] * m[1][2]) * id;
    inv[2][0] = (m[1][0] * m[2][1] - m[1][1] * m[2][0]) * id;
    inv[2][1] = (m[0][1] * m[2][0] - m[0][0] * m[2][1]) * id;
    inv[2][2] = (m[0][0] * m[1][1] - m[0][1] * m[1][0]) * id;
    return {det, inv, ok: true};
  }

  /* 刚体约束：  vx - w*y_i = v_i*cos(theta_i)   /   vy + w*x_i = v_i*sin(theta_i)
   * 4 个轮子给出 8 个观测、3 个未知量，法方程 A^T A x = A^T b */
  function solveBodyVelocity(wheelSpeeds, steeringAngles, params) {
    const p = withParams(params);
    const offsets = wheelOffsets(p);
    const n = Math.min(wheelSpeeds.length, steeringAngles.length, 4);
    const ata = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
    const atb = [0, 0, 0];

    for (let i = 0; i < n; i += 1) {
      const c = Math.cos(steeringAngles[i]);
      const s = Math.sin(steeringAngles[i]);
      const v = wheelSpeeds[i];
      const xi = offsets[i].x;
      const yi = offsets[i].y;
      ata[0][0] += 1; ata[0][2] -= yi; atb[0] += v * c;
      ata[1][1] += 1; ata[1][2] += xi; atb[1] += v * s;
      ata[2][0] -= yi; ata[2][1] += xi; ata[2][2] += xi * xi + yi * yi;
      atb[2] += v * (xi * s - yi * c);
    }

    const solution = invertMatrix3x3(ata);
    let vx = 0;
    let vy = 0;
    let omega = 0;
    if (solution.ok && n > 0) {
      vx = solution.inv[0][0] * atb[0] + solution.inv[0][1] * atb[1] + solution.inv[0][2] * atb[2];
      vy = solution.inv[1][0] * atb[0] + solution.inv[1][1] * atb[1] + solution.inv[1][2] * atb[2];
      omega = solution.inv[2][0] * atb[0] + solution.inv[2][1] * atb[1] + solution.inv[2][2] * atb[2];
    }

    /* 每个轮的观测值与拟合值之差，用来看“四个轮子自相矛盾时最小二乘怎么折中” */
    const residuals = [];
    for (let i = 0; i < n; i += 1) {
      const obsX = wheelSpeeds[i] * Math.cos(steeringAngles[i]);
      const obsY = wheelSpeeds[i] * Math.sin(steeringAngles[i]);
      const predX = vx - omega * offsets[i].y;
      const predY = vy + omega * offsets[i].x;
      residuals.push({
        index: i, obsX, obsY, predX, predY,
        ex: obsX - predX, ey: obsY - predY,
        magnitude: Math.hypot(obsX - predX, obsY - predY)
      });
    }

    return {
      vx, vy, omega,
      speed: Math.hypot(vx, vy),
      ata, atb, inv: solution.inv, det: solution.det,
      ok: solution.ok && n > 0,
      used: n, residuals,
      /* 对称底盘下 A^T A 是对角阵，闭式解与矩阵解一致 */
      closed: {
        vx: sum(n, i => wheelSpeeds[i] * Math.cos(steeringAngles[i])) / n,
        vy: sum(n, i => wheelSpeeds[i] * Math.sin(steeringAngles[i])) / n,
        omega: sum(n, i => wheelSpeeds[i] * (offsets[i].x * Math.sin(steeringAngles[i]) - offsets[i].y * Math.cos(steeringAngles[i]))) /
          sum(n, i => offsets[i].x * offsets[i].x + offsets[i].y * offsets[i].y)
      }
    };
  }

  function sum(n, fn) {
    let total = 0;
    for (let i = 0; i < n; i += 1) total += fn(i);
    return total;
  }

  /* 编码器量化：每 tick 位移 2*pi*r / 分辨率（10000 时约 3.46e-5 m），delta_t 内的速度分辨率即 tick/dt */
  function distancePerTick(params) {
    const p = withParams(params);
    return (TAU * p.wheelRadius) / p.encoderResolution;
  }

  function quantizeSpeed(speed, dt, params) {
    const step = distancePerTick(params) / dt;
    return Math.round(speed / step) * step;
  }

  /* integrateOdometryBodyTwist()：机体速度按当前 yaw 旋到世界系，一阶欧拉积分 */
  function integrateOdometry(pose, vx, vy, omega, dt) {
    if (dt <= 0) return Object.assign({}, pose);
    const c = Math.cos(pose.yaw);
    const s = Math.sin(pose.yaw);
    return {
      x: pose.x + (vx * c - vy * s) * dt,
      y: pose.y + (vx * s + vy * c) * dt,
      yaw: wrapPi(pose.yaw + omega * dt)
    };
  }

  const API = {
    DEFAULTS, WHEELS, PI, TAU,
    clamp, wrapPi, shortestAngularDifference, radToDeg, degToRad,
    wheelOffsets, instantCenter, inverseKinematics,
    applyMechanicalLimited, applyFold, applySteerPolicy,
    wheelToJointRadPerSec, jointToMotorRpm,
    invertMatrix3x3, solveBodyVelocity,
    distancePerTick, quantizeSpeed, integrateOdometry
  };

  root.ChassisKinematics = API;
  if (typeof module !== 'undefined' && module.exports) module.exports = API;
})(typeof globalThis !== 'undefined' ? globalThis : this);
