/**
 * vec3.js — 純原生 JS 三維向量、四元數與 3×3 對稱矩陣運算庫
 * 不依賴 Three.js，確保瀏覽器渲染層與 Node.js 科學測試共用完全相同的物理運算核心。
 */

export function vec3(x = 0, y = 0, z = 0) {
  return { x, y, z };
}

export function clone3(a) {
  return { x: a.x, y: a.y, z: a.z };
}

export function add3(a, b) {
  return { x: a.x + b.x, y: a.y + b.y, z: a.z + b.z };
}

export function sub3(a, b) {
  return { x: a.x - b.x, y: a.y - b.y, z: a.z - b.z };
}

export function scale3(a, s) {
  return { x: a.x * s, y: a.y * s, z: a.z * s };
}

export function addScaled3(a, b, s) {
  return { x: a.x + b.x * s, y: a.y + b.y * s, z: a.z + b.z * s };
}

export function dot3(a, b) {
  return a.x * b.x + a.y * b.y + a.z * b.z;
}

export function cross3(a, b) {
  return {
    x: a.y * b.z - a.z * b.y,
    y: a.z * b.x - a.x * b.z,
    z: a.x * b.y - a.y * b.x
  };
}

export function lenSq3(a) {
  return a.x * a.x + a.y * a.y + a.z * a.z;
}

export function len3(a) {
  return Math.sqrt(a.x * a.x + a.y * a.y + a.z * a.z);
}

export function norm3(a) {
  const l = len3(a);
  if (l < 1e-12) return { x: 0, y: 0, z: 0 };
  return { x: a.x / l, y: a.y / l, z: a.z / l };
}

export function dist3(a, b) {
  return len3(sub3(a, b));
}

export function clamp(v, lo, hi) {
  return v < lo ? lo : v > hi ? hi : v;
}

// --- Quaternions (x, y, z, w) ---

export function quatIdentity() {
  return { x: 0, y: 0, z: 0, w: 1 };
}

export function quatNormalize(q) {
  const l = Math.hypot(q.x, q.y, q.z, q.w);
  if (l < 1e-12) return { x: 0, y: 0, z: 0, w: 1 };
  return { x: q.x / l, y: q.y / l, z: q.z / l, w: q.w / l };
}

export function quatConj(q) {
  return { x: -q.x, y: -q.y, z: -q.z, w: q.w };
}

export function quatMul(a, b) {
  return {
    x: a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
    y: a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
    z: a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
    w: a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z
  };
}

/** Rotate vector v from body frame to world frame by unit quaternion q */
export function quatRotateVec(q, v) {
  // v' = v + 2 * q_vec x (q_vec x v + q.w * v)
  const qx = q.x, qy = q.y, qz = q.z, qw = q.w;
  const tx = 2 * (qy * v.z - qz * v.y);
  const ty = 2 * (qz * v.x - qx * v.z);
  const tz = 2 * (qx * v.y - qy * v.x);
  return {
    x: v.x + qw * tx + (qy * tz - qz * ty),
    y: v.y + qw * ty + (qz * tx - qx * tz),
    z: v.z + qw * tz + (qx * ty - qy * tx)
  };
}

/** Rotate vector v from world frame to body frame by q^{-1} */
export function quatInvRotateVec(q, v) {
  return quatRotateVec(quatConj(q), v);
}

/**
 * Create quaternion from intrinsic Y-X-Z Euler angles:
 * yaw (around +Y), pitch (around +X, positive = nose -Z up), roll (around +Z)
 */
export function quatFromEulerYXZ(pitch, yaw, roll) {
  const c1 = Math.cos(yaw * 0.5), s1 = Math.sin(yaw * 0.5);
  const c2 = Math.cos(pitch * 0.5), s2 = Math.sin(pitch * 0.5);
  const c3 = Math.cos(roll * 0.5), s3 = Math.sin(roll * 0.5);
  return quatNormalize({
    x: c1 * s2 * c3 + s1 * c2 * s3,
    y: s1 * c2 * c3 - c1 * s2 * s3,
    z: c1 * c2 * s3 - s1 * s2 * c3,
    w: c1 * c2 * c3 + s1 * s2 * s3
  });
}

/**
 * Extract pitch, yaw, roll (rad) in YXZ convention from unit quaternion q.
 * Body frame: +X right, +Y up, -Z nose (upwind), +Z aft (downwind).
 * Positive pitch = nose up; positive yaw = nose left (+Y CCW); positive roll = right wing up.
 */
export function eulerYXZFromQuat(q) {
  // Forward (nose) vector in world = R * (0, 0, -1)
  const nose = quatRotateVec(q, { x: 0, y: 0, z: -1 });
  const right = quatRotateVec(q, { x: 1, y: 0, z: 0 });
  const up = quatRotateVec(q, { x: 0, y: 1, z: 0 });

  const pitch = Math.asin(clamp(nose.y, -1, 1));
  const yaw = Math.atan2(-nose.x, -nose.z); // 0 when nose points to -Z
  const roll = Math.atan2(right.y, up.y);
  return { pitch, yaw, roll };
}

/**
 * Time derivative of quaternion q given world-frame angular velocity omega:
 * dq/dt = 0.5 * (omega_quat * q)
 */
export function quatDerivativeWorld(q, omegaWorld) {
  const wq = { x: omegaWorld.x, y: omegaWorld.y, z: omegaWorld.z, w: 0 };
  const prod = quatMul(wq, q);
  return {
    x: 0.5 * prod.x,
    y: 0.5 * prod.y,
    z: 0.5 * prod.z,
    w: 0.5 * prod.w
  };
}

// --- 3x3 Matrix Operations (row-major 9-element array) ---

export function mat3Zero() {
  return [0, 0, 0, 0, 0, 0, 0, 0, 0];
}

export function mat3MulVec(m, v) {
  return {
    x: m[0] * v.x + m[1] * v.y + m[2] * v.z,
    y: m[3] * v.x + m[4] * v.y + m[5] * v.z,
    z: m[6] * v.x + m[7] * v.y + m[8] * v.z
  };
}

export function mat3Inv(m) {
  const a00 = m[0], a01 = m[1], a02 = m[2];
  const a10 = m[3], a11 = m[4], a12 = m[5];
  const a20 = m[6], a21 = m[7], a22 = m[8];

  const b01 = a22 * a11 - a12 * a21;
  const b11 = -a22 * a10 + a12 * a20;
  const b21 = a21 * a10 - a11 * a20;

  let det = a00 * b01 + a01 * b11 + a02 * b21;
  if (Math.abs(det) < 1e-18) {
    // Fallback diagonal regularized inverse
    return [
      1 / Math.max(a00, 1e-6), 0, 0,
      0, 1 / Math.max(a11, 1e-6), 0,
      0, 0, 1 / Math.max(a22, 1e-6)
    ];
  }
  det = 1.0 / det;
  return [
    b01 * det,
    (-a22 * a01 + a02 * a21) * det,
    (a12 * a01 - a02 * a11) * det,
    b11 * det,
    (a22 * a00 - a02 * a20) * det,
    (-a12 * a00 + a02 * a10) * det,
    b21 * det,
    (-a21 * a00 + a01 * a20) * det,
    (a11 * a00 - a01 * a10) * det
  ];
}
