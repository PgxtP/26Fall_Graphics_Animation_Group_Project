import { computePathLength, jointDistance } from './path-planner.js';

/**
 * 路径三步后处理。
 *
 *   原始路点（关节角弧度 number[][]）
 *     → shortcutPath        贪心捷径裁剪（逐段 isEdgeFree 验证）
 *     → smoothPathBSpline   均匀三次 B 样条平滑（首尾夹持）
 *     → timeParameterizePath 三次/五次时间参数化（速度、加速度限幅）
 *     → postProcessPath     1° 弧长强制重验；失败时回退到已验证的捷径/原始路径
 *
 * 设计原则：本模块不 import three，也不直接改动机器人；所有碰撞判断都通过
 * 传入的 checker（createCSpaceChecker）完成，因此可以在 Node 测试中独立运行。
 */

const DEFAULT_VERIFY_STEP_RAD = Math.PI / 180; // 1° 弧长
const DEFAULT_SAMPLES_PER_SEGMENT = 8;
const DEFAULT_MAX_POINTS = 240;
const DEFAULT_EDGE_STEP_RAD = 0.05;

function clonePath(pathQ) {
  return Array.isArray(pathQ) ? pathQ.map((q) => (Array.isArray(q) ? q.slice() : q)) : [];
}

function isFiniteConfiguration(q) {
  return Array.isArray(q) && q.length > 0 && q.every(Number.isFinite);
}

function isFinitePath(pathQ) {
  if (!Array.isArray(pathQ) || pathQ.length === 0) return false;
  const dimension = pathQ[0]?.length;
  if (!Number.isInteger(dimension) || dimension === 0) return false;
  return pathQ.every((q) => isFiniteConfiguration(q) && q.length === dimension);
}

function normalizeStep(value, fallback = DEFAULT_VERIFY_STEP_RAD) {
  const number = Number(value);
  return Number.isFinite(number) && number > 0 ? number : fallback;
}

function edgeFree(checker, qA, qB, stepRad) {
  if (!checker || typeof checker.isEdgeFree !== 'function') return false;
  try {
    const result = checker.isEdgeFree(qA, qB, stepRad);
    return result === true || result?.free === true;
  } catch {
    return false;
  }
}

function configurationFree(checker, q) {
  if (!checker || typeof checker.isConfigFree !== 'function') return true;
  try {
    const result = checker.isConfigFree(q);
    return result === true || result?.free === true;
  } catch {
    return false;
  }
}

function sameConfiguration(a, b, tolerance = 1e-9) {
  if (!Array.isArray(a) || !Array.isArray(b) || a.length !== b.length) return false;
  return a.every((value, index) => Math.abs(value - b[index]) <= tolerance);
}

function dedupeConsecutive(pathQ, tolerance = 1e-9) {
  const out = [];
  for (const q of pathQ) {
    if (out.length === 0 || !sameConfiguration(out[out.length - 1], q, tolerance)) out.push(q.slice());
  }
  return out;
}

function resultFailure(reason, pathQ = []) {
  return {
    ok: false,
    path: clonePath(pathQ),
    reason,
  };
}

/**
 * 第 1 步：贪心捷径裁剪。
 * 从当前锚点出发，尝试与最远的路点直连；直连边必须通过 checker.isEdgeFree。
 * 这样只删除冗余路点，不改变起终点，也不会降低碰撞安全性。
 *
 * @param {number[][]} pathQ
 * @param {{isEdgeFree:Function, defaultEdgeStep?:number}} checker
 * @param {object} [options] - { edgeStepRad, maxIterations }
 * @returns {{ok:boolean, path:number[][], originalPath:number[][], beforeLength:number, afterLength:number, removedPoints:number, iterations:number, reason:string}}
 */
export function shortcutPath(pathQ, checker, options = {}) {
  if (!isFinitePath(pathQ)) return resultFailure('路径必须是维度一致的非空关节角点列');
  if (!checker || typeof checker.isEdgeFree !== 'function') return resultFailure('缺少 isEdgeFree 碰撞查询器');

  const original = clonePath(pathQ);
  const beforeLength = computePathLength(original);
  if (original.length <= 2) {
    return {
      ok: true,
      path: original,
      originalPath: original,
      beforeLength,
      afterLength: beforeLength,
      removedPoints: 0,
      iterations: 0,
      reason: 'ok',
    };
  }

  const stepRad = normalizeStep(
    options.edgeStepRad ?? options.stepRad ?? checker.defaultEdgeStep,
    DEFAULT_EDGE_STEP_RAD,
  );
  const maxIterations = Math.max(1, Number(options.maxIterations) || original.length * original.length * 2);
  const out = [original[0].slice()];
  let anchor = 0;
  let iterations = 0;

  while (anchor < original.length - 1 && iterations < maxIterations) {
    let next = anchor + 1;
    for (let candidate = original.length - 1; candidate > anchor + 1; candidate -= 1) {
      iterations += 1;
      if (edgeFree(checker, original[anchor], original[candidate], stepRad)) {
        next = candidate;
        break;
      }
      if (iterations >= maxIterations) break;
    }
    out.push(original[next].slice());
    anchor = next;
  }

  // 理论上 anchor 会到终点；这里防御 maxIterations 提前耗尽。
  if (!sameConfiguration(out[out.length - 1], original[original.length - 1])) {
    out.push(original[original.length - 1].slice());
  }

  const deduped = dedupeConsecutive(out);
  return {
    ok: true,
    path: deduped,
    originalPath: original,
    beforeLength,
    afterLength: computePathLength(deduped),
    removedPoints: original.length - deduped.length,
    iterations,
    reason: 'ok',
  };
}

// ---------------------------------------------------------------------------
// 均匀 B 样条
// ---------------------------------------------------------------------------

function buildClampedKnots(count, degree) {
  const knots = new Array(count + degree + 1).fill(0);
  for (let i = 0; i <= degree; i += 1) knots[i] = 0;
  for (let i = count; i < knots.length; i += 1) knots[i] = 1;
  const interior = count - degree - 1;
  for (let i = 1; i <= interior; i += 1) {
    knots[degree + i] = i / (interior + 1);
  }
  return knots;
}

function findSpan(count, degree, u, knots) {
  if (u >= knots[count]) return count - 1;
  if (u <= knots[degree]) return degree;
  let low = degree;
  let high = count;
  let mid = Math.floor((low + high) / 2);
  while (u < knots[mid] || u >= knots[mid + 1]) {
    if (u < knots[mid]) high = mid;
    else low = mid;
    mid = Math.floor((low + high) / 2);
    if (mid === low && mid === high) break;
  }
  return Math.min(count - 1, Math.max(degree, mid));
}

function deBoor(span, u, degree, controlPoints, knots) {
  const point = [];
  for (let j = 0; j <= degree; j += 1) {
    point[j] = controlPoints[span - degree + j].slice();
  }
  for (let r = 1; r <= degree; r += 1) {
    for (let j = degree; j >= r; j -= 1) {
      const denominator = knots[span + 1 + j - r] - knots[span + j - degree];
      const alpha = denominator > 1e-12 ? (u - knots[span + j - degree]) / denominator : 0;
      for (let k = 0; k < point[j].length; k += 1) {
        point[j][k] = (1 - alpha) * point[j - 1][k] + alpha * point[j][k];
      }
    }
  }
  return point[degree];
}

/**
 * 第 2 步：均匀 B 样条平滑。
 * 采用夹持（clamped）均匀 B 样条：首尾控制点被曲线精确通过，中间控制点只起
 * 引导作用，因此曲线是“贴着折线”的平滑近似，不会像插值样条那样过冲。
 *
 * @param {number[][]} pathQ
 * @param {object} [options] - { degree, samplesPerSegment, maxPoints }
 * @returns {{ok:boolean, path:number[][], controlPoints:number[][], degree:number, samplesPerSegment:number, reason:string}}
 */
export function smoothPathBSpline(pathQ, options = {}) {
  if (!isFinitePath(pathQ)) return { ...resultFailure('路径必须是维度一致的非空关节角点列'), controlPoints: [] };
  const controlPoints = clonePath(pathQ);
  const count = controlPoints.length;
  if (count < 3) {
    return {
      ok: true,
      path: controlPoints,
      controlPoints,
      degree: Math.max(1, count - 1),
      samplesPerSegment: 1,
      reason: 'ok',
    };
  }

  const degree = Math.min(Math.max(1, Number(options.degree) || 3), count - 1);
  let samplesPerSegment = Math.max(2, Math.min(64, Number(options.samplesPerSegment ?? options.samples) || DEFAULT_SAMPLES_PER_SEGMENT));
  const maxPoints = Math.max(4, Number(options.maxPoints) || DEFAULT_MAX_POINTS);
  const spans = count - degree;
  let totalSamples = Math.max(2, spans * samplesPerSegment);
  if (totalSamples + 1 > maxPoints) {
    samplesPerSegment = Math.max(2, Math.floor((maxPoints - 1) / spans));
    totalSamples = Math.max(2, spans * samplesPerSegment);
  }
  if (totalSamples + 1 > maxPoints) totalSamples = maxPoints - 1;

  const knots = buildClampedKnots(count, degree);
  const out = [];
  for (let sample = 0; sample <= totalSamples; sample += 1) {
    const u = sample / totalSamples;
    const span = findSpan(count, degree, u, knots);
    const q = deBoor(span, Math.min(1, Math.max(0, u)), degree, controlPoints, knots);
    if (!q.every(Number.isFinite)) return { ...resultFailure('B 样条采样出现非有限值'), controlPoints };
    if (out.length === 0 || !sameConfiguration(out[out.length - 1], q, 1e-7)) out.push(q);
  }

  // 夹持 B 样条应精确通过首尾控制点；显式覆盖以消除浮点误差。
  out[0] = controlPoints[0].slice();
  out[out.length - 1] = controlPoints[count - 1].slice();

  return {
    ok: true,
    path: dedupeConsecutive(out, 1e-9),
    controlPoints,
    degree,
    samplesPerSegment,
    reason: 'ok',
  };
}

// ---------------------------------------------------------------------------
// 时间参数化
// ---------------------------------------------------------------------------

function normalizeVelocityLimit(entry, index) {
  if (typeof entry === 'number' && entry > 0) {
    return { maxVelocity: entry, maxAcceleration: entry * 2 };
  }
  if (entry && typeof entry === 'object') {
    const maxVelocity = Number(entry.maxVelocity ?? entry.vmax ?? entry.velocity ?? 1);
    const maxAcceleration = Number(entry.maxAcceleration ?? entry.amax ?? entry.acceleration ?? maxVelocity * 2);
    return {
      maxVelocity: Number.isFinite(maxVelocity) && maxVelocity > 0 ? maxVelocity : 1,
      maxAcceleration: Number.isFinite(maxAcceleration) && maxAcceleration > 0 ? maxAcceleration : Math.max(0.1, maxVelocity * 2),
      name: entry.name ?? `J${index + 1}`,
    };
  }
  return { maxVelocity: 1, maxAcceleration: 2, name: `J${index + 1}` };
}

function normalizeJointVelocityLimits(jointVelLimits, dimension) {
  let source = jointVelLimits;
  if (!Array.isArray(source) && source && typeof source === 'object') {
    if (Array.isArray(source.maxVelocity)) source = source.maxVelocity;
    else if (Array.isArray(source.velocity)) source = source.velocity;
    else if (Array.isArray(source.limits)) source = source.limits;
  }
  if (!Array.isArray(source)) source = [];
  return Array.from({ length: dimension }, (_, index) => normalizeVelocityLimit(source[index], index));
}

function quinticS(u) {
  return u * u * u * (10 - 15 * u + 6 * u * u);
}

function quinticDs(u) {
  return 30 * u * u * (1 - u) * (1 - u);
}

function cubicS(u) {
  return u * u * (3 - 2 * u);
}

function cubicDs(u) {
  return 6 * u * (1 - u);
}

function sampleAtTime(pathQ, times, time) {
  if (time <= times[0]) return { q: pathQ[0].slice(), velocity: new Array(pathQ[0].length).fill(0) };
  const last = times.length - 1;
  if (time >= times[last]) return { q: pathQ[last].slice(), velocity: new Array(pathQ[0].length).fill(0) };
  let segment = 1;
  while (segment < times.length && times[segment] < time) segment += 1;
  segment = Math.min(segment, times.length - 1);
  const t0 = times[segment - 1];
  const t1 = times[segment];
  const duration = Math.max(1e-12, t1 - t0);
  const u = Math.min(1, Math.max(0, (time - t0) / duration));
  const useQuintic = true;
  const s = useQuintic ? quinticS(u) : cubicS(u);
  const ds = useQuintic ? quinticDs(u) : cubicDs(u);
  const q = pathQ[segment - 1].map((value, index) => value + (pathQ[segment][index] - value) * s);
  const velocity = pathQ[segment - 1].map((value, index) => (pathQ[segment][index] - value) * ds / duration);
  return { q, velocity };
}

/**
 * 第 3 步：时间参数化。
 * 对每一段计算满足所有关节速度/加速度上限的最短持续时间：
 * - 五次多项式（默认）：v_max = 1.875·Δq/T，a_max = 5.7735·Δq/T²
 * - 三次多项式：v_max = 1.5·Δq/T，a_max = 6·Δq/T²
 * 可选 sampleDt 会按固定时间步重新采样，输出带时间戳的轨迹，供规划/图表使用。
 *
 * @param {number[][]} pathQ
 * @param {Array<number|object>} jointVelLimits
 * @param {object} [options] - { profile:'quintic'|'cubic', sampleDt, minSegmentDuration, maxSamples }
 * @returns {{ok:boolean, path:number[][], times:number[], velocities:number[][], duration:number, profile:string, limits:object[], reason:string}}
 */
export function timeParameterizePath(pathQ, jointVelLimits, options = {}) {
  if (!isFinitePath(pathQ)) return { ...resultFailure('路径必须是维度一致的非空关节角点列'), times: [], velocities: [], duration: 0 };
  const path = clonePath(pathQ);
  const dimension = path[0].length;
  const limits = normalizeJointVelocityLimits(jointVelLimits, dimension);
  const profile = options.profile === 'cubic' ? 'cubic' : 'quintic';
  const minSegmentDuration = Math.max(1e-3, Number(options.minSegmentDuration) || 0.05);

  const times = [0];
  const velocities = [new Array(dimension).fill(0)];
  if (path.length === 1) {
    return { ok: true, path, times, velocities, duration: 0, profile, limits, reason: 'ok' };
  }

  for (let segment = 1; segment < path.length; segment += 1) {
    let maxVelocityRatio = 0;
    let maxAccelerationRatio = 0;
    for (let axis = 0; axis < dimension; axis += 1) {
      const delta = Math.abs(path[segment][axis] - path[segment - 1][axis]);
      maxVelocityRatio = Math.max(maxVelocityRatio, delta / limits[axis].maxVelocity);
      maxAccelerationRatio = Math.max(maxAccelerationRatio, delta / limits[axis].maxAcceleration);
    }
    const duration = profile === 'cubic'
      ? Math.max(1.5 * maxVelocityRatio, Math.sqrt(6 * maxAccelerationRatio), minSegmentDuration)
      : Math.max(1.875 * maxVelocityRatio, Math.sqrt(5.7735 * maxAccelerationRatio), minSegmentDuration);
    times.push(times[times.length - 1] + duration);
  }

  const duration = times[times.length - 1];
  const sampleDt = Number(options.sampleDt);
  if (Number.isFinite(sampleDt) && sampleDt > 0) {
    const maxSamples = Math.max(2, Math.min(20000, Number(options.maxSamples) || 5000));
    const count = Math.min(maxSamples, Math.max(1, Math.ceil(duration / sampleDt)));
    const sampledPath = [];
    const sampledTimes = [];
    const sampledVelocities = [];
    const useQuintic = profile === 'quintic';
    for (let index = 0; index <= count; index += 1) {
      const time = Math.min(duration, index * sampleDt);
      let segment = 1;
      while (segment < times.length && times[segment] < time) segment += 1;
      segment = Math.min(segment, times.length - 1);
      const t0 = times[segment - 1];
      const t1 = times[segment];
      const localDuration = Math.max(1e-12, t1 - t0);
      const u = Math.min(1, Math.max(0, (time - t0) / localDuration));
      const s = useQuintic ? quinticS(u) : cubicS(u);
      const ds = useQuintic ? quinticDs(u) : cubicDs(u);
      sampledPath.push(path[segment - 1].map((value, axis) => value + (path[segment][axis] - value) * s));
      sampledVelocities.push(path[segment - 1].map((value, axis) => (path[segment][axis] - value) * ds / localDuration));
      sampledTimes.push(time);
      if (time >= duration) break;
    }
    return {
      ok: true,
      path: sampledPath,
      times: sampledTimes,
      velocities: sampledVelocities,
      duration,
      profile,
      limits,
      reason: 'ok',
    };
  }

  // 未要求重采样时，为原始路点分配时间戳；速度取相邻段平均。
  for (let index = 1; index < path.length; index += 1) {
    const dt = Math.max(1e-12, times[index] - times[index - 1]);
    velocities[index] = path[index].map((value, axis) => (value - path[index - 1][axis]) / dt);
  }
  velocities[0] = velocities[1]?.slice() ?? new Array(dimension).fill(0);
  return { ok: true, path, times, velocities, duration, profile, limits, reason: 'ok' };
}

// ---------------------------------------------------------------------------
// 1° 弧长重验与三步串联
// ---------------------------------------------------------------------------

/**
 * 按指定弧长步长逐段验证路径；返回第一处失败边，便于诊断。
 */
export function verifyPath(pathQ, checker, stepRad = DEFAULT_VERIFY_STEP_RAD) {
  if (!isFinitePath(pathQ)) return { ok: false, edges: 0, failedAt: null, reason: '路径无效' };
  if (!checker || typeof checker.isEdgeFree !== 'function') return { ok: false, edges: 0, failedAt: null, reason: '缺少碰撞查询器' };
  const step = normalizeStep(stepRad, DEFAULT_VERIFY_STEP_RAD);
  for (let index = 1; index < pathQ.length; index += 1) {
    if (!configurationFree(checker, pathQ[index])) {
      return { ok: false, edges: index - 1, failedAt: index, reason: `第 ${index} 个路点位于碰撞/超限区` };
    }
    if (!edgeFree(checker, pathQ[index - 1], pathQ[index], step)) {
      return { ok: false, edges: index - 1, failedAt: index, reason: `第 ${index} 段在 ${stepsToDegrees(step)}° 弧长采样下发生碰撞` };
    }
  }
  return { ok: true, edges: Math.max(0, pathQ.length - 1), failedAt: null, reason: 'ok' };
}

function stepsToDegrees(stepRad) {
  return (stepRad * 180 / Math.PI).toFixed(2).replace(/\.00$/, '');
}

/**
 * 串行执行三步，并对最终路径做 1° 弧长强制碰撞重验。
 * 若 B 样条产生碰撞，会依次回退到“捷径路径”和“原始路径”，绝不返回未验证路径。
 *
 * @param {number[][]} pathQ
 * @param {object} checker
 * @param {object} [options] - { verifyStepRad, edgeStepRad, jointVelLimits, degree, samplesPerSegment, maxPoints }
 * @returns {{ok:boolean, path:number[][], rawPath:number[][], used:string, verified:boolean, verification:object, times:number[], velocities:number[][], duration:number, stats:object, reason:string}}
 */
export function postProcessPath(pathQ, checker, options = {}) {
  if (!isFinitePath(pathQ)) return { ...resultFailure('路径必须是维度一致的非空关节角点列'), verified: false, stats: {} };
  if (!checker || typeof checker.isEdgeFree !== 'function') return { ...resultFailure('缺少 isEdgeFree 碰撞查询器'), verified: false, stats: {} };

  const rawPath = clonePath(pathQ);
  const shortcut = shortcutPath(rawPath, checker, options);
  if (!shortcut.ok) return { ...resultFailure(shortcut.reason, rawPath), verified: false, stats: {} };

  const smoothed = smoothPathBSpline(shortcut.path, options);
  let finalPath = smoothed.ok ? smoothed.path : shortcut.path;
  let used = smoothed.ok ? 'smoothed' : 'shortcut';
  let verification = verifyPath(finalPath, checker, options.verifyStepRad ?? options.stepRad);

  if (!verification.ok && used === 'smoothed') {
    finalPath = shortcut.path;
    used = 'shortcut-fallback';
    verification = verifyPath(finalPath, checker, options.verifyStepRad ?? options.stepRad);
  }
  if (!verification.ok) {
    finalPath = rawPath;
    used = 'raw-fallback';
    verification = verifyPath(finalPath, checker, options.verifyStepRad ?? options.stepRad);
  }
  if (!verification.ok) {
    return {
      ...resultFailure(`后处理路径重验失败：${verification.reason}`, rawPath),
      rawPath,
      used,
      verified: false,
      verification,
      stats: {},
    };
  }

  const timing = timeParameterizePath(finalPath, options.jointVelLimits ?? options.limits, options);
  return {
    ok: true,
    path: finalPath,
    rawPath,
    shortcutPath: shortcut.path,
    smoothedPath: smoothed.ok ? smoothed.path : null,
    used,
    verified: true,
    verification,
    times: timing.times,
    velocities: timing.velocities,
    duration: timing.duration,
    profile: timing.profile,
    stats: {
      rawPoints: rawPath.length,
      shortcutPoints: shortcut.path.length,
      smoothedPoints: smoothed.ok ? smoothed.path.length : 0,
      finalPoints: finalPath.length,
      removedPoints: shortcut.removedPoints,
      rawLength: computePathLength(rawPath),
      shortcutLength: computePathLength(shortcut.path),
      finalLength: computePathLength(finalPath),
      duration: timing.duration,
    },
    reason: used === 'smoothed' ? 'ok' : `ok（${used}）`,
  };
}

export default {
  shortcutPath,
  smoothPathBSpline,
  timeParameterizePath,
  postProcessPath,
  verifyPath,
};
