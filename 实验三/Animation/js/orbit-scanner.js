import * as THREE from 'three';
import { solveIK } from './ik-solver.js';

/**
 * 360° 环绕拍摄轨迹生成。
 *
 * 输入是目标点（工件/拍摄对象中心）与机器人 API，输出一串 TCP 始终指向目标的
 * 关节位形。关键点：
 *   1. 球坐标参数化：P(φ) = C + R·(cos e·cos φ, sin e, cos e·sin φ)
 *   2. Look-At：让 TCP 的 +Z 轴指向目标中心；接近天顶/天底时切换 up，避免万向节锁
 *   3. 三重验证：逐点 IK 收敛、关节限位、isConfigFree 与相邻 isEdgeFree 碰撞
 *
 * 本模块不直接改机器人关节；IK 只做数值求解，调用方负责真正执行。
 */

const DEFAULT_FRAMES = 36;
const DEFAULT_RADIUS = 0.6;
const DEFAULT_ELEVATION_DEG = 0;
const DEFAULT_EDGE_STEP_RAD = 0.05;
const ANGLE_TOLERANCE = 1e-6;

function toVector3(value) {
  if (!value) return null;
  if (value.isVector3) return value.clone();
  if (Array.isArray(value) && value.length >= 3) {
    const [x, y, z] = value;
    return [x, y, z].every(Number.isFinite) ? new THREE.Vector3(x, y, z) : null;
  }
  if (typeof value === 'object' && [value.x, value.y, value.z].every(Number.isFinite)) {
    return new THREE.Vector3(value.x, value.y, value.z);
  }
  if (typeof value === 'object' && value.position) return toVector3(value.position);
  return null;
}

function getCurrentJoints(api) {
  if (Array.isArray(api?.joints)) {
    const angles = api.joints.map((joint) => {
      const value = joint?.angle ?? joint?.value;
      return Number(value);
    });
    if (angles.length > 0 && angles.every(Number.isFinite)) return angles;
  }
  if (typeof api?.getCurrentJoints === 'function') {
    const angles = api.getCurrentJoints();
    if (Array.isArray(angles) && angles.length > 0 && angles.every(Number.isFinite)) return angles.slice();
  }
  return null;
}

function getJointLimits(api) {
  if (!Array.isArray(api?.joints)) return [];
  return api.joints.map((joint) => ({
    lower: Number(joint?.lower),
    upper: Number(joint?.upper),
    name: joint?.name ?? null,
  }));
}

function checkJointLimits(angles, limits) {
  for (let index = 0; index < angles.length; index += 1) {
    const limit = limits[index];
    if (!limit) continue;
    if (Number.isFinite(limit.lower) && angles[index] < limit.lower - ANGLE_TOLERANCE) {
      return { ok: false, axis: index, value: angles[index], lower: limit.lower, upper: limit.upper, reason: `J${index + 1} 超出下限 ${limit.lower}` };
    }
    if (Number.isFinite(limit.upper) && angles[index] > limit.upper + ANGLE_TOLERANCE) {
      return { ok: false, axis: index, value: angles[index], lower: limit.lower, upper: limit.upper, reason: `J${index + 1} 超出上限 ${limit.upper}` };
    }
  }
  return { ok: true };
}

function freeResult(result) {
  if (result === true) return true;
  if (result && typeof result === 'object') return result.free === true || result.ok === true;
  return false;
}

function configFree(checker, angles) {
  if (!checker) return { ok: true, skipped: true };
  if (typeof checker.isConfigFree !== 'function') return { ok: true, skipped: true };
  const result = checker.isConfigFree(angles);
  if (freeResult(result)) return { ok: true, result };
  return {
    ok: false,
    reason: result?.reason ?? '位形位于碰撞区',
    obstacleId: result?.obstacleId ?? null,
    hitPoint: result?.hitPoint ?? null,
  };
}

function edgeFree(checker, from, to, stepRad) {
  if (!checker) return { ok: true, skipped: true };
  if (typeof checker.isEdgeFree !== 'function') return { ok: true, skipped: true };
  const result = checker.isEdgeFree(from, to, stepRad);
  if (freeResult(result)) return { ok: true, result };
  return {
    ok: false,
    reason: result?.reason ?? '相邻帧之间发生碰撞',
    obstacleId: result?.obstacleId ?? null,
    hitPoint: result?.hitPoint ?? null,
    hitAt: result?.hitAt ?? null,
  };
}

/**
 * 让 TCP 的 +Z 轴指向 target。
 * THREE.Matrix4.lookAt(eye, target, up) 的 +Z = eye - target，因此把 eye 设为
 * 目标、target 设为相机位置，得到的 +Z 正好从相机指向目标。
 */
function lookAtQuaternion(targetPosition, cameraPosition, preferredUp) {
  const direction = new THREE.Vector3().subVectors(targetPosition, cameraPosition);
  if (direction.lengthSq() < 1e-16) return new THREE.Quaternion();
  direction.normalize();

  let up = preferredUp?.clone?.() ?? new THREE.Vector3(0, 1, 0);
  if (up.lengthSq() < 1e-12) up.set(0, 1, 0);
  up.normalize();

  // 视线与 up 平行时 lookAt 退化：换一个不平行 up。
  if (Math.abs(direction.dot(up)) > 0.999) {
    up = Math.abs(direction.y) > 0.9 ? new THREE.Vector3(0, 0, 1) : new THREE.Vector3(0, 1, 0);
    if (Math.abs(direction.dot(up)) > 0.999) up.set(1, 0, 0);
  }

  const matrix = new THREE.Matrix4().lookAt(targetPosition, cameraPosition, up);
  return new THREE.Quaternion().setFromRotationMatrix(matrix).normalize();
}

function normalizeIkResult(result, fallbackAngles) {
  if (Array.isArray(result)) {
    return { ok: true, angles: result.slice(), converged: true, error: 0 };
  }
  if (!result || typeof result !== 'object') {
    return { ok: false, angles: fallbackAngles?.slice?.() ?? null, reason: 'IK 求解器未返回结果' };
  }
  if (result.ok === false) {
    return { ok: false, angles: result.angles ?? fallbackAngles?.slice?.() ?? null, reason: result.reason ?? 'IK 求解失败' };
  }
  const angles = result.angles ?? result.joints ?? result.q ?? null;
  if (!Array.isArray(angles) || angles.length === 0 || !angles.every(Number.isFinite)) {
    return { ok: false, angles: fallbackAngles?.slice?.() ?? null, reason: 'IK 结果缺少有效关节角' };
  }
  const converged = result.converged ?? result.ok ?? true;
  return {
    ok: converged !== false,
    angles: angles.slice(),
    converged: converged !== false,
    error: Number(result.error ?? result.posError ?? NaN),
    posError: Number(result.posError ?? NaN),
    rotError: Number(result.rotError ?? NaN),
    iterations: result.iterations,
    singular: result.singular === true,
  };
}

function callIK(api, position, quaternion, currentJoints, ikOptions) {
  try {
    let result;
    if (typeof api?.solveIK === 'function') {
      result = api.solveIK(position, quaternion, currentJoints, ikOptions);
    } else {
      result = solveIK(api, position, quaternion, currentJoints, ikOptions);
    }
    return normalizeIkResult(result, currentJoints);
  } catch (error) {
    return { ok: false, angles: currentJoints?.slice?.() ?? null, reason: error?.message ?? String(error) };
  }
}

function normalizeOptions(options = {}) {
  const frames = Math.max(1, Math.min(720, Math.round(Number(options.frames) || DEFAULT_FRAMES)));
  const radius = Number(options.radius ?? DEFAULT_RADIUS);
  const elevationDeg = Number(options.elevationDeg ?? DEFAULT_ELEVATION_DEG);
  const startPhaseDeg = Number(options.startPhaseDeg ?? options.phaseDeg ?? 0);
  return {
    frames,
    radius: Number.isFinite(radius) && radius > 0 ? radius : DEFAULT_RADIUS,
    elevationDeg: Number.isFinite(elevationDeg) ? elevationDeg : DEFAULT_ELEVATION_DEG,
    startPhaseDeg: Number.isFinite(startPhaseDeg) ? startPhaseDeg : 0,
    mode: options.mode === 'arclength' ? 'arclength' : 'angle',
    strict: options.strict !== false,
    closed: options.closed === true,
    edgeStepRad: Number(options.edgeStepRad ?? options.stepRad) > 0
      ? Number(options.edgeStepRad ?? options.stepRad)
      : DEFAULT_EDGE_STEP_RAD,
    ikOptions: {
      method: 'auto',
      maxIterations: 120,
      posTol: 0.002,
      rotTol: 0.05,
      ...(options.ikOptions ?? {}),
    },
    up: toVector3(options.up) ?? new THREE.Vector3(0, 1, 0),
  };
}

/**
 * 生成 360° 环绕拍摄轨迹。
 *
 * @param {object|number[]|THREE.Vector3} targetCenter - 目标中心 {x,y,z}
 * @param {object} api - 机器人 API（需要 joints 与 solveIK，或可被 solveIK 识别的对象）
 * @param {object} checker - createCSpaceChecker 实例
 * @param {object} [options] - { radius, elevationDeg, frames, mode, startPhaseDeg, strict, closed, edgeStepRad, ikOptions, up, startQ }
 * @returns {{ ok:boolean, waypoints:Array, jointPath:number[][], ikSuccessRate:number, collisions:Array, reason:string, targetCenter:number[], radius:number, frames:number }}
 */
export function planOrbitScan(targetCenter, api, checker, options = {}) {
  const center = toVector3(targetCenter);
  if (!center) {
    return {
      ok: false,
      waypoints: [],
      jointPath: [],
      ikSuccessRate: 0,
      collisions: [],
      reason: 'targetCenter 必须是 {x,y,z}、[x,y,z] 或 THREE.Vector3',
    };
  }

  const settings = normalizeOptions(options);
  const limits = getJointLimits(api);
  const currentJoints = Array.isArray(options.startQ)
    ? options.startQ.slice()
    : getCurrentJoints(api);
  const previous = currentJoints;
  const waypoints = [];
  const jointPath = [];
  const collisions = [];
  const elevationRad = THREE.MathUtils.degToRad(settings.elevationDeg);
  const startPhaseRad = THREE.MathUtils.degToRad(settings.startPhaseDeg);
  const count = settings.closed ? settings.frames + 1 : settings.frames;

  let lastGood = previous;
  for (let index = 0; index < count; index += 1) {
    const phaseRad = startPhaseRad + (index / settings.frames) * Math.PI * 2;
    const horizontal = settings.radius * Math.cos(elevationRad);
    const position = new THREE.Vector3(
      center.x + horizontal * Math.cos(phaseRad),
      center.y + settings.radius * Math.sin(elevationRad),
      center.z + horizontal * Math.sin(phaseRad),
    );
    const quaternion = lookAtQuaternion(center, position, settings.up);

    const ik = callIK(api, position, quaternion, lastGood ?? currentJoints, settings.ikOptions);
    if (!ik.ok || !Array.isArray(ik.angles)) {
      collisions.push({
        type: 'ik',
        index,
        phaseRad,
        phaseDeg: THREE.MathUtils.radToDeg(phaseRad),
        position: position.toArray(),
        reason: ik.reason ?? 'IK 未收敛',
      });
      if (settings.strict) break;
      continue;
    }

    const limit = checkJointLimits(ik.angles, limits);
    if (!limit.ok) {
      collisions.push({
        type: 'limit',
        index,
        phaseRad,
        phaseDeg: THREE.MathUtils.radToDeg(phaseRad),
        position: position.toArray(),
        angles: ik.angles.slice(),
        ...limit,
      });
      if (settings.strict) break;
      continue;
    }

    const config = configFree(checker, ik.angles);
    if (!config.ok) {
      collisions.push({
        type: 'collision',
        index,
        phaseRad,
        phaseDeg: THREE.MathUtils.radToDeg(phaseRad),
        position: position.toArray(),
        angles: ik.angles.slice(),
        ...config,
      });
      if (settings.strict) break;
      continue;
    }

    if (lastGood && typeof checker?.isEdgeFree === 'function') {
      const edge = edgeFree(checker, lastGood, ik.angles, settings.edgeStepRad);
      if (!edge.ok) {
        collisions.push({
          type: 'edge-collision',
          index,
          phaseRad,
          phaseDeg: THREE.MathUtils.radToDeg(phaseRad),
          position: position.toArray(),
          angles: ik.angles.slice(),
          ...edge,
        });
        if (settings.strict) break;
        continue;
      }
    }

    const waypoint = {
      index,
      phaseRad,
      phaseDeg: THREE.MathUtils.radToDeg(phaseRad),
      position: position.toArray(),
      quaternion: quaternion.toArray(),
      angles: ik.angles.slice(),
      converged: ik.converged !== false,
      error: Number.isFinite(ik.error) ? ik.error : null,
      posError: Number.isFinite(ik.posError) ? ik.posError : null,
      rotError: Number.isFinite(ik.rotError) ? ik.rotError : null,
    };
    waypoints.push(waypoint);
    jointPath.push(waypoint.angles.slice());
    lastGood = ik.angles;
  }

  const successCount = jointPath.length;
  const ikSuccessRate = count > 0 ? successCount / count : 0;
  const ok = settings.strict ? collisions.length === 0 && successCount === count : successCount > 0;
  return {
    ok,
    waypoints,
    jointPath,
    ikSuccessRate,
    collisions,
    reason: ok
      ? 'ok'
      : collisions[0]?.reason ?? `环绕轨迹只成功 ${successCount}/${count} 帧`,
    targetCenter: center.toArray(),
    radius: settings.radius,
    elevationDeg: settings.elevationDeg,
    frames: count,
    mode: settings.mode,
  };
}

export default { planOrbitScan };
