import * as THREE from 'three';
import { solveIK } from './ik-solver.js';
import { computePathLength } from './path-planner.js';
import { planOrbitScan } from './orbit-scanner.js';

/**
 * 结构化任务 → 动作序列 → 实验二 DSL。
 *
 * 支持四类任务：
 *   avoid_move      点到点避障移动（A* / RRT / RRT*）
 *   orbit_scan      生成 360° 环绕拍摄关节轨迹
 *   pick_and_place  三段式抓取 + 放置（依赖外部抓取规划器）
 *   full_pipeline   先环绕拍摄，再抓取放置
 *
 * 抓取规划器由运行环境提供，本模块不静态 import 具体实现；未提供时
 * pick/full 返回 ok:false 并给出明确原因，模块仍可独立加载和单测。
 */

const MAX_DSL_STEPS = 500;
const MIN_SPEED = 10;
const MAX_SPEED = 100;
const DEFAULT_EDGE_STEP_RAD = 0.05;
const SAME_TOLERANCE = 1e-6;

function failure(reason, extra = {}) {
  return {
    ok: false,
    steps: [],
    dslScript: '',
    poseMap: [],
    goalAngles: null,
    ...extra,
    reason,
  };
}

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
  return null;
}

function toQuaternion(value) {
  if (!value) return null;
  if (value.isQuaternion) return value.clone();
  if (Array.isArray(value) && value.length === 4) {
    const [x, y, z, w] = value;
    return [x, y, z, w].every(Number.isFinite) ? new THREE.Quaternion(x, y, z, w).normalize() : null;
  }
  if (typeof value === 'object' && [value.x, value.y, value.z, value.w].every(Number.isFinite)) {
    return new THREE.Quaternion(value.x, value.y, value.z, value.w).normalize();
  }
  if (value.isEuler) return new THREE.Quaternion().setFromEuler(value).normalize();
  if (Array.isArray(value) && value.length === 3 && value.every(Number.isFinite)) {
    return new THREE.Quaternion().setFromEuler(new THREE.Euler(value[0], value[1], value[2])).normalize();
  }
  return null;
}

function normalizePose(stage, fallbackQuaternion = null) {
  if (!stage) return null;
  const source = stage.position ? stage : (stage.pose ?? stage);
  const position = toVector3(source?.position ?? source?.tcpPosition ?? (Array.isArray(source) ? source : null));
  if (!position) return null;
  const quaternion = toQuaternion(source?.quaternion ?? source?.rotation ?? source?.orientation)
    ?? fallbackQuaternion?.clone?.()
    ?? null;
  return { position, quaternion };
}

function sameAngles(a, b, tolerance = SAME_TOLERANCE) {
  if (!Array.isArray(a) || !Array.isArray(b) || a.length !== b.length) return false;
  return a.every((value, index) => Math.abs(value - b[index]) <= tolerance);
}

function getCurrentJoints(api) {
  if (Array.isArray(api?.joints)) {
    const angles = api.joints.map((joint) => Number(joint?.angle ?? joint?.value));
    if (angles.length > 0 && angles.every(Number.isFinite)) return angles;
  }
  if (typeof api?.getCurrentJoints === 'function') {
    const angles = api.getCurrentJoints();
    if (Array.isArray(angles) && angles.length > 0 && angles.every(Number.isFinite)) return angles.slice();
  }
  return null;
}

function getStartQ(taskSpec, context) {
  if (Array.isArray(taskSpec.startQ) && taskSpec.startQ.length > 0 && taskSpec.startQ.every(Number.isFinite)) {
    return taskSpec.startQ.slice();
  }
  return getCurrentJoints(context.api);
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
    if (Number.isFinite(limit.lower) && angles[index] < limit.lower - SAME_TOLERANCE) {
      return { ok: false, reason: `J${index + 1} 超出下限 ${limit.lower}` };
    }
    if (Number.isFinite(limit.upper) && angles[index] > limit.upper + SAME_TOLERANCE) {
      return { ok: false, reason: `J${index + 1} 超出上限 ${limit.upper}` };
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
  if (!checker || typeof checker.isConfigFree !== 'function') return { ok: true, skipped: true };
  const result = checker.isConfigFree(angles);
  if (freeResult(result)) return { ok: true, result };
  return { ok: false, reason: result?.reason ?? '位形位于碰撞区', obstacleId: result?.obstacleId ?? null };
}

function edgeFree(checker, from, to, stepRad) {
  if (!checker || typeof checker.isEdgeFree !== 'function') return { ok: true, skipped: true };
  const result = checker.isEdgeFree(from, to, stepRad);
  if (freeResult(result)) return { ok: true, result };
  return { ok: false, reason: result?.reason ?? '相邻路点之间发生碰撞', obstacleId: result?.obstacleId ?? null };
}

function verifyJointPath(path, checker, api, stepRad) {
  if (!Array.isArray(path) || path.length === 0) return { ok: false, reason: '路径为空' };
  const limits = getJointLimits(api);
  for (let index = 0; index < path.length; index += 1) {
    if (!Array.isArray(path[index]) || !path[index].every(Number.isFinite)) {
      return { ok: false, reason: `第 ${index + 1} 个路点不是有效关节角` };
    }
    const limit = checkJointLimits(path[index], limits);
    if (!limit.ok) return { ok: false, reason: `第 ${index + 1} 个路点 ${limit.reason}` };
    const config = configFree(checker, path[index]);
    if (!config.ok) return { ok: false, reason: `第 ${index + 1} 个路点碰撞：${config.reason}` };
    if (index > 0) {
      const edge = edgeFree(checker, path[index - 1], path[index], stepRad);
      if (!edge.ok) return { ok: false, reason: `第 ${index} 段碰撞：${edge.reason}` };
    }
  }
  return { ok: true };
}

function normalizeIkResult(result, fallbackAngles) {
  if (Array.isArray(result)) return { ok: true, angles: result.slice(), converged: true };
  if (!result || typeof result !== 'object') return { ok: false, angles: fallbackAngles, reason: 'IK 未返回结果' };
  if (result.ok === false) return { ok: false, angles: result.angles ?? fallbackAngles, reason: result.reason ?? 'IK 求解失败' };
  const angles = result.angles ?? result.joints ?? result.q;
  if (!Array.isArray(angles) || angles.length === 0 || !angles.every(Number.isFinite)) {
    return { ok: false, angles: fallbackAngles, reason: 'IK 结果缺少有效关节角' };
  }
  return { ok: result.converged !== false, angles: angles.slice(), converged: result.converged !== false };
}

function solvePose(api, pose, currentJoints, ikOptions) {
  try {
    const result = typeof api?.solveIK === 'function'
      ? api.solveIK(pose.position, pose.quaternion, currentJoints, ikOptions)
      : solveIK(api, pose.position, pose.quaternion, currentJoints, ikOptions);
    return normalizeIkResult(result, currentJoints);
  } catch (error) {
    return { ok: false, angles: currentJoints, reason: error?.message ?? String(error) };
  }
}

function getPlannerOptions(taskSpec, context) {
  return {
    algorithm: taskSpec.algorithm ?? 'RRT*',
    seed: 42,
    maxIterations: 600,
    stopOnFirstSolution: true,
    ...(context.runOptions ?? {}),
    ...(taskSpec.planOptions ?? {}),
    ...(taskSpec.algorithm ? { algorithm: taskSpec.algorithm } : {}),
  };
}

function stepFor(taskSpec) {
  return Number(taskSpec.edgeStepRad) > 0 ? Number(taskSpec.edgeStepRad) : DEFAULT_EDGE_STEP_RAD;
}

async function connectJointPath(context, startQ, goalQ, stepRad) {
  if (!Array.isArray(startQ) || !Array.isArray(goalQ)) return { ok: false, reason: '缺少起点或终点关节角' };
  if (sameAngles(startQ, goalQ)) {
    const verification = verifyJointPath([goalQ], context.checker, context.api, stepRad);
    return verification.ok ? { ok: true, path: [goalQ.slice()] } : { ok: false, reason: verification.reason };
  }
  const direct = edgeFree(context.checker, startQ, goalQ, stepRad);
  if (direct.ok) {
    const path = [startQ.slice(), goalQ.slice()];
    const verification = verifyJointPath(path, context.checker, context.api, stepRad);
    if (verification.ok) return { ok: true, path };
  }
  if (typeof context.planJointPath === 'function') {
    const plan = await context.planJointPath(startQ, goalQ, getPlannerOptions({}, context));
    if (plan?.ok && Array.isArray(plan.path) && plan.path.length >= 2) {
      const verification = verifyJointPath(plan.path, context.checker, context.api, stepRad);
      if (verification.ok) return { ok: true, path: plan.path, plan };
      return { ok: false, reason: `连接路径重验失败：${verification.reason}` };
    }
    return { ok: false, reason: `连接起点到环绕起点失败：${plan?.reason ?? '规划无解'}` };
  }
  return { ok: false, reason: direct.reason ?? '起点到终点之间存在碰撞，且未提供 planJointPath' };
}

async function pathToPose(context, previous, pose, stepRad) {
  if (!previous) return { ok: false, reason: '缺少上一关节位形' };
  const ik = solvePose(context.api, pose, previous, context.ikOptions);
  if (!ik.ok) return { ok: false, reason: `目标位姿 IK 未收敛：${ik.reason}` };
  const angles = ik.angles;
  const limits = getJointLimits(context.api);
  const limit = checkJointLimits(angles, limits);
  if (!limit.ok) return { ok: false, reason: `目标位姿 ${limit.reason}` };
  if (sameAngles(previous, angles)) {
    const verification = verifyJointPath([angles], context.checker, context.api, stepRad);
    return verification.ok ? { ok: true, path: [angles], angles } : { ok: false, reason: verification.reason };
  }
  const direct = edgeFree(context.checker, previous, angles, stepRad);
  if (direct.ok) {
    const path = [previous.slice(), angles];
    const verification = verifyJointPath(path, context.checker, context.api, stepRad);
    if (verification.ok) return { ok: true, path, angles };
  }
  if (typeof context.planJointPath === 'function') {
    const plan = await context.planJointPath(previous, angles, getPlannerOptions({}, context));
    if (plan?.ok && Array.isArray(plan.path) && plan.path.length >= 2) {
      const verification = verifyJointPath(plan.path, context.checker, context.api, stepRad);
      if (verification.ok) return { ok: true, path: plan.path, angles };
      return { ok: false, reason: `目标位姿连接路径重验失败：${verification.reason}` };
    }
    return { ok: false, reason: `目标位姿连接规划失败：${plan?.reason ?? '规划无解'}` };
  }
  return { ok: false, reason: direct.reason ?? '目标位姿与当前位形之间存在碰撞，且未提供 planJointPath' };
}

function dedupePath(path) {
  const out = [];
  for (const q of path ?? []) {
    if (!Array.isArray(q) || !q.every(Number.isFinite)) continue;
    if (out.length === 0 || !sameAngles(out[out.length - 1], q)) out.push(q.slice());
  }
  return out;
}

function collectPath(commands) {
  const path = [];
  for (const command of commands) {
    if (command.type !== 'move' || !Array.isArray(command.path)) continue;
    for (const q of command.path) {
      if (path.length === 0 || !sameAngles(path[path.length - 1], q)) path.push(q.slice());
    }
  }
  return path;
}

function buildDSL(commands, currentJoints, speedPercent) {
  const poseMap = [];
  const lines = [];
  const writtenPath = [];
  let cursor = Array.isArray(currentJoints) ? currentJoints.slice() : null;

  for (const command of commands) {
    if (command.type === 'move') {
      for (const angles of command.path ?? []) {
        if (!Array.isArray(angles) || angles.length === 0 || !angles.every(Number.isFinite)) continue;
        if (cursor && sameAngles(cursor, angles)) continue;
        const pose = { name: `P${poseMap.length + 1}`, angles: angles.slice() };
        poseMap.push(pose);
        lines.push(`MOVJ ${pose.name}`);
        writtenPath.push(pose.angles.slice());
        cursor = pose.angles.slice();
      }
    } else if (command.type === 'grip') {
      const state = String(command.state ?? '').toUpperCase();
      if (state === 'CLOSE' || state === 'OPEN') lines.push(`GRIP ${state}`);
    } else if (command.type === 'wait') {
      const seconds = Math.min(60, Math.max(0, Number(command.seconds) || 0));
      if (seconds > 0) lines.push(`WAIT ${Number(seconds.toFixed(3))}`);
    }
  }

  if (poseMap.length === 0) return { ok: false, reason: '任务没有产生可执行的 MOVJ 路点' };
  if (Number.isFinite(Number(speedPercent))) {
    const speed = Math.min(MAX_SPEED, Math.max(MIN_SPEED, Math.round(Number(speedPercent))));
    lines.unshift(`SET SPEED ${speed}`);
  }
  if (lines.length > MAX_DSL_STEPS) {
    return { ok: false, reason: `DSL 指令数 ${lines.length} 超过实验二执行器上限 ${MAX_DSL_STEPS}，请减少环绕帧数或路点数` };
  }
  return {
    ok: true,
    dslScript: lines.join('\n'),
    poseMap,
    goalAngles: poseMap[poseMap.length - 1].angles.slice(),
    writtenPath,
  };
}

function makePlanResult(path, startedAt, extras = {}) {
  return {
    ok: true,
    algorithm: extras.algorithm ?? 'task-decomposer',
    path: dedupePath(path),
    rawPath: dedupePath(path),
    rawLength: computePathLength(path),
    planningTimeMs: Date.now() - startedAt,
    ...extras,
  };
}

function resolveTargetCenter(taskSpec, context) {
  if (taskSpec.targetCenter) return toVector3(taskSpec.targetCenter);
  if (taskSpec.target?.position) return toVector3(taskSpec.target.position);
  const workpiece = context.api?.workstation?.workpiece;
  if (workpiece && typeof workpiece.getWorldPosition === 'function') {
    return workpiece.getWorldPosition(new THREE.Vector3());
  }
  return null;
}

function resolveGraspTarget(taskSpec, context) {
  const workpiece = context.api?.workstation?.workpiece;
  const blockSize = Number(context.api?.workstation?.blockSize ?? taskSpec.target?.size ?? workpiece?.userData?.size ?? 0.2);
  const size = Array.isArray(taskSpec.target?.size)
    ? taskSpec.target.size.slice()
    : [blockSize, blockSize, blockSize];
  let position = taskSpec.target?.position ?? taskSpec.targetPosition;
  if (!position && workpiece) {
    if (typeof workpiece.getWorldPosition === 'function') position = workpiece.getWorldPosition(new THREE.Vector3()).toArray();
    else if (workpiece.position) position = [workpiece.position.x, workpiece.position.y, workpiece.position.z];
  }
  const parsed = toVector3(position);
  if (!parsed) return { ok: false, reason: '无法确定抓取目标位置：请提供 target.position 或初始化 Workstation.workpiece' };
  return {
    ok: true,
    targetSpec: {
      ...(taskSpec.target ?? {}),
      position: parsed.toArray(),
      size,
      axis: taskSpec.target?.axis ?? 'y',
      object: workpiece ?? null,
    },
    blockSize,
  };
}

function resolveZonePose(planner, taskSpec, fallbackQuaternion, blockSize) {
  if (typeof planner.getZoneBPose !== 'function') return { ok: false, reason: '抓取模块缺少 getZoneBPose()' };
  let raw;
  try { raw = planner.getZoneBPose(); } catch (error) { return { ok: false, reason: `getZoneBPose() 失败：${error?.message ?? error}` }; }
  const position = toVector3(raw?.position ?? raw?.pose?.position ?? raw);
  if (!position) return { ok: false, reason: 'getZoneBPose() 未返回有效位置' };
  const quaternion = toQuaternion(raw?.quaternion ?? raw?.pose?.quaternion) ?? fallbackQuaternion?.clone?.() ?? new THREE.Quaternion();
  const placeHeight = Number(taskSpec.placeHeight ?? blockSize) || blockSize;
  const approachHeight = Number(taskSpec.approachHeight ?? 0.1) || 0.1;
  const top = position.clone();
  top.y += placeHeight;
  return {
    ok: true,
    place: { position: top, quaternion },
    approach: { position: top.clone().add(new THREE.Vector3(0, approachHeight, 0)), quaternion },
    retreat: { position: top.clone().add(new THREE.Vector3(0, approachHeight * 2, 0)), quaternion },
  };
}

function getGraspPlanner(taskSpec, context) {
  const planner = taskSpec.graspPlanner ?? context.graspPlanner ?? context.api?.graspPlanner ?? null;
  if (!planner || typeof planner.planThreeStageGrasp !== 'function') {
    return {
      ok: false,
      reason: '抓取规划器缺少 planThreeStageGrasp，无法生成三段位姿',
    };
  }
  return { ok: true, planner };
}

function normalizeStages(stageResult, fallbackQuaternion) {
  if (stageResult?.ok === false) return { ok: false, reason: stageResult.reason ?? 'planThreeStageGrasp 失败' };
  const poses = Array.isArray(stageResult?.poses) ? stageResult.poses : [];
  const preGrasp = normalizePose(stageResult?.preGrasp ?? stageResult?.approach ?? stageResult?.pre ?? poses[0], fallbackQuaternion);
  const grasp = normalizePose(stageResult?.grasp ?? stageResult?.graspPose ?? poses[1], fallbackQuaternion);
  const lift = normalizePose(stageResult?.lift ?? stageResult?.liftPose ?? poses[2], grasp?.quaternion ?? fallbackQuaternion);
  if (!preGrasp || !grasp) return { ok: false, reason: 'planThreeStageGrasp 未返回 preGrasp/grasp 位姿' };
  return {
    ok: true,
    preGrasp,
    grasp,
    lift: lift ?? {
      position: grasp.position.clone().add(new THREE.Vector3(0, Number(stageResult?.liftHeight ?? 0.12), 0)),
      quaternion: grasp.quaternion,
    },
  };
}

async function buildAvoidMove(taskSpec, context, startedAt) {
  const startQ = getStartQ(taskSpec, context);
  if (!startQ) return { ok: false, reason: '无法获取当前关节角，请在 taskSpec.startQ 中提供起点' };
  let path = null;
  let plannerResult = null;
  if (Array.isArray(taskSpec.path) && taskSpec.path.length > 0) {
    path = taskSpec.path;
  } else {
    if (!Array.isArray(taskSpec.goalQ)) return { ok: false, reason: 'avoid_move 任务缺少 goalQ' };
    if (typeof context.planJointPath !== 'function') return { ok: false, reason: '缺少 planJointPath，无法执行避障移动' };
    plannerResult = await context.planJointPath(startQ, taskSpec.goalQ, getPlannerOptions(taskSpec, context));
    if (!plannerResult?.ok) return { ok: false, reason: `避障规划失败：${plannerResult?.reason ?? '规划无解'}` };
    path = plannerResult.path;
  }
  const verification = verifyJointPath(path, context.checker, context.api, stepFor(taskSpec));
  if (!verification.ok) return { ok: false, reason: `避障路径验证失败：${verification.reason}` };
  return {
    ok: true,
    commands: [{ type: 'move', path: path.slice(), label: '点到点避障移动' }],
    steps: [{ type: 'move', label: '点到点避障移动', waypoints: path.length }],
    planResult: makePlanResult(path, startedAt, {
      algorithm: plannerResult?.algorithm ?? 'avoid_move',
      planningTimeMs: plannerResult?.planningTimeMs ?? Date.now() - startedAt,
    }),
  };
}

async function buildOrbit(taskSpec, context, startedAt, startQOverride = null) {
  const startQ = startQOverride ?? getStartQ(taskSpec, context);
  if (!startQ) return { ok: false, reason: '无法获取当前关节角，无法进入环绕轨迹' };
  const targetCenter = resolveTargetCenter(taskSpec, context);
  if (!targetCenter) return { ok: false, reason: '无法确定环绕目标中心：请提供 targetCenter 或初始化 Workstation.workpiece' };
  const orbitOptions = {
    frames: 36,
    radius: 0.6,
    elevationDeg: 0,
    ...(taskSpec.orbit ?? {}),
    ...(taskSpec.frames ? { frames: taskSpec.frames } : {}),
    ...(taskSpec.radius ? { radius: taskSpec.radius } : {}),
    ...(taskSpec.elevationDeg !== undefined ? { elevationDeg: taskSpec.elevationDeg } : {}),
    ...(taskSpec.mode ? { mode: taskSpec.mode } : {}),
    startQ,
    ikOptions: taskSpec.ikOptions ?? taskSpec.orbit?.ikOptions ?? {},
  };
  const orbit = planOrbitScan(targetCenter, context.api, context.checker, orbitOptions);
  if (!orbit.ok) return { ok: false, reason: `环绕轨迹生成失败：${orbit.reason}` };
  const connector = await connectJointPath(context, startQ, orbit.jointPath[0], stepFor(taskSpec));
  if (!connector.ok) return { ok: false, reason: connector.reason };
  const commands = [
    { type: 'move', path: connector.path, label: '进入环绕起点' },
    { type: 'move', path: orbit.jointPath, label: '360° 环绕拍摄', frames: orbit.frames },
  ];
  const path = collectPath(commands);
  return {
    ok: true,
    commands,
    steps: [
      { type: 'move', label: '进入环绕起点', waypoints: connector.path.length },
      { type: 'orbit', label: '360° 环绕拍摄', frames: orbit.frames, ikSuccessRate: orbit.ikSuccessRate },
    ],
    endQ: orbit.jointPath[orbit.jointPath.length - 1],
    planResult: makePlanResult(path, startedAt, {
      algorithm: 'orbit_scan',
      targetCenter: orbit.targetCenter,
      radius: orbit.radius,
      frames: orbit.frames,
      waypoints: orbit.waypoints,
      ikSuccessRate: orbit.ikSuccessRate,
      collisions: orbit.collisions,
    }),
  };
}

async function buildPick(taskSpec, context, startedAt, startQOverride = null) {
  const grasp = getGraspPlanner(taskSpec, context);
  if (!grasp.ok) return { ok: false, reason: grasp.reason };
  const startQ = startQOverride ?? getStartQ(taskSpec, context);
  if (!startQ) return { ok: false, reason: '无法获取当前关节角，无法执行抓取' };
  const target = resolveGraspTarget(taskSpec, context);
  if (!target.ok) return { ok: false, reason: target.reason };

  let stageResult;
  try {
    stageResult = grasp.planner.planThreeStageGrasp(target.targetSpec, {
      approachDist: Number(taskSpec.approachDist ?? 0.08),
      liftHeight: Number(taskSpec.liftHeight ?? 0.12),
    });
  } catch (error) {
    return { ok: false, reason: `planThreeStageGrasp 调用失败：${error?.message ?? error}` };
  }
  const stages = normalizeStages(stageResult, null);
  if (!stages.ok) return { ok: false, reason: stages.reason };

  const zone = resolveZonePose(grasp.planner, taskSpec, stages.grasp.quaternion, target.blockSize);
  if (!zone.ok) return { ok: false, reason: zone.reason };

  const commands = [];
  const steps = [];
  const stepRad = stepFor(taskSpec);
  let cursor = startQ;
  const moveTo = async (pose, label) => {
    const result = await pathToPose(context, cursor, pose, stepRad);
    if (!result.ok) return result;
    commands.push({ type: 'move', path: result.path, label });
    steps.push({ type: 'move', label, waypoints: result.path.length });
    cursor = result.angles ?? result.path[result.path.length - 1];
    return { ok: true };
  };

  for (const [pose, label] of [
    [stages.preGrasp, '移动到抓取预备位'],
    [stages.grasp, '移动到抓取位'],
  ]) {
    const moved = await moveTo(pose, label);
    if (!moved.ok) return { ok: false, reason: moved.reason };
  }
  commands.push({ type: 'grip', state: 'CLOSE', label: '闭合夹爪抓取' });
  steps.push({ type: 'grip', state: 'CLOSE', label: '闭合夹爪抓取' });
  commands.push({ type: 'wait', seconds: Number(taskSpec.gripSettleSeconds ?? 0.3), label: '抓取稳定' });
  steps.push({ type: 'wait', seconds: Number(taskSpec.gripSettleSeconds ?? 0.3), label: '抓取稳定' });

  const lifted = await moveTo(stages.lift, '抬升工件');
  if (!lifted.ok) return { ok: false, reason: lifted.reason };
  const approachMove = await moveTo(zone.approach, '移动到放置预备位');
  if (!approachMove.ok) return { ok: false, reason: approachMove.reason };
  const placeMove = await moveTo(zone.place, '放置到目标区');
  if (!placeMove.ok) return { ok: false, reason: placeMove.reason };

  commands.push({ type: 'grip', state: 'OPEN', label: '张开夹爪释放' });
  steps.push({ type: 'grip', state: 'OPEN', label: '张开夹爪释放' });
  commands.push({ type: 'wait', seconds: Number(taskSpec.releaseSettleSeconds ?? 0.3), label: '释放稳定' });
  steps.push({ type: 'wait', seconds: Number(taskSpec.releaseSettleSeconds ?? 0.3), label: '释放稳定' });

  const retreat = await moveTo(zone.retreat, '撤离放置区');
  if (!retreat.ok) return { ok: false, reason: retreat.reason };

  const path = collectPath(commands);
  return {
    ok: true,
    commands,
    steps,
    endQ: cursor,
    planResult: makePlanResult(path, startedAt, {
      algorithm: 'pick_and_place',
      grasp: {
        preGrasp: stages.preGrasp.position.toArray(),
        grasp: stages.grasp.position.toArray(),
        lift: stages.lift.position.toArray(),
        zone: zone.place.position.toArray(),
      },
    }),
  };
}

/**
 * 将结构化任务展开为动作序列，并编译为实验二 DSL。
 *
 * @param {object} taskSpec - { task, goalQ?, target?, destination?, startQ?, speedPercent?, ... }
 * @param {object} context - { api, checker, planJointPath, runOptions, graspPlanner? }
 * @returns {Promise<{ok:boolean, steps:Array, dslScript:string, poseMap:Array, goalAngles:number[]|null, planResult?:object, reason:string}>}
 */
export async function decomposeTaskToDSL(taskSpec, context = {}) {
  const startedAt = Date.now();
  if (!taskSpec || typeof taskSpec !== 'object' || Array.isArray(taskSpec)) {
    return failure('taskSpec 必须是包含 task 字段的对象');
  }
  const task = String(taskSpec.task ?? '').trim();
  if (!task) return failure('taskSpec 缺少 task 字段');

  let built;
  if (task === 'avoid_move') {
    built = await buildAvoidMove(taskSpec, context, startedAt);
  } else if (task === 'orbit_scan') {
    built = await buildOrbit(taskSpec, context, startedAt);
  } else if (task === 'pick_and_place') {
    built = await buildPick(taskSpec, context, startedAt);
  } else if (task === 'full_pipeline') {
    const grasp = getGraspPlanner(taskSpec, context);
    if (!grasp.ok) return failure(grasp.reason);
    const orbit = await buildOrbit(taskSpec, context, startedAt);
    if (!orbit.ok) return failure(orbit.reason);
    const pick = await buildPick(taskSpec, context, startedAt, orbit.endQ);
    if (!pick.ok) return failure(pick.reason);
    const commands = [...orbit.commands, ...pick.commands];
    built = {
      ok: true,
      commands,
      steps: [...orbit.steps, ...pick.steps],
      planResult: makePlanResult(collectPath(commands), startedAt, {
        algorithm: 'full_pipeline',
        orbit: orbit.planResult,
        grasp: pick.planResult?.grasp ?? null,
      }),
    };
  } else {
    return failure(`不支持的任务类型 “${task}”；可用：avoid_move / orbit_scan / pick_and_place / full_pipeline`);
  }

  if (!built.ok) return failure(built.reason);

  const dsl = buildDSL(built.commands, getStartQ(taskSpec, context), taskSpec.speedPercent);
  if (!dsl.ok) return failure(dsl.reason);

  const planResult = built.planResult ?? makePlanResult(collectPath(built.commands), startedAt);
  planResult.path = collectPath(built.commands);
  planResult.rawPath = planResult.path;

  return {
    ok: true,
    steps: built.steps ?? [],
    dslScript: dsl.dslScript,
    poseMap: dsl.poseMap,
    goalAngles: dsl.goalAngles,
    planResult,
    reason: 'ok',
  };
}

export default { decomposeTaskToDSL };
