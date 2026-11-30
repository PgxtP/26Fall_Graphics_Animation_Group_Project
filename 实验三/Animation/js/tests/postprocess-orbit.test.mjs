import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const root = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '../..');
const cache = new Map();
function url(file) {
  if (cache.has(file)) return cache.get(file);
  const source = fs.readFileSync(path.join(root, file), 'utf8').replace(
    /from '([^']+)'/g,
    (_, name) => `from '${url(name === 'three' ? 'js/vendor/three/build/three.core.js' : path.posix.normalize(path.posix.join(path.posix.dirname(file), name)))}'`,
  );
  const value = `data:text/javascript;base64,${Buffer.from(source).toString('base64')}`;
  cache.set(file, value);
  return value;
}

const THREE = await import(url('js/vendor/three/build/three.core.js'));
const {
  shortcutPath,
  smoothPathBSpline,
  timeParameterizePath,
  postProcessPath,
  verifyPath,
} = await import(url('js/path-smoother.js'));
const { planOrbitScan } = await import(url('js/orbit-scanner.js'));
const { decomposeTaskToDSL } = await import(url('js/task-decomposer.js'));
const { createSmartGateway } = await import(url('js/smart-gateway.js'));

function freeChecker(overrides = {}) {
  return {
    defaultEdgeStep: 0.05,
    getStats: () => ({ configChecks: 0 }),
    isConfigFree: () => ({ free: true }),
    isEdgeFree: () => ({ free: true }),
    ...overrides,
  };
}

function makeApi({ startQ = [0, 0, 0, 0, 0], failAt = -1, solution = [0.1, 0.2, 0.3, 0.4, 0.5], vary = false } = {}) {
  let calls = 0;
  const joints = startQ.map((angle, index) => ({
    angle,
    lower: -Math.PI,
    upper: Math.PI,
    name: `J${index + 1}`,
  }));
  return {
    joints,
    solveIK(position, quaternion, currentJoints) {
      const index = calls;
      calls += 1;
      if (index === failAt) return { angles: currentJoints, converged: false, error: 1 };
      const angles = vary
        ? [position.x * 0.5, position.y * 0.5, position.z * 0.5, 0.1, 0.2]
        : solution.slice();
      return { angles, converged: true, error: 0.0001 };
    },
  };
}

console.log('--- [1] 捷径裁剪 + B 样条 + 时间参数化 ---');
{
  const checker = freeChecker();
  const path = [
    [0, 0, 0, 0, 0],
    [0.02, 0, 0, 0, 0],
    [0.04, 0, 0, 0, 0],
    [0.06, 0, 0, 0, 0],
  ];
  const shortcut = shortcutPath(path, checker);
  assert.equal(shortcut.ok, true);
  assert.equal(shortcut.path.length, 2);
  assert.deepEqual(shortcut.path[0], path[0]);
  assert.deepEqual(shortcut.path[shortcut.path.length - 1], path[path.length - 1]);

  const smooth = smoothPathBSpline(path);
  assert.equal(smooth.ok, true);
  assert.ok(smooth.path.length >= path.length);
  assert.deepEqual(smooth.path[0], path[0]);
  assert.deepEqual(smooth.path[smooth.path.length - 1], path[path.length - 1]);
  assert.ok(smooth.path.every((q) => q.every(Number.isFinite)));

  const timing = timeParameterizePath(path, [1, 1, 1, 1, 1]);
  assert.equal(timing.ok, true);
  assert.ok(timing.duration > 0);
  assert.equal(timing.times.length, path.length);
  assert.ok(timing.velocities.flat().every(Number.isFinite));

  const sampled = timeParameterizePath(path, [1, 1, 1, 1, 1], { sampleDt: 0.01 });
  assert.equal(sampled.ok, true);
  assert.ok(sampled.path.length > 1);
  assert.ok(sampled.times.every((time, index) => index === 0 || time >= sampled.times[index - 1]));
}
console.log('PASS: 三步后处理基础行为');

console.log('--- [2] postProcessPath 串行执行与 1° 重验 ---');
{
  const checker = freeChecker();
  const path = [
    [0, 0, 0, 0, 0],
    [0.1, 0.02, 0, 0, 0],
    [0.2, 0.04, 0, 0, 0],
    [0.3, 0.06, 0, 0, 0],
  ];
  const result = postProcessPath(path, checker, {
    verifyStepRad: Math.PI / 180,
    jointVelLimits: [1, 1, 1, 1, 1],
  });
  assert.equal(result.ok, true);
  assert.equal(result.verified, true);
  assert.deepEqual(result.path[0], path[0]);
  assert.deepEqual(result.path[result.path.length - 1], path[path.length - 1]);
  assert.ok(result.stats.finalPoints >= 2);

  const blocked = freeChecker({ isEdgeFree: () => ({ free: false, reason: 'blocked' }) });
  const failed = postProcessPath(path, blocked);
  assert.equal(failed.ok, false);
  assert.equal(failed.verified, false);
  const verification = verifyPath(path, blocked, Math.PI / 180);
  assert.equal(verification.ok, false);
  assert.ok(verification.reason.includes('碰撞'));
}
console.log('PASS: postProcessPath 与强制重验');

console.log('--- [3] 360° 环绕：球坐标、Look-At 朝向与天顶万向节锁 ---');
{
  const api = makeApi();
  const checker = freeChecker();
  const center = new THREE.Vector3(0, 0, 0);
  const result = planOrbitScan(center, api, checker, { frames: 8, radius: 1, elevationDeg: 0 });
  assert.equal(result.ok, true);
  assert.equal(result.waypoints.length, 8);
  assert.equal(result.jointPath.length, 8);
  assert.equal(result.ikSuccessRate, 1);

  for (const waypoint of result.waypoints) {
    const position = new THREE.Vector3(...waypoint.position);
    assert.ok(Math.abs(position.distanceTo(center) - 1) < 1e-9);
    const expectedDirection = center.clone().sub(position).normalize();
    const tcpZ = new THREE.Vector3(0, 0, 1).applyQuaternion(new THREE.Quaternion(...waypoint.quaternion));
    assert.ok(tcpZ.dot(expectedDirection) > 0.999, 'TCP +Z 应指向目标中心');
  }

  const top = planOrbitScan(center, makeApi(), checker, { frames: 4, radius: 0.5, elevationDeg: 90 });
  assert.equal(top.ok, true);
  assert.equal(top.waypoints.length, 4);
  assert.ok(top.waypoints.every((waypoint) => waypoint.quaternion.every(Number.isFinite)));
}
console.log('PASS: 环绕轨迹与姿态验证');

console.log('--- [4] 环绕失败分支：IK 不收敛 / 位形碰撞 ---');
{
  const ikFail = planOrbitScan({ x: 0, y: 0, z: 0 }, makeApi({ failAt: 2 }), freeChecker(), { frames: 8 });
  assert.equal(ikFail.ok, false);
  assert.ok(ikFail.collisions.some((item) => item.type === 'ik'));
  assert.ok(ikFail.reason.length > 0);

  const collision = planOrbitScan(
    { x: 0, y: 0, z: 0 },
    makeApi(),
    freeChecker({ isConfigFree: () => ({ free: false, reason: 'in obstacle' }) }),
    { frames: 4 },
  );
  assert.equal(collision.ok, false);
  assert.ok(collision.collisions.some((item) => item.type === 'collision'));
}
console.log('PASS: 环绕失败诊断');

console.log('--- [5] 任务分解：avoid_move / orbit_scan ---');
{
  const api = makeApi({ startQ: [0, 0, 0, 0, 0], vary: true });
  const checker = freeChecker();
  const planJointPath = async (startQ, goalQ) => ({
    ok: true,
    algorithm: 'RRT*',
    path: [startQ.slice(), goalQ.slice()],
    planningTimeMs: 1,
  });

  const avoid = await decomposeTaskToDSL(
    { task: 'avoid_move', startQ: [0, 0, 0, 0, 0], goalQ: [1, 1, 1, 1, 1] },
    { api, checker, planJointPath },
  );
  assert.equal(avoid.ok, true);
  assert.ok(avoid.dslScript.includes('MOVJ P'));
  assert.ok(avoid.poseMap.length >= 1);
  assert.deepEqual(avoid.goalAngles, [1, 1, 1, 1, 1]);

  const orbit = await decomposeTaskToDSL(
    { task: 'orbit_scan', targetCenter: [0, 0, 0], frames: 6, radius: 0.6 },
    { api, checker, planJointPath },
  );
  assert.equal(orbit.ok, true);
  assert.ok(orbit.dslScript.includes('MOVJ'));
  assert.ok(orbit.steps.some((step) => step.type === 'orbit'));
  assert.ok(orbit.poseMap.length >= 6);
}
console.log('PASS: 任务分解 avoid_move / orbit_scan');

console.log('--- [6] 抓取分支：抓取接口校验与 mock 规划器生成 DSL ---');
{
  const api = makeApi({ startQ: [0, 0, 0, 0, 0], vary: true });
  const checker = freeChecker();
  const planJointPath = async (startQ, goalQ) => ({ ok: true, path: [startQ.slice(), goalQ.slice()] });

  const missing = await decomposeTaskToDSL(
    { task: 'pick_and_place', target: { position: [0.3, 0.2, 0.3] } },
    { api, checker, planJointPath },
  );
  assert.equal(missing.ok, false);
  assert.ok(missing.reason.includes('抓取规划器缺少'));

  const graspPlanner = {
    planThreeStageGrasp() {
      return {
        ok: true,
        preGrasp: { position: [0.4, 0.4, 0.4], quaternion: [0, 0, 0, 1] },
        grasp: { position: [0.4, 0.2, 0.4], quaternion: [0, 0, 0, 1] },
        lift: { position: [0.4, 0.5, 0.4], quaternion: [0, 0, 0, 1] },
      };
    },
    getZoneBPose() {
      return { position: [-0.4, 0, -0.4], quaternion: [0, 0, 0, 1] };
    },
  };
  const picked = await decomposeTaskToDSL(
    { task: 'pick_and_place', target: { position: [0.3, 0.2, 0.3] }, targetSize: 0.2 },
    { api, checker, planJointPath, graspPlanner },
  );
  assert.equal(picked.ok, true);
  assert.ok(picked.dslScript.includes('GRIP CLOSE'));
  assert.ok(picked.dslScript.includes('GRIP OPEN'));
  assert.ok(picked.poseMap.length >= 4);
  assert.ok(picked.steps.some((step) => step.type === 'grip' && step.state === 'CLOSE'));

  const fullMissing = await decomposeTaskToDSL(
    { task: 'full_pipeline', targetCenter: [0, 0, 0] },
    { api, checker, planJointPath },
  );
  assert.equal(fullMissing.ok, false);
  assert.ok(fullMissing.reason.includes('抓取规划器缺少'));
}
console.log('PASS: 抓取接口与 DSL 生成');

console.log('--- [7] 网关真实钩子：postProcessor + taskDecomposer ---');
{
  const checker = freeChecker();
  const api = makeApi({ vary: true });
  const driverInputs = [];
  const gateway = createSmartGateway(api, {
    checker,
    postProcessor: (pathQ, c, options) => postProcessPath(pathQ, c, options),
    taskDecomposer: (taskSpec, context) => decomposeTaskToDSL(taskSpec, context),
    driverExecute: async ({ dslBundle }) => {
      driverInputs.push(dslBundle?.dslScript ?? null);
      return { ok: true };
    },
  });

  const avoid = await gateway.submitTask(
    { task: 'avoid_move', startQ: [0, 0, 0, 0, 0], goalQ: [1, 1, 1, 1, 1] },
    { seed: 42 },
  );
  assert.equal(avoid.ok, true);
  assert.equal(avoid.planResult.postProcessed, true);
  assert.ok(avoid.planResult.smoothedLength > 0);

  const orbit = await gateway.submitTask(
    { task: 'orbit_scan', targetCenter: [0, 0, 0], frames: 6, radius: 0.6 },
    { seed: 42 },
  );
  assert.equal(orbit.ok, true);
  assert.ok(orbit.dslBundle.dslScript.includes('MOVJ'));
  assert.equal(driverInputs.length, 2);
  assert.equal(driverInputs[0], null);
  assert.ok(driverInputs[1].includes('MOVJ'));
}
console.log('PASS: 网关钩子串联');

console.log('ALL POSTPROCESS/ORBIT TESTS PASSED');
