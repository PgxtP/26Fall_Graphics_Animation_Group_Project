import { createPlannerVisualizer } from './planner-visualizer.js';

/** 组员 A：只绑定控制台与已存在的智能网关，不实现规划或状态机。 */
export function bindGatewayPanel(api, visualizer) {
  const byId = (id) => document.getElementById(id);
  const gateway = api.gateway;
  const form = byId('gateway-form');
  const mode = byId('gateway-input-mode');
  const text = byId('gateway-task-input');
  const goal = byId('gateway-goal');
  const algorithm = byId('gateway-algorithm');
  const submit = byId('gateway-submit');
  const status = byId('gateway-status');
  const detail = byId('gateway-message');
  const progress = byId('gateway-progress');
  const pct = byId('gateway-progress-text');
  const log = byId('gateway-log');
  const output = byId('gateway-result');
  let running = false;

  function appendLog(message) {
    const time = new Date().toLocaleTimeString('zh-CN', { hour12: false });
    log.textContent = `${time}  ${message}\n${log.textContent}`.slice(0, 6000);
  }

  function showState(event) {
    status.dataset.status = event.status;
    status.textContent = event.status;
    detail.textContent = event.message || event.reason || '等待任务';
    const value = Math.max(0, Math.min(100, Number(event.progress) || 0));
    progress.value = value;
    pct.textContent = `${Math.round(value)}%`;
    if (event.message) appendLog(`${event.status} · ${event.message}`);
    if (event.planResult) {
      const result = event.planResult;
      visualizer.renderTree(result.tree ?? result.exploredNodes ?? [], { color: result.algorithm === 'A*' ? 0xd39bff : 0x59bfff });
      visualizer.renderPath(result.path, { ok: result.ok });
      output.textContent = `${result.algorithm || '规划'}：${result.path?.length || 0} 个关节位形；规划耗时 ${Number(result.planningTimeMs || 0).toFixed(1)} ms。`;
    }
    if (event.reason) output.textContent = `失败原因：${event.reason}`;
    if (event.status === 'DONE') output.textContent += '\n机械臂已到达目标，任务完成。';
    submit.disabled = running || ['PLANNING', 'EXECUTING'].includes(event.status);
  }

  const unsubscribe = gateway.subscribe(showState);
  showState({ ...gateway.getState(), message: '等待任务' });

  mode.addEventListener('change', () => {
    const json = mode.value === 'json';
    text.placeholder = json ? '{"task":"avoid_move","goalQ":[0.45,0.25,-0.2,0.15,0.35]}' : '例如：避障移动到指定目标位形';
    text.value = json ? '{\n  "task": "avoid_move",\n  "goalQ": [0.45, 0.25, -0.2, 0.15, 0.35]\n}' : '';
    goal.closest('label').hidden = json;
  });

  function readTask() {
    let task;
    if (mode.value === 'json') {
      task = JSON.parse(text.value);
      if (!task || typeof task !== 'object' || Array.isArray(task) || !task.task) throw new Error('JSON 必须是包含 task 字段的对象');
    } else {
      const parsed = api.parseNaturalLanguageTask(text.value);
      if (!parsed.ok) throw new Error(parsed.error);
      task = parsed.taskSpec;
      const pointToPoint = task.task === 'avoid_move';
      if (pointToPoint && goal.value.trim()) {
        const values = goal.value.split(/[,，\s]+/).map(Number);
        if (values.length !== 5 || !values.every(Number.isFinite)) throw new Error('目标关节角须填写 5 个弧度值');
        task.goalQ = values;
      }
      if (pointToPoint && !task.goalQ) throw new Error('避障移动需要目标关节角 goalQ；环绕/抓取任务可留空，由任务分解器执行。');
    }
    // 只有点到点任务允许携带 goalQ；否则网关会把高层任务误判成点到点，绕过任务分解器。
    if (task.task !== 'avoid_move') delete task.goalQ;
    task.algorithm = algorithm.value;
    if (task.goalQ && (task.goalQ.length !== 5 || !task.goalQ.every(Number.isFinite))) throw new Error('goalQ 须为 J1–J5 的五个弧度数值');
    if (!task.goalQ && task.task === 'avoid_move') throw new Error('avoid_move 需要 goalQ；环绕/抓取任务可留空，由任务分解器执行。');
    return task;
  }

  form.addEventListener('submit', async (event) => {
    event.preventDefault();
    if (running) return;
    let task;
    try { task = readTask(); }
    catch (error) { output.textContent = error.message; appendLog(`输入错误 · ${error.message}`); return; }
    visualizer.clear();
    if (byId('gateway-show-inflation').checked) {
      visualizer.renderInflation(api.cspace?.getObstacles?.() || []);
    }
    running = true;
    submit.disabled = true;
    output.textContent = '任务已提交。';
    try {
      const result = await gateway.submitTask(task, { seed: 42, maxIterations: 400, stopOnFirstSolution: true });
      if (!result.ok) {
        output.textContent = `失败原因：${result.reason}`;
        // 仅在碰撞检查实际给出三维命中点时绘制标记，不伪造碰撞位置。
        const hit = api.cspace?.isConfigFree?.(task.goalQ)?.hitPoint;
        if (hit) visualizer.highlightCollision(hit);
      }
    } catch (error) { output.textContent = `任务调用失败：${error.message}`; appendLog(output.textContent); }
    finally { running = false; submit.disabled = false; }
  });

  byId('gateway-clear').addEventListener('click', () => { visualizer.clear(); output.textContent = '已清除三维规划标记。'; });
  byId('gateway-reset').addEventListener('click', () => {
    if (gateway.reset() === false) { output.textContent = '任务进行中，不能复位状态。'; return; }
    visualizer.clear();
  });
  for (const name of ['search', 'path', 'collision', 'inflation']) {
    byId(`gateway-show-${name}`).addEventListener('change', (event) => {
      visualizer.setVisible(name, event.target.checked);
      if (name === 'inflation' && event.target.checked) visualizer.renderInflation(api.cspace?.getObstacles?.() || []);
    });
  }
  return { unsubscribe, dispose() { unsubscribe(); visualizer.dispose(); } };
}

// robot-model.js 在全部底座就绪后才设置 window.robotSimulation。
// 由本模块自行等待，避免修改组长负责的集成文件。
if (typeof window !== 'undefined' && typeof document !== 'undefined') {
  const timer = window.setInterval(() => {
    const api = window.robotSimulation;
    const scene = api?.robot?.parent;
    if (!api?.gateway || !scene) return;
    window.clearInterval(timer);
    bindGatewayPanel(api, createPlannerVisualizer(scene, api));
  }, 100);
}
