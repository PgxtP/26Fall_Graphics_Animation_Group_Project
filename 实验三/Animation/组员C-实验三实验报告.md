# 第 5 章 路径后处理、环绕扫描与任务分解（组员 C）

## 5.1 本章任务与边界

本章完成实验三中“规划结果到可执行动作”的三段工作：

1. **路径三步后处理**：对已有规划器输出的关节路点做捷径裁剪、B 样条平滑和时间参数化，并在返回前按 1° 弧长重新做碰撞验证。
2. **360° 环绕拍摄轨迹**：以目标中心为球心生成环绕 TCP 位姿，逐帧求逆解并做关节限位、位形碰撞和相邻帧碰撞检查。
3. **任务分解与 DSL 生成**：把结构化任务展开为“移动 / 夹爪 / 等待”动作序列，编译为实验二 DSL，同时输出 `poseMap` 和末位形 `goalAngles`。

边界说明：

- 本章不修改 A* / RRT / RRT* 的搜索逻辑，也不直接改机器人关节；碰撞判断一律通过传入的 `checker`（`createCSpaceChecker`）完成。
- 抓取与放置通过抓取规划器提供的 `planThreeStageGrasp`、`getZoneBPose` 完成三段式抓取与放置。本章代码只依赖这两个接口，不静态 `import` 具体实现，以保持任务分解与抓取实现的解耦。
- 本章只生成本地仿真轨迹，不替代真实机器人安全规范；长度沿用模型资产单位，不标注为米。

本章代码文件：`js/path-smoother.js`、`js/orbit-scanner.js`、`js/task-decomposer.js`、`js/tests/postprocess-orbit.test.mjs`；集成改动位于 `js/robot-model.js`、`js/gateway-panel.js`、`index.html`。

## 5.2 路径三步后处理

### 5.2.1 捷径裁剪

输入为按 J1～J5 排列的关节角点列 `pathQ = [q0, q1, …, qn]`，每个 `qi` 是弧度数组。`shortcutPath(pathQ, checker, options)` 从当前锚点 `qi` 出发，按“从最远路点向近处回退”的顺序尝试直连：

\[
\text{keep } q_j \iff \text{checker.isEdgeFree}(q_i, q_j, \Delta s)
\]

其中 `Δs` 默认取 `0.05 rad`（若 `checker.defaultEdgeStep` 存在则优先使用）。第一条通过检查的边被保留，锚点跳到 `qj`，继续直到终点。这样只删除冗余路点，不改变起点和终点；被删除的局部路径一定被一条已通过碰撞检查的直连边替代。

实现上还做了三件事：

- 起点、终点强制保留；若迭代上限提前耗尽，补回终点，避免路径断开。
- 相邻重复位形去重，避免 DSL 里出现零位移 `MOVJ`。
- 返回 `beforeLength / afterLength / removedPoints / iterations`，便于网关日志和报告对比。

最坏时间复杂度为 `O(n²)` 次边检查，但实际路径通常只有几十个点，且从最远点开始尝试会快速减少检查次数。该步骤只做“删点”，不会把原本碰撞的路径变安全，因此末尾仍需 5.2.4 的强制重验。

### 5.2.2 均匀 B 样条平滑

`shortcutPath` 的结果作为控制点，构造夹持（clamped）均匀 B 样条：

\[
C(u)=\sum_{i=0}^{n-1} N_{i,p}(u) P_i,\qquad u\in[0,1]
\]

- 控制点 `P_i` 就是裁剪后的路点，不额外做拟合，因此曲线始终“贴着折线”，不会像插值样条那样在关节空间过冲。
- 次数 `p = min(3, n-1)`，默认三次；节点向量两端各重复 `p+1` 次，使首尾控制点被曲线精确通过。
- 采样数为 `(n-p) × samplesPerSegment`，默认每段 8 个采样；总点数上限 240。超过上限时自动降低每段采样数，保证输出有界。
- 用 de Boor 算法求值；首尾再显式覆盖为原始首尾点，消除浮点误差。
- 若平滑结果出现非有限值，返回 `ok:false`，由上层回退。

夹持 B 样条的选择是安全性考虑：它不强制通过中间路点，只把中间点当作“引力点”，所以曲线更短、更圆滑；代价是可能偏离原始路点，因此必须配合 5.2.4 的碰撞重验。

### 5.2.3 时间参数化

对平滑后路径的每一段 `Δq = q_i − q_{i−1}`，按各关节速度、加速度上限计算最短持续时间。默认五次多项式：

\[
s(u)=10u^3-15u^4+6u^5
\]

\[
v_{\max}=\frac{1.875\,\Delta q}{T},\qquad
a_{\max}=\frac{5.7735\,\Delta q}{T^2}
\]

因此

\[
T=\max\left(
1.875\max_i\frac{|\Delta q_i|}{v_i},\;
\sqrt{5.7735\max_i\frac{|\Delta q_i|}{a_i}},\;
T_{\min}
\right)
\]

三次多项式对应系数为 `1.5` 和 `6`；`T_min` 默认 `0.05 s`，防止零位移段出现除零。时间戳为各段时长的累加，末段时间即总时长。

速度限幅的输入可以是：

- 数字：视为最大速度，最大加速度取 `2×` 该值；
- 对象：读取 `maxVelocity / vmax / velocity` 与 `maxAcceleration / amax / acceleration`；
- 缺省：速度 `1`、加速度 `2`。

若提供 `sampleDt`，按固定时间步重新采样，并用五次/三次导数计算瞬时速度，最多 5000 点；否则输出原始路点的时间戳，速度取相邻段平均。该结果供网关显示、轨迹分析和后续图表使用，不改变几何路径。

### 5.2.4 1° 弧长重验与回退

`postProcessPath(pathQ, checker, options)` 按固定顺序执行：

1. `shortcutPath`；
2. `smoothPathBSpline`；
3. `verifyPath`，步长默认 `π/180 rad`（1°）；
4. `timeParameterizePath`。

`verifyPath` 对每个路点检查 `checker.isConfigFree`，对每条边检查 `checker.isEdgeFree(qA, qB, 1°)`；一旦失败，返回 `failedAt` 和具体原因（第几个点、第几段、什么障碍）。

若平滑路径重验失败，依次回退：

```text
smoothed → shortcut-fallback → raw-fallback → ok:false
```

只有回退后的路径也通过 1° 重验，才返回 `ok:true`；否则返回 `verified:false`，绝不把未验证路径交给执行器。网关在 `planJointPath` 中还会按 `edgeStepRad`（默认 0.05 rad）再做一次边检查，形成“后处理 1° 重验 + 网关二次复验”的双保险。

## 5.3 360° 环绕拍摄轨迹

### 5.3.1 球坐标参数化

给定目标中心 `C = (Cx, Cy, Cz)`、半径 `R`、仰角 `e`，第 `i` 帧的 TCP 位置为：

\[
P_i = C + R\left(\cos e\cos\varphi_i,\;\sin e,\;\cos e\sin\varphi_i\right)
\]

\[
\varphi_i = \varphi_0 + \frac{2\pi i}{N}
\]

默认 `N = 36`、`R = 0.6`、`e = 0`、`φ0 = 0`。`closed=true` 时多生成一帧 `φ=2π`，便于闭合轨迹显示；`mode` 目前只作为结果元数据保留，实际按角度等分。所有帧到 `C` 的距离恒为 `R`，因此“环绕”在几何上是严格的球面圆，不会因关节插值而漂移。

### 5.3.2 Look-At 姿态

要求 TCP 的 `+Z` 轴始终指向目标中心。Three.js 的 `Matrix4.lookAt(eye, target, up)` 生成的旋转满足：

\[
z = \frac{eye-target}{\|eye-target\|}
\]

因此把 `eye` 设为目标中心 `C`、`target` 设为相机位置 `P`，得到：

\[
z = \frac{C-P}{\|C-P\|}
\]

即 `+Z` 从 `P` 指向 `C`。再令：

\[
x = \frac{up \times z}{\|up \times z\|},\qquad
y = z \times x
\]

由 `R = [x\;y\;z]` 转成四元数，即为该帧的 TCP 姿态。

当视线与 `up` 接近平行（`|direction·up| > 0.999`）时，`lookAt` 退化，代码切换 `up`：

- 若 `|direction.y| > 0.9`，改用 `(0,0,1)`；
- 否则改用 `(0,1,0)`；
- 仍平行则用 `(1,0,0)`。

这样在天顶/天底附近仍能得到有限四元数，避免万向节锁导致的 `NaN` 姿态。

本实验机器人为 5-DOF，而完整 TCP 姿态有 3 个转动自由度；Look-At 只约束光轴方向（2 个自由度），绕光轴的滚转仍未约束，由 IK 的分支选择决定。这是 5-DOF 欠约束的正常现象，报告中不把“滚转唯一”作为验收条件，只要求 `+Z` 指向目标和四元数有限。

### 5.3.3 逐帧验证与返回

每一帧依次执行：

1. 用上一帧成功解作为初值调用 `api.solveIK(position, quaternion, previous, ikOptions)`；没有绑定求解器时退回 `solveIK(api, …)`。
2. 检查 IK 是否收敛、返回的关节角是否有限。
3. 按 `api.joints[i].lower/upper` 检查关节限位。
4. 调用 `checker.isConfigFree(angles)` 检查该位形。
5. 调用 `checker.isEdgeFree(previous, angles, 0.05)` 检查与上一帧之间的连续运动。

默认 `strict=true`：任一帧失败立即停止，返回 `ok:false` 和第一条失败原因；`strict=false` 时跳过失败帧继续，只要至少一帧成功就返回 `ok:true`，但 `ikSuccessRate < 1`，调用方可据此拒绝执行。

返回结构：

```js
{
  ok, waypoints, jointPath, ikSuccessRate, collisions,
  reason, targetCenter, radius, elevationDeg, frames, mode
}
```

`waypoints[i]` 含 `position`、`quaternion`、`angles`、`phaseDeg`、`converged`、`posError`、`rotError`；`collisions` 的 `type` 为 `ik`、`limit`、`collision` 或 `edge-collision`，便于界面区分“解不出来”“超限”“撞障碍”“两帧之间撞”。

## 5.4 任务分解与 DSL 生成

### 5.4.1 支持的任务

`decomposeTaskToDSL(taskSpec, context)` 是异步函数，支持四类任务：

| `task` | 必要输入 | 行为 | 抓取接口依赖 |
|---|---|---|---|
| `avoid_move` | `goalQ`，或直接给 `path` | 调 `context.planJointPath` 做 A*/RRT/RRT*，验证后生成移动序列 | 不需要 |
| `orbit_scan` | `targetCenter`，或已初始化 `workstation.workpiece` | 生成环绕轨迹，并规划“当前位形 → 环绕起点”的连接路径 | 不需要 |
| `pick_and_place` | `target.position`（或 `workpiece`），抓取规划器 | 预备位 → 抓取位 → `GRIP CLOSE` → 抬升 → 放置预备位 → 放置位 → `GRIP OPEN` → 撤离 | 需要 |
| `full_pipeline` | 上述两者 | 先环绕拍摄，再从环绕末位形执行抓取放置 | 需要 |

`context` 约定：

```js
{
  api,              // window.robotSimulation
  checker,          // createCSpaceChecker 实例
  planJointPath,    // 规划函数（由调用方提供）
  runOptions        // 算法、种子、迭代上限等
}
```

`avoid_move` 先取 `taskSpec.startQ`，否则取 `api.joints` 当前角；有 `taskSpec.path` 时直接验证该路径，否则调用 `planJointPath`。`orbit_scan` 的目标中心解析顺序为 `targetCenter` → `target.position` → `workstation.workpiece` 世界坐标。`pick_and_place` 的目标位置解析顺序为 `target.position` → `targetPosition` → `workpiece` 世界坐标；尺寸取 `workstation.blockSize` 或 `target.size`。

### 5.4.2 抓取接口与三段位姿

`pick_and_place` / `full_pipeline` 通过抓取规划器提供的两个能力完成：

- `planThreeStageGrasp(targetSpec, { approachDist, liftHeight })`：返回 `preGrasp / grasp / lift` 三段位姿；
- `getZoneBPose()`：返回放置区桌面中心位姿。

抓取规划器在进入运动前给出三段位姿，`full_pipeline` 先取位姿再生成环绕/移动动作，保证整条 DSL 与抓取位姿一致。三段位姿被归一化为 `preGrasp / grasp / lift`；`getZoneBPose()` 的 `y` 加 `placeHeight`（默认 `blockSize`）得到物块中心高度，再分别加 `0.1` 和 `0.2` 生成放置预备位与撤离位。若抓取规划器返回失败或位姿不完整，任务返回 `ok:false`，不会产生半截 DSL。

每个目标位姿通过 `pathToPose` 连接：先尝试 IK，再检查限位/位形碰撞/与上一位形的直连边；直连不安全时调用 `planJointPath` 规划绕行路径，并对规划结果再次做逐点、逐边验证。

### 5.4.3 DSL 映射

动作序列由三类命令组成：

```js
{ type: 'move', path: number[][] }
{ type: 'grip', state: 'CLOSE' | 'OPEN' }
{ type: 'wait', seconds: number }
```

`buildDSL` 的顺序映射：

| 内部命令 | DSL 行 | 说明 |
|---|---|---|
| 第一条移动前 | `SET SPEED n` | 限幅到 10～100，缺省不写 |
| 每个非重复路点 | `MOVJ Pk` | `poseMap` 追加 `{name:'Pk', angles:[...]}` |
| 夹爪闭合/张开 | `GRIP CLOSE` / `GRIP OPEN` | 与实验二解释器一致 |
| 等待 | `WAIT s` | 限制在 0～60 s，保留三位小数 |

生成规则：

- 与当前位形相同的路点跳过，避免零位移指令。
- 总行数（含 `SET SPEED`）不得超过 500；超过则返回失败，并提示减少环绕帧数或路点。
- `goalAngles` 取最后一个 `MOVJ` 的关节角；`poseMap` 为数组，可直接交给实验二 DSL 解释器。
- 不生成 `MOVL`：本实验的移动均由关节空间规划器给出，`MOVJ` 与路径点语义一致；`MOVL` 用于笛卡尔直线任务。

返回：

```js
{
  ok, steps, dslScript, poseMap, goalAngles,
  planResult, reason
}
```

`steps` 是面向界面的动作摘要（移动/环绕/夹爪/等待）；`planResult.path` 为去重后的关节路径，供页面可视化层绘制；`planResult` 还携带 `rawLength`、`planningTimeMs`、环绕成功率、碰撞列表等诊断字段。

### 5.4.4 失败处理

以下情况均返回 `ok:false`，且 `dslScript` 为空、`poseMap` 为空，不产生部分可执行脚本：

- `taskSpec` 不是对象或缺少 `task`；
- 任务类型不在四类之内；
- `avoid_move` 缺 `goalQ` 且未给 `path`；
- 没有 `planJointPath`，或规划无解；
- IK 不收敛、关节超限、位形/边碰撞；
- 抓取规划器返回失败或位姿不完整（`pick_and_place` / `full_pipeline`）；
- DSL 行数超过 500。

这样网关在 `PLANNING` 阶段就能拿到明确原因，不会把半截任务送进执行态。

## 5.5 与网关、机器人模型的集成

### 5.5.1 网关钩子

`robot-model.js` 在创建网关时注册两个钩子：

```js
loaded.gateway = createSmartGateway(loaded, {
  checker: loaded.cspace,
  postProcessor: (pathQ, checker, options) => {
    try { return postProcessPath(pathQ, checker, options); }
    catch (error) { return { ok: false, reason: `路径后处理失败：${error.message}` }; }
  },
  taskDecomposer: (taskSpec, context) => decomposeTaskToDSL(taskSpec, context),
});
```

- `postProcessor` 在 `planJointPath` 内被调用；只有返回 `ok:true` 且 `path.length ≥ 2`，网关才采用平滑路径，并再按 `edgeStepRad` 复验每条边。
- `taskDecomposer` 只在任务没有 `goalQ` 时被调用，避免“点到点任务被误当成高层任务”。返回的 `dslScript / poseMap / goalAngles` 交给默认 `createDSLDriver`，由实验二解释器执行。
- `robot-model.js` 在创建 `cspace` 后读取 `workstation.getObstacleSpecs`；规格非空时调用 `cspace.setObstacles(specs)`，把柱子/工位障碍纳入碰撞检查，环绕与连接路径也随之受约束。

### 5.5.2 网关界面的目标角逻辑

`gateway-panel.js` 的 `readTask()` 改为按任务类型决定是否读目标角：

- 自然语言模式：先 `parseNaturalLanguageTask`；只有 `task === 'avoid_move'` 才从“目标关节角”输入框读取 `goalQ`。环绕/抓取任务忽略该输入，防止页面预填的默认值意外把任务变成点到点。
- JSON 模式：`goalQ` 只对 `avoid_move` 强制；非 `avoid_move` 任务即使 JSON 里带了 `goalQ`，也会在 `readTask()` 末尾删除，避免网关按“有 goalQ”走点到点分支、绕过任务分解器。
- 无论哪种模式，只要最终保留 `goalQ`，仍校验必须是 5 个有限弧度值；`task.algorithm` 继续透传给规划器。

`index.html` 同步修改了提示：

- 标题说明“点到点任务必须填目标角；环绕、抓取可留空”；
- “目标关节角”标签增加“点到点必填”；
- 网关提示改为“支持点到点 / 环绕 / 抓取，由任务分解器生成 DSL”。

### 5.5.3 本章改动文件

- 新增文件：`js/path-smoother.js`、`js/orbit-scanner.js`、`js/task-decomposer.js`、`js/tests/postprocess-orbit.test.mjs`。
- `js/robot-model.js`：引入两个模块，创建网关时注册 `postProcessor` 与 `taskDecomposer`，并在 cspace 创建后按 `workstation.getObstacleSpecs` 注册工位障碍。
- `js/gateway-panel.js`：`readTask()` 按任务类型决定是否读取 `goalQ`，非点到点任务不强制目标角。
- `index.html`：同步网关页签的提示文字与“目标关节角”标签。
- 接口保持：`planResult.path` 仍为关节角数组，`planResult.tree/exploredNodes` 仍由规划器提供；页面可视化层无需改动。

## 5.6 测试与结果

### 5.6.1 测试文件

`js/tests/postprocess-orbit.test.mjs` 使用与现有测试相同的 data-url loader，把 `three` 映射到 `js/vendor/three/build/three.core.js`，因此可以直接在 Node 中导入浏览器模块。测试用合成 5-DOF API 和可配置 `checker`，不依赖真实页面。

7 组测试：

1. **三步后处理**：捷径裁剪、B 样条首尾、时间戳单调、总时长；断言首尾不变、点数减少、`duration > 0`。
2. **后处理重验**：正常 checker 返回 `verified:true`；全阻塞 checker 返回 `ok:false`，不会把碰撞路径当成功。
3. **环绕几何**：36 帧、每帧到目标距离为半径、TCP `+Z` 指向目标；天顶帧四元数有限。
4. **环绕失败诊断**：IK 不收敛、位形碰撞分别产生 `type:'ik'`、`type:'collision'`。
5. **avoid_move / orbit_scan 分解**：DSL 含 `MOVJ`，环绕 `poseMap` 至少 6 个位姿，`goalAngles` 为末位形。
6. **抓取分支**：以 mock 抓取规划器生成三段位姿，验证 DSL 含 `GRIP CLOSE`、`GRIP OPEN`、`WAIT`，并检查放置高度为放置区桌面加半高。
7. **网关真实钩子**：用 `createSmartGateway` 注册 `postProcessor + taskDecomposer`，提交 `avoid_move` 与 `orbit_scan`；断言 avoid 的 `planResult.postProcessed === true`、`smoothedLength > 0`，orbit 的 `dslBundle.dslScript` 含 `MOVJ`，驱动收到两次输入（avoid 为 `null`，orbit 为 DSL）。

### 5.6.2 回归结果

使用 Node v24.21.0：

```bash
node --test --test-isolation=none js/tests/*.test.mjs
```

结果：14 个测试文件、44 个用例全部通过，0 失败；`robot-model.js` 与 `gateway-panel.js` 另用 `node --check` 做过语法检查。

### 5.6.3 页面操作与验收

1. 在 `Animation/` 目录启动静态服务，例如 `python -m http.server 8000`，浏览器打开 `http://127.0.0.1:8000/index.html`。
2. 等待模型加载完成；打开“智能网关”页签，勾选“允许机械臂运动”。
3. **点到点避障**：自然语言输入“避障移动到指定目标位形”，目标角填 `0.45, 0.25, -0.2, 0.15, 0.35`，选 RRT* 提交；应看到 `IDLE → PLANNING → EXECUTING → DONE`，路径点比原始规划更少且平滑。
4. **环绕拍摄**：输入“环绕拍摄”之类的自然语言任务，目标角留空；应生成环绕 DSL 并执行，日志中可见 `MOVJ` 序列；若 IK 失败，状态为 `ERROR` 并显示具体帧号和原因。
5. **抓取/全流程**：输入抓取或全流程任务（不填目标角）；确认 `GRIP CLOSE`、`WAIT`、`GRIP OPEN` 出现在 DSL 中，且放置高度为放置区桌面 + 半高。

## 5.7 本章小结

本章把“规划器输出的关节路点”变成“可执行、可验证、可解释的动作”：

- 用贪心捷径 + 夹持 B 样条 + 五次时间参数化，把折线路径变短、变平滑，并在 1° 弧长上强制重验，失败时逐级回退。
- 用球坐标 + Look-At + 逐帧 IK/限位/碰撞，实现 TCP 始终指向目标的 360° 环绕；对 5-DOF 的滚转欠约束和天顶万向节锁做了显式处理。
- 用结构化任务分解把 `avoid_move / orbit_scan / pick_and_place / full_pipeline` 映射为实验二 DSL，抓取规划器通过统一接口提供，任务分解与具体抓取实现解耦。
- 网关侧完成钩子注册与目标角逻辑放宽，使环绕/抓取任务可以真正进入分解器；页面可视化接口保持不变。

本章代码、网关集成与 Node 回归测试均已完成；页面操作说明见 5.6.3。
