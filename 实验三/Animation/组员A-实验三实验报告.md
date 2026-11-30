# 第 3 章 智能网关交互界面与三维规划可视化（组员 A）

## 3.1 本章任务与边界

本章完成智能网关的用户控制台及 Three.js 规划视图。控制台负责接收自然语言或 JSON 点到点任务、选择 A* / RRT / RRT*、订阅网关状态并显示进度与结果。视图负责显示 RRT/RRT* 树边、A* 已扩展节点、规划出的 TCP 轨迹、真实碰撞查询返回的命中位置，以及已有障碍规格的安全膨胀边界。网关状态机、C-space 碰撞计算和规划算法由已有底座提供，本章通过公开接口调用。

## 3.2 程序接口

`bindGatewayPanel(api, visualizer)` 绑定页面、`api.gateway` 和可视化控制器，调用 `gateway.subscribe(listener)` 接收 `{status, progress, message, planResult, reason}` 事件，调用 `gateway.submitTask(taskSpec, options)` 提交任务。`progress` 的口径是 0～100。`gateway.reset()` 仅在非运行态复位。

`createPlannerVisualizer(scene, api)` 返回 `renderTree(tree, options)`、`renderPath(pathQ, options)`、`highlightCollision(point3D)`、`clear()`；还提供 `renderInflation(obstacles, margin)`、`setVisible(name, flag)` 和 `dispose()`。RRT/RRT* 的 `tree` 是 `{q, parent}` 节点数组，A* 的 `exploredNodes` 是关节位形数组。`pathQ` 是按 J1～J5 排列的弧度数组。碰撞标记仅接受碰撞查询给出的三维 `hitPoint`。

## 3.3 交互与状态显示

在“智能网关”页签输入任务和目标关节角，选择算法，再提交。自然语言先经 `api.parseNaturalLanguageTask` 解析；JSON 直接校验 `task` 和 `goalQ`。当前开工包未注册任务分解器，只有带五关节 `goalQ` 的点到点任务可直接运行，因此界面明确提示该限制，并在缺少目标角时阻止提交。运动还须先在示教器中使能。

网关事件驱动 `IDLE / PLANNING / EXECUTING / DONE / ERROR` 状态灯、文本、0～100 进度条和时间日志。进入 `EXECUTING` 的事件含 `planResult`，界面此时绘制规划结果。成功完成后显示到位信息；失败显示网关给出的原因。状态显示采用事件推送，避免把 UI 定时器误当成真实规划进度。

## 3.4 三维显示方法

规划器输出属于五维关节空间，不能直接作为三维坐标。对每个关节位形 `q=(q1,…,q5)`，暂时把角度应用到模型的真实关节节点，更新场景树世界矩阵，读取 TCP 世界位置 `p(q)`，最后恢复原有五个关节角与世界矩阵。这样得到的点列与当前模型、TCP 节点一致，不会把规划预览当成真实机械臂运动。

RRT/RRT* 根据每个节点的 `parent` 索引连接 `p(q_parent)` 与 `p(q_child)`，绘成蓝色搜索树；A* 的 `exploredNodes` 绘成紫色点。最终路径依次连接 `p(q0),p(q1),…` 绘成绿色轨迹及终点。碰撞查询若返回 `hitPoint`，则在该点绘制红色高亮球。安全膨胀边界按 `cspace.getObstacles()` 中已有的 box/cylinder/sphere 规格绘制半透明网格；当前开工包初始障碍列表为空，因此这个开关初始不会出现障碍外框。

每次重新提交先清理旧图形，清理时释放 Three.js 几何体与材质。四种图层可单独显隐，清除按钮移除所有标记。长度沿用模型资产单位，不标注为米。

## 3.5 操作与交付核对

用 VS Code Live Server 打开 `Animation/index.html`，等待模型加载，切换“智能网关”，勾选左侧“允许机械臂运动”。填写“避障移动到指定目标位形”，目标角填 `0.45, 0.25, -0.2, 0.15, 0.35`，选择 RRT* 并提交。可观察状态灯由 `IDLE` 经 `PLANNING`、`EXECUTING` 到 `DONE`，上方出现搜索树与 TCP 轨迹。也可切换 A* / RRT 并提交其他在关节限位内的目标。未使能或执行中急停时，应看到 `ERROR` 和实际失败原因。

本章代码文件：`js/gateway-panel.js`、`js/planner-visualizer.js`、`index.html`、`css/style.css`。Node 回归测试 13 组通过。浏览器联调用上述目标角完成一次 RRT* 任务，实际观测到 `IDLE → PLANNING → EXECUTING → DONE`，结果为 3 个关节位形，进度到 100%；验收画面见同级 `验收截图_DONE.png`。当前网关失败事件只给 `reason`，未给失败规划的 `tree/exploredNodes`，因此失败时显示原因；不凭空绘制“失败路径”。如需失败树截图，须由网关底座在失败事件中提供规划结果。
