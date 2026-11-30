# 机械臂仿真实验（二）——运动解算、虚拟指令与坐标系校正

> **独立工程说明**：本工程为《图形与动画》课程实验二的独立开发工程，由 作业与实验/实验一/Animation/ 完整克隆建立，基线已通过全部运动学与碰撞自检单元测试（100% PASS）。
> **多人协作看板**：查看当前阶段的 5 人分工、依赖 DAG 与函数契约，请在浏览器中打开同目录下的 [实验二五人分工可视化看板.html](实验二五人分工可视化看板.html)。

## 实验二核心增量目标（模块化分工架构）

1. **逆运动学解算与系统总成（Leader 模块）**：新增 `js/ik-solver.js`，实现解析多分支与自适应阻尼最小二乘法（DLS），处理多解与奇异点抑制，在 `js/robot-model.js` 完成系统总成。
2. **示教器多坐标系点动交互（Member A 模块）**：升级 `js/joint-controls.js`，增加四种点动模式（Joint / Base / Tool / User）与实时笛卡尔 HUD，实时调用 IK 实现微调。
3. **TCP 四点法标定与工位夹爪（Member B 模块）**：扩展 `js/Calibration.js` 实现尖端拟合最小二乘球心算法；在 `js/Workstation.js` 实现夹爪非瞬移抓取与释放。
4. **MOVL 直线插补与工业 DSL 执行机（Member C 模块）**：新增 `js/movl-planner.js` 与 `js/dsl-interpreter.js`，实现笛卡尔空间直线插补（SLERP）与工业操作语言执行状态机。
5. **轨迹对比与碰撞分析（Member D 模块）**：基于 `js/analysis/TrajectoryCharts.js` 与 `js/analysis/WorkspaceCloud.js` 进行轨迹曲线与可达区域采样分析。

---

用 VS Code 打开此文件夹，启动 Live Server，访问 `index.html`。JavaScript 在 `js/`，模型与图像在 `images/`，样式在 `css/`。three.js 固定为本地 0.186.1。

## 示教器

左侧始终显示示教器。右上方标签切换“机械臂操作 / TCP 标定 / 用户坐标系 / 标定记录 / 模型资料”。默认只打开机械臂操作；选中标定任务后，步骤面板出现在场景下方，左侧仍可点动。原始矩阵、节点树和规格文件收在资料或折叠详情中，无需修改这些数据来操作机器人。

勾选“关节使能”后操作。按住 ± 点动按钮连续转动，松开即停；切换“单次增量”后按一次移动选定步长。滑块和数值输入设置目标角，按速度连续到位。100% 速度为 30°/s，倍率范围 10%–100%。急停冻结全部运动，解除后需重新使能；离开窗口、隐藏页面或切换模型也会停止并失能。

当前五关节限位：J1 ±120°、J2 ±120°、J3 ±90°、J4 ±120°、J5 ±180°。所有运动经过相同的限位、速度、使能路径。世界、基座和用户坐标不是同一个参考系，页面分开显示。位置暂用资产单位，不能直接标成米。

## 示教编程与连续执行

打开“示教编程”。用左侧示教器调整并停稳，点“记录当前位姿”，至少记录4个不同位姿；点“按记录顺序生成程序”得到 `MOVJ P1` 等指令，可在文本框调整行的顺序。使能后点击“执行程序”，各关节按共同进度同步插值到位，再执行下一条 MOVJ。停止、急停、失能或切换任务都会中断程序，需手动重新执行。

“载入 360° TCP 环绕扫描”生成 P1～P25 共 25 个位姿：TCP 在世界 XZ 水平面绕目标中心、半径 0.6 资产单位运动，J1～J4 由位置逆运动学求解，J5 从 −180° 同步转到 +180°。黄色圆线和红色圆点显示目标路径及圆心。先到 P1，再顺序执行到 P25；MOVJ 关节插值使实际路径近似圆，段间会停顿。运行时自动记录 TCP 轨迹，完成后可在“轨迹分析”导出 CSV。模型没有相机成像，逆解没有姿态朝向约束。更改 TCP 标定后须重新载入预设；碰撞保护仍会中断程序。

程序只支持每行 `MOVJ P编号`。运行前检查至少4个不同位姿及关节限位。位姿记录包含关节角，手动采集时同时保存当前 TCP 世界矩阵。记录、撤销、清空、生成、载入和导入时会尝试保存到当前浏览器本地；手动编辑指令文本后请导出 JSON 保存，避免未保存的更改丢失。计算测试：`node js/tests/program.test.mjs`。

## 四点法 TCP 标定与夹爪接口（已集成）

在“TCP 标定”中，让同一工具尖端以至少 4 种充分分散的姿态接触同一个固定点，停稳后点击“采集当前法兰位姿”。点击“拟合球心与 TCP 偏移”后使用带列主元 QR 求解球心最小二乘问题，并计算接触一致性误差（`fitSphereCenter`、`fitTCPFromPoses`）。仅在最大接触误差不超过设定容差时允许应用。四点法只辨识平移，工具 RPY 由已知安装方向给定。

在“工位场景”中先将 TCP 对准物块顶面中心并停止运动，再执行 `CLOSE`。距离不超过 `blockSize * 0.2` 时挂载到法兰；远处闭合为空夹，不瞬移工件。`OPEN` 将工件挂回场景并保留释放时的世界位姿；`resetWorkpiece()` 将工件复位至桌面初始点。`window.robotSimulation.grip('CLOSE' | 'OPEN')` 已与 DSL `GRIP` 指令完成对接。

## 多坐标系点动、MOVL 与工业 DSL（已集成）

- **多坐标系点动（`js/joint-controls.js`）**：支持 `Joint`、`Base`、`Tool`、`User` 四种模式，实时显示当前坐标系下 TCP 的 X/Y/Z 与 R/P/Y，并通过 `api.solveIK(targetPos, null, currentJoints, { method: 'auto' })` 驱动笛卡尔微调。
- **MOVL 与 DSL（`js/movl-planner.js`、`js/dsl-interpreter.js`、`js/program-panel.js`）**：支持位置线性插值 + 四元数 SLERP 直线规划与逐点逆解热启动预检；支持 `MOVJ`、`MOVL`、`GRIP`、`WAIT`、`SET SPEED`、`LOOP ... END` 状态机执行（`IDLE / RUNNING / PAUSED / E-STOP / DONE`）。

## 验证命令

运行全部 Node 单元测试（11 组）：

```powershell
Get-ChildItem js/tests/*.test.mjs | ForEach-Object { node $_.FullName }
```

运行浏览器端到端回归测试（需本地 Playwright 环境）：

```powershell
node js/tests/browser-check.cjs
node js/tests/group-b-browser.cjs
```

## 用户坐标系三点法

先应用 TCP，再点动到 O、X、XY 三个标记点并采集，或输入独立测量的世界坐标：O 为原点，O→X 为 +X，第三点确定 XY 平面及 +Y 一侧。程序以施密特正交化建立正交右手坐标系，拒绝重合和共线点。改变 TCP 后原用户系失效，必须重新采集/建立。

检查三点在用户系中的轴向约束、旋转矩阵行列式和正交误差。再输入一个独立世界点验证“世界→用户→世界”的往返误差。往返误差检查变换计算一致性，不能单独证明实测标定精度；现场精度还需对比已知标记点的测量值。

## 数据与验证

已知工具参数、三点采样、关节角、时间戳、工具来源、坐标矩阵和验证记录保存在当前浏览器本地，可导出/导入 JSON。刷新/导入恢复记录后需要重新求解应用，运动始终默认失能。浏览器配置和访问端口改变会形成不同的本地存储空间，重要数据应导出。

`window.robotSimulation.tcp` 指向当前数学工具节点，`assetTcp` 保留资产原始参考点。`setJoint(name, radians)` 也受使能、急停和速度约束；`motion.stop()` 停止运动；`calibration.record` 读取完整标定记录。

运行计算测试：`node js/tests/calibration.test.mjs`。浏览器回归测试为 `js/tests/browser-check.cjs`，可传入 Playwright 包路径；其临时 HTTP 服务仅用于自动测试，不改变 Live Server 开发流程。

算法参考：[Doosan 三点坐标系定义](https://doosanrobotics.github.io/doosan-robotics-api-manual/GL013303/mode/manual/coordinate_teaching/calc_coord.html)。

## 轨迹分析、MOVJ/MOVL 对比、夹爪碰撞与可达区域

“轨迹分析”和“可达区域”两个页签及运动层提供如下分析与安全保护功能：

- **轨迹分析与 MOVJ vs MOVL 对比**：扫描程序执行时自动记录；其他程序可先点“开始记录”。模块逐帧读取 `tcp` 节点世界坐标与关节角，按 `MOVJ` / `MOVL` / `IDLE` 标签切分连续运动段，绘制 XZ 俯视轨迹、位置曲线 p(t)、线速度曲线 v(t) 以及 **MOVJ vs MOVL 三联对比视图**（直线度垂距偏差、各轴正负角速度、奇异区 DLS 阻尼 $\lambda$ 曲线与汇总表），并支持导出原始轨迹 CSV 与 `MOVJ_MOVL对比.csv`。
- **末端夹爪三角面片碰撞检测（`js/pendant-motion.js`）**：在全连杆防触地、肩部立柱自干涉与工作台避障基础上，新增 `checkGripperCollision()`，对夹爪掌部、左右指及已挂载工件与障碍物进行三角面片级穿透与安全间距检测，命中时自动回退本帧位移并透传具体碰撞原因。
- **可达区域**：按真实关节限位随机采样（支持 1,000～50,000 点限幅，默认 20,000 点），经场景树正运动学生成 `THREE.Points` 点云，以机器人 `link_base` 为径向中心统计水平半径、高度范围、空腔占比与最大空洞，并评估工件原点 `mark-O` 的可达状态。

实现：`js/analysis/TrajectoryCharts.js`、`js/analysis/WorkspaceCloud.js`、`js/analysis/analysis-panel.js`、`js/pendant-motion.js`。
数据口径：长度单位沿用**资产单位**（未换算为米）；点云随机种子固定 `20261026`，结果可复现。





