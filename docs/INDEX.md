# 文档索引（2026-12-28）

[多人搜索与人形干扰验证](VERIFICATION_20261228_MULTI.md)完成四次 SITL 飞行。三人场景从记录 2 人到记录 3 人，两次空区无误报。另用本地检测框验证了静态假人分批出现时的轨迹关联。

[人员记录时限与时间戳验证](VERIFICATION_20261228_LATENCY.md)修复了目标年龄误报为零的问题。主动接近默认 2 秒。仅开启 `static_mannequin` 的被动记录使用 2.5 秒，已完成 17 轮日志回放和本机 ROS 回环。

[下缘人体候选复飞与新布局盲测](VERIFICATION_20261228_EDGE.md)中，A1 复飞恢复检出。四次独立 SITL 盲测中两次有模型均检出，两次空区均无误报。实验开关 `ALLOW_BOTTOM_PEOPLE=true` 默认关闭。

[换布局盲测与心跳中断验证](VERIFICATION_20261226_BLIND.md)中，两个有目标场景确认 1 个，两个空区均无误报。独立 SITL 悬停试验中，末次心跳后 14.201 秒接地、16.471 秒上锁。

[遮挡与空区对照](VERIFICATION_20261226_OCCLUSION.md)中，原航线两次确认 1 次，增加首航点朝区域中心观察 3 秒后，两次均确认模型。仅限同一布局的 SITL 小样本。

[ROS 多目标记录与区域搜索仿真](VERIFICATION_20261213_SAR_ROS.md)完成四组静态回放、混合场景飞行和锥桶回归。区内记录 1 个模型，搜索期间新增 0 个。

[2026-12-13 UE4 人体模型静态评估与深度对齐](VERIFICATION_20261213_SAR_MANNEQUIN.md) 包含四张地图、备份校验、两种定位方法及复现步骤。

> 本页只做导航和状态标注。历史文档保留原文，不删除；当前结论优先看这里
> 和 [README](../README.md)。
>
> 本地中期材料：`midterm_review_2026/`（文本 + 填写版 docx + PDF；含姓名/学号，
> **未提交 git**，勿直接推公开仓库）。

## 当前状态（权威入口）

[2026-12-13 搜索区内目标评估](VERIFICATION_20261213_SAR_EVALUATION.md) 记录 12 轮回放、离线定位比对方法和静态服务检查。

| 文档 | 作用 |
|---|---|
| [README](../README.md) | 当前状态、快速开始、架构、安全边界 |
| [HANDOFF.md](../HANDOFF.md) | 给后续 Agent 的详细交接（环境/命令/坑/路线） |
| [VLM_NAV.md](VLM_NAV.md) | VLM 搜索导航架构、已验证条件、限制 |
| [PLAN_P0_PERCEPTION.md](PLAN_P0_PERCEPTION.md) | 2026-12-04 P0：检测链路 ROS 化、合理性门、起飞前状态门 |
| [VERIFICATION_20261205.md](VERIFICATION_20261205.md) | 2026-12-05 P0 实飞验证：cone/orange fresh acquire、故障注入、z 漂移 |
| [PLAN_P0_REACQUIRE.md](PLAN_P0_REACQUIRE.md) | 2026-12-06 真实丢失→重捕获计划 |
| [VERIFICATION_20261206_REACQUIRE.md](VERIFICATION_20261206_REACQUIRE.md) | 2026-12-06 重捕获 2/2 证据 |
| [PLAN_P0_MULTITARGET.md](PLAN_P0_MULTITARGET.md) | 2026-12-06 多目标/提示词选择计划 |
| [VERIFICATION_20261206_MULTITARGET.md](VERIFICATION_20261206_MULTITARGET.md) | 2026-12-06 多目标 2/2 证据 |
| [PLAN_P0_ASTAR_OFFBOARD.md](PLAN_P0_ASTAR_OFFBOARD.md) | 2026-12-06 短程 A* offboard 计划 |
| [VERIFICATION_20261206_ASTAR.md](VERIFICATION_20261206_ASTAR.md) | 2026-12-06 短程 A* offboard 证据 |
| [PLAN_P2_ASTAR_RANGE.md](PLAN_P2_ASTAR_RANGE.md) | 2026-12-06 A* 5 m/8 m 扩展计划 |
| [VERIFICATION_20261206_ASTAR_RANGE.md](VERIFICATION_20261206_ASTAR_RANGE.md) | 2026-12-06 A* 5 m/8 m 证据 |
| [PLAN_P3_SAR_BASELINE.md](PLAN_P3_SAR_BASELINE.md) | 2026-12-06 SAR 代理目标基线计划 |
| [VERIFICATION_20261206_SAR.md](VERIFICATION_20261206_SAR.md) | 2026-12-06 SAR cone/orange 3/3 证据 |
| [PLAN_P3_SAR_AREA.md](PLAN_P3_SAR_AREA.md) | 2026-12-06 SAR 6×6/8×8 区域扩展计划 |
| [VERIFICATION_20261206_SAR_AREA.md](VERIFICATION_20261206_SAR_AREA.md) | 2026-12-06 SAR 6×6/8×8 3/3 证据 |
| [RESULTS.md](RESULTS.md) | 能力矩阵、真机证据、测试数；A* Path 节点 |
| [DEMO.md](DEMO.md) | 当前推荐 demo/入口 + 历史步骤 |
| [OPEN_QUESTIONS.md](OPEN_QUESTIONS.md) | 未决/已拍板/已关闭 |
| [GROUNDING_BASELINE.md](GROUNDING_BASELINE.md) | LightNav/Qwen grounding 基线 + 后续真机 |
| [BBox_DINO.md](BBox_DINO.md) | Grounding DINO bbox/edge-aware |
| [VISUAL_TARGET.md](VISUAL_TARGET.md) | 通用 VLM 视觉目标 + standoff + NL 目标槽 |
| [SEMANTIC_INTENT.md](SEMANTIC_INTENT.md) | SemanticIntent → TaskSpec 契约 |
| [ACTION.md](ACTION.md) | ExecuteTask Action 接口 |
| [FINDINGS.md](FINDINGS.md) | Finding 1.0 / revisit |
| [COVERAGE.md](COVERAGE.md) | 下视覆盖热力图与指标 |
| [REPLAY_PLAN.md](REPLAY_PLAN.md) | C real 级 Replay 计划（未实现） |

## 当前最优先风险

- **真实 VLM 目标丢失后重捕获**：检测链路已 ROS 原生，Qwen 语义复核 +
  颜色掩码深度 + 原子 image/depth + RELIABLE QoS + TTL 4 已实现；
  **新链路 cone 3/3、orange 3/3（同场景/同点位，6/6）**；
  真实“丢失→重捕获→继续接近”**2/2**（停检测器 12 s，扫描中重启）。
  多目标 prompt + best label **2/2**（orange/cone 各一轮 360° 扫描）。
  短程 A* offboard：正常 **1/1**（2.55 m，`astar_done` 0.28 m）+
  碰撞注入 **1/1**（task abort + 桥闭锁 + land）。
  A* 中距离：**5 m 1/1（0.33 m）+ 8 m 1/1（0.26 m）**，现有场景无改。
  SAR 代理目标基线：**cone 3/3 + orange 3/3**，搜索 6/6、覆盖 64/64（100%）。
  SAR 区域扩展：**6×6 cone 3/3（144/144）+ 8×8 cone 3/3（256/256）**。
  下一步人员检测、移动目标、多目标搜索、多房间 A*。
- `local_map` 高度层/净空仍有不可靠性。
- A* 仅到 8 m SITL；SAR 已测 4×4、6×6 和 8×8 m 区域，仅验证静态代理目标。
- 旧场景 search/SAR 数字不能沿用；场景已重置。

## 当前已验证（摘要）

- **初始不可见搜索→发现→acquire→land**：orange 3/3（0.38–0.41 m）、cone 3/3（0.27–0.43 m）。
- **静态目标 open-loop**：orange 1.89 m；cone standoff6 停在距真实目标约4.13 m，无碰撞。
- **目标生命周期**：跳变拒绝/持续确认、丢失遥测、hold/yaw/±90°扫描、连续丢失失败返航。
- **安全**：净空门、反盲侧移、Ground 轻接触过滤、A* 桥双授权默认关闭。
- **A***：真实远墙 Path 34.39 m（规划层）；2026-12-06 2.55/5/8 m
  实际 velocity offboard（短程正常 + 碰撞注入 + 中距离）。
- **检测链路（2026-12-04，地面）**：`victim_detector(dino)` 订阅相机/深度/PX4，
  墙面大框与贴边目标被拒；合成目标接受，`best_meta.age_s=0`；停发后不重发。
- **起飞前状态门**：位置量级/EKF 误差门已加，实测拦截 PX4 z 漂移（-77.7/-94.8）。
- **2026-12-05 实飞**：cone fresh acquire 1/1（Qwen 通过）；orange 旧链路 1/1；
  故障注入 8 s 报 `acquire_target_lost`；扫描失败后
  `search_failed_return(reacquire_timeout)`；无碰撞。
- **P0.1/P0.2**：Qwen 语义复核、颜色掩码深度、原子 image/depth +
  相机同 stamp 位姿 + RELIABLE QoS + TTL 4；cone 3/3、orange 3/3 稳定回归。
- **P0.3 重捕获**：丢失时保存最后丢失点 + 10 m 重捕获门，扫描重复
  base/+90/-90；真实 2/2 重捕获并完成第二次 acquire。
- **P0.4 多目标 prompt**：双 prompt 独立 DINO、track 按 label 隔离、
  Qwen 按 label 复核、`/perception/best` 按 BEST_LABEL 过滤；360° 扫描
  两目标都确认，best 2/2 只发选定 label。
- **P2 短程 A* offboard**：`astar` step + mission enable + 仲裁器 astar 源；
  正常 1/1（2.55 m / `astar_done` 0.28 m），碰撞注入 1/1
  （task abort + 桥闭锁 + land）；心跳 2 s 门；桥默认关闭。
- **P2.1 A* 中距离**：现有场景 5 m / 8 m 各 1/1，距目标 0.33/0.26 m；
  路径高度带无障碍，验证距离/跟随/安全门，不是强绕障。
- **P3 SAR 代理目标基线**：4×4 m 搜索 + 360° scan，cone 3/3 + orange 3/3；
  下视覆盖 64/64（100%），真实 finding + revisit，无 abort/碰撞。
- **P3.1 SAR 区域扩展**：6×6 m cone 3/3（144/144 覆盖）、
  8×8 m cone 3/3（256/256 覆盖）；无 abort/碰撞。
- **测试**：385 passed / 2 skipped（全仓）。

## 历史/背景文档（保留，不作为当前结论）

| 文档 | 说明 |
|---|---|
| [REFERENCES.md](REFERENCES.md) | 参考项目/论文；文中旧测试数（196）是历史快照 |
| [HISTORY_README_PLAN_20261024.md](HISTORY_README_PLAN_20261024.md) | 2026-10-24 README 规划原文保留 |
| [HISTORY_README_CURRENT_20261018.md](HISTORY_README_CURRENT_20261018.md) | 旧 README 4.4/4.5/22 原文保留 |
| [roadmap.md](roadmap.md) | 早期路线图；当前优先级见 README 0 |
| [next-session-handoff.md](next-session-handoff.md) | 早期交接记录 |
| [migration-2026-09-14.md](migration-2026-09-14.md) | 旧迁移记录 |
| [reference-see-point-fly.md](reference-see-point-fly.md) | 早期“看到-指向-飞”参考 |
| [safety_casebook.md](safety_casebook.md) | 安全案例，仍可参考 |
| [agent_comm/](agent_comm/) | 与服务器的往来信件；按日期归档 |

## 更新规则

1. 真机/单测结论先写 RESULTS，再更新 README 0 与 INDEX；
2. 历史结论不删除，标注“历史”或日期；
3. 未验证/失败路径必须保留，并写清边界；
4. 测试数、提交号、报告路径三者同步。
