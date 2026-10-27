# R3.4 实验实施计划（2×2 视场 + 单探针 Hs 扫描）

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 2×2 m / 4 点视场、单探针（r=1.5 铺满）下完成 5 格 Hs 扫描（4/3/2/1/0.5 m），产出"单点水位计模式"各口径精度 vs 海况曲线与结题报告。

**Architecture:** 派生 R3.3 编排脚本（参数+文案+新增 cell_hs 逐格映射）→ nohup 全自动运行 → 派生后处理四脚本（dose 轴换 manifest hs 列）→ 结题报告。

**Tech Stack:** ROS Noetic / Python 3.8 / bash 编排 / matplotlib Agg。

**Spec:** `src/docs/superpowers/specs/2026-10-22-round34-hssweep-probe1-design.md`

## Global Constraints

- 无 git 仓库：无 commit 步骤，验证命令通过即完成；
- 运行期绝不 pkill；nohup 脱离会话；
- 参数：`S_SIZE=2`、`GEN_XOFF=-1.0`、`N_PTS=4`、`PROBE_R=1.5`、`PROBE_NX=NY=1`、`holes_x=±1.0`、`PREFIX_BASE=r34_`、`CELLS="h40 h30 h20 h10 h05"`、`SNAP_CELLS="hs05 hs20"`、`CONVERGE=300`、`MEASURE=300`、`TAIL=40`、阈值=1、`probe_grid_period=10`；
- 结构变化：`COND_HS` 逐格化——新增 `cell_hs()` 映射（h40→4.0 … h05→0.5），主循环 CUR_PREFIX 赋值后插入 `COND_HS="$(cell_hs "$cell")"`；原全局 `COND_HS="4.0"` 行删除（替换为函数定义）；
- 派生检查清单：PREFIX_BASE、holes 生成范围、awk 续行扫描、bash -n、DRYRUN、90 s echo 链。

## Review Focus

1. **cell_hs 逐格映射**：manifest hs 列必须为 4.0/3.0/2.0/1.0/0.5（每格启动时写一行，可即时核对）；
2. **单探针几何**：launch 参数 `probe_grid_nx:=1 probe_grid_ny:=1 zc_probe_radii:=1.5`、`gen_length_x:=2 width_y:=2 n_points:=4 x_offset:=-1.0`；
3. **无空洞**：新格 cell_args 为空 → gen 无空洞参数（等同 m0 行为）；
4. **echo 链**：断行类事故防火；
5. **dose 轴**：指标表剂量列 = manifest hs 列（4/3/2/1/0.5），不是 nominal_left（恒 16，无意义）。

---

### Task 1: 派生编排脚本 `run_round3_4_hssweep.sh`

**Files:**
- Create: `scripts/run_round3_4_hssweep.sh`（复制 R3.3 脚本 + python 精确替换，每处断言恰一次命中）

- [ ] **Step 1: 复制 + 替换**（替换对：header 标题/差异块、CELLS、SNAP_CELLS、PROBE_R=1.5、PROBE_NX/NY=1、S_SIZE=2、GEN_XOFF/N_PTS 注释、PREFIX_BASE r34_、holes ±1.0、口径行文案、`COND_HS="4.0"`→`cell_hs()` 函数、循环内插 `COND_HS="$(cell_hs "$cell")"`）
- [ ] **Step 2: awk 续行扫描 + bash -n**
- [ ] **Step 3: DRYRUN** —— Expected: 恰 5 行 `[dryrun] h40/h30/h20/h10/h05 ::`（参数串全空 = 无空洞）
- [ ] **Step 4: cell_hs 单测** —— `bash -c 'source scripts/run_round3_4_hssweep.sh 2>/dev/null; for c in h40 h30 h20 h10 h05; do echo "$c=$(cell_hs $c)"; done'` Expected: 4.0/3.0/2.0/1.0/0.5（若 source 有副作用则改用 grep 校验函数体）

### Task 2: 启动全量 + 核验

- [ ] **Step 1: 无残留确认 + nohup 启动**（`> /tmp/r34_full.log 2>&1 &`）
- [ ] **Step 2: 90 s echo 链核验**（前缀 r34_*、四条 echo 齐、header 显示 Hs=逐格 4/3/2/1/0.5、单探针布局）
- [ ] **Step 3: manifest hs 列即时核对**（首行 hs=4.0；此后每格启动核对 3.0/2.0/1.0/0.5）
- [ ] **Step 4: 两段式监控**（25 min：≥1 格；最终 ~+65 min：5/5 + "全部 5 格完成" + FULL_EXIT 0）

### Task 3: 质量核验

- [ ] series.csv ~670 行 ×5；zc_probe 样本数记录；无死格；used=1/1 属预期（单探针）

### Task 4: 派生并运行后处理四脚本

- [ ] 复制 R3.3 四脚本 → `postprocess_round3_4{,_spec,_fourhs,_figs}.py`；通用替换（round33→round34_hssweep_probe1 目录、r33_→r34_、fig_r33→fig_r34）+ 专项改造：
  - main：`dose = float(m["hs"])`、`dose_src="manifest_hs"`、x 轴"真值 Hs (m)"、arm_of→恒 "HS"；
  - spec/fourhs/figs：CELLS→5 格新名；fourhs x 轴改 hs 值；figs 三臂循环改单组 Hs 折线、展示格改 h40/h10/h05；
- [ ] 依次运行，核对 `r34_dose_metrics.csv` 剂量列 = 4/3/2/1/0.5
- [ ] probe_dir 标注 N/A（主表 3b 留列写"单探针无基线，不适用"）

### Task 5: 结题报告

- [ ] `src/docs/report/20261022_round34_hssweep_probe1/第3.4轮实验结题报告.md`：主表（Hs 四口径 + 周期三口径 + grad_dir；probe_dir N/A）、误差 vs Hs 曲线（绝对/相对并列）、四轮合并表（时域稳定性机制 + 单点模式外推）、全部 fig_r34_* 嵌入、图文 1:1 校验

### Task 6: 记忆更新

- [ ] `/memories/repo/r34-hssweep-conclusions.md` + session 状态闭环
