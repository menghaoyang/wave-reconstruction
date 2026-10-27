# R3.6 实施计划（lse_spectrum 一体化）

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 实现 `lse_spectrum`（方向 + Hm0 + Tp + Tm01 一体化，解析归一、1 Hz 块平均、<50 ms），离线 8 项验证全过后在 5-Hs 矩阵上复跑。

**Architecture:** 新纯 numpy 模块（无 ROS）→ 节点侧缓冲/降采样/节流/双话题发布 + 4σ 交叉校验 → 派生 R3.6 编排（+2 路记录器）→ 派生后处理并新增一体化图。

**Tech Stack:** Python 3.8 / numpy 1.17.4 / ROS Noetic / matplotlib Agg。

**Spec:** `src/docs/superpowers/specs/2026-10-23-round36-lse-spectrum-design.md`

## Global Constraints

- 无 git：无 commit 步骤，验证通过即完成；
- 纯 numpy、模块不 import rospy；
- **无经验系数进入估计链路**（解析归一 $1/U$；k 仅诊断）；
- 运行期绝不 pkill 实验进程；所有 R3.4/R3.5 门槛配置保持不变；
- 派生替换串先 grep 取证；awk 列值用 `$+0>0`；运行期不改编排脚本；
- 1 Hz 降采样 = **1 s 块平均**（非抽稀）。

## Review Focus

1. **解析归一无偏**：5 档 Hs 的 Hm0 误差 ≤3%，且**不依赖任何标定常数**；
2. **Tp 脱离病态**：≤1 bin（@120 s 窗 1 bin=1/120 Hz）；与 probe FFT 的乱跳形成对照；
3. **提速断言**：单次 <50 ms（分离式展开 + Gram 预计算生效）；
4. **θ 不退化**：1 Hz 块平均后 |Δθ| ≤0.2°；
5. **k 自洽**：合成数据 k ∈ [0.95,1.05]，真实运行 |k−1| ≤0.10。

---

### Task 1: 纯函数模块

**Files:**
- Create: `src/wave_reconstruction_method_lse_spec.py`
- Test: 模块内置 `__main__` 自测（8 项）

**Interfaces:**
- Produces: `estimate_lse_spectrum(samples, window_sec=120.0, decim_hz=1.0, fmin=0.03, fmax=0.50, taper="hann", scan_step_deg=3.0, golden_tol_deg=0.1, rss_invalid=0.9)` → `dict(dir_deg, sigma_deg, hm0_m, tp_s, tp_s_interp, tm01_s, rss_norm, n_samples, span_sec, valid)`
- 辅助：`_blocks_mean(samples, decim_hz)`、`_gram_terms(t, u, cw, sw, z, omegas, ks, w)`、`_solve(theta, ...)`

- [ ] **Step 1: 写自测（先失败）**：8 项断言（Hm0 5 档、Tp、Tm01、θ、耗时、噪声、k、taper 消融）
- [ ] **Step 2: 实现块平均**（1 s 块均值 x/y/z，时间取块中心；样本数 480）
- [ ] **Step 3: 实现正交网格 + Hann WLS + Gram 预计算 + 正规方程求解**
- [ ] **Step 4: 实现 θ 三段搜索（复用 dir_lse 逻辑）+ 谱矩输出 + 跨窗 σ**
- [ ] **Step 5: 跑自测**，全部通过；记录 Hm0 偏差、Tp 误差、耗时、k

### Task 2: 节点集成

**Files:**
- Modify: `src/wave_reconstruction.py`

- [ ] **Step 1: 参数 + 双话题**（`/wave/lse_spectrum`、`/wave/lse_spec_calib`）
- [ ] **Step 2: 复用 dir_lse 的原始样本缓冲**（已是 10 Hz 全样本，无需新增缓冲）
- [ ] **Step 3: 节流调用 + 发布**；同时取最近 `hs_4sigma_ts_m` 计算 k 并发布 + 滑动中位数 + 告警
- [ ] **Step 4: py_compile + 冒烟**（`rostopic hz` ~0.2 Hz；`lse_spectrum` 值合理：θ≈真值、Hm0 与 4σ 相差 <10%）

### Task 3: 派生 R3.6 编排

**Files:**
- Create: `scripts/run_round3_6_lse_spec.sh`（复制 R3.5）

- [ ] **Step 1: 派生**（标题 3.5→3.6、`r35_`→`r36_`、记录器 +2 路）
- [ ] **Step 2: 四道防线**（awk 续行 / `bash -n` / `DRYRUN` 5 格 / `grep -c r35_` = 0）
- [ ] **Step 3: 启动 + 90 s echo 链核验** + `rostopic echo -n1 /wave/lse_spectrum` 出值

### Task 4: 运行与监控（~1 h，两段式）

### Task 5: 后处理派生 + 一体化分析

**Files:**
- Create: `postprocess_round3_6{,_spec,_fourhs,_figs}.py`（由 R3.5 派生）
- Create: `scripts/postprocess_round3_6_lsespec.py`（新分析）

- [ ] **Step 1: 派生 + py_compile**
- [ ] **Step 2: 新分析脚本**：读 `lse_spectrum.csv`、`lse_spec_calib.csv` → 每格 [θ/Hm0/Tp/Tm01/k 中位]
- [ ] **Step 3: 新增三图**：①`fig_r36_lse_bundle.png`（θ/Hm0/Tp/Tm01 四联 vs 真值）；②`fig_r36_tp_compare.png`（lse Tp vs probe-FFT Tp vs 真值，展示病态终结）；③`fig_r36_calib_k.png`（k 时序 + 告警线）
- [ ] **Step 4: 跑全链** + 成功标准核对（Hm0 ≤3%、Tp ≤1 bin、Tm01 ≤5%、θ ≤0.2°、k∈[0.9,1.1]）

### Task 6: 结题报告 + 记忆

- [ ] `src/docs/report/20261023_round36_lse_spectrum/第3.6轮实验结题报告.md`：算法（含归一推导）/ 8 项离线验证 / 5 格一体化结果 / Tp 病态终结证据 / k 标定机制 / 与 R3.4-3.5 的口径总表 / 遗留
- [ ] 图文 1:1 校验；`/memories/repo/r36-lse-spectrum-conclusions.md`
