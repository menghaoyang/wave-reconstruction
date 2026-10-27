# R3.5 实施计划（LSE 联合测向 dir_lse + 5-Hs 复跑）

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 实现 `dir_lse`（少量空间点 × 长时窗联合最小二乘测向），离线单测通过后在 R3.4 的 5-Hs 配置上复跑一轮，产出 λ_g 依赖定标曲线与三口径对照。

**Architecture:** 新纯函数模块（numpy，无 ROS 依赖，可单测）→ 节点侧环形缓冲 + 节流调用 + 新话题 → 派生 R3.5 编排脚本（仅前缀/记录器差异）→ 派生后处理并新增 dir_lse 分析与图。

**Tech Stack:** Python 3.8 / numpy 1.17.4（无 scipy）/ ROS Noetic / matplotlib Agg。

**Spec:** `src/docs/superpowers/specs/2026-10-22-round35-dir-lse-design.md`

## Global Constraints

- 无 git 仓库：无 commit 步骤，验证命令通过即完成；
- **纯 numpy**：无 scipy（`np.linalg.lstsq` 可用）；
- 模块必须**不 import rospy**（保证离线可单测）；
- 运行期绝不 pkill 实验进程；nohup 脱离会话；
- 所有 R3.4 门槛配置保持不变（发布门 1/0/0、min_points 1/1、tide 1、sig_probe 1、n_grad 1、min_nb 1、序列≥1、可信≥1、无多帧积累）；
- 派生脚本替换串必须先 grep 源文件取证；awk 检查列值用 `$+0>0`；运行期不改编排脚本。

## Review Focus

1. **θ 恢复准确性**：合成 45° 波面 → θ̂ 应 45°±1.5°；随机噪声 → rss_norm>0.9 且判无效；
2. **σ_θ 的物理正确性**：λ_g 越长（域内相位差越小）σ_θ 越大，且与蒙特卡洛散布同量级；
3. **计算开销**：61 个粗扫 θ × 3600 样本不得超过 ~500 ms（10 s 节流下有 20× 余量）；
4. **话题与录制**：`/wave/dir_lse` 一路加入编排记录器且 CSV 无错位；
5. **不与既有口径混淆**：grad_dir / probe_dir 行为不变。

---

### Task 1: 纯函数模块 + 离线单测

**Files:**
- Create: `src/wave_reconstruction_method_dir_lse.py`
- Test: `scripts/test_dir_lse.py`

**Interfaces:**
- Produces: `estimate_dir_lse(samples, window_sec, fmin, fmax, nfreq, scan_step_deg, golden_tol_deg)` → `dict(dir_deg, rss_norm, sigma_deg, n_samples, span_sec, n_freq, valid)`；
  `samples` 为 `np.ndarray (N,4)`，列 = `(t, x, y, z)`，t 单位秒。
  内部辅助：`_rss_curve(t, x, y, z, thetas, omegas, ks)` → `np.ndarray (len(thetas),)`。

- [ ] **Step 1: 写失败测试**

```python
# scripts/test_dir_lse.py 核心断言（合成 45° 波面 + 噪声拒绝）
def synth(theta_deg=45.0, tp_peak=10.0, hs=1.0, n_pts=4, L=2.0, dur=90.0, fs=10.0, seed=0):
    # 4 点均匀(±0.5,±0.5) × dur×fs 帧；Ochi 双峰随机相位；返回 (N,4) 数组
    ...
r = estimate_dir_lse(synth(45.0), 90.0, 0.03, 0.5, 32, 3.0, 0.1)
assert abs(r["dir_deg"] - 45.0) <= 1.5, r
assert r["valid"] and r["rss_norm"] < 0.5
rz = estimate_dir_lse(np.column_stack([t, x, y, np.random.randn(t.size)]), ...)
assert (not rz["valid"]) or rz["rss_norm"] > 0.9
```

- [ ] **Step 2: 运行确认失败**（`ModuleNotFoundError`）
- [ ] **Step 3: 实现模块**（闭式 LS：每 θ 构造设计矩阵 `[cos(ω_j t - k_j s), sin(...)]`，`np.linalg.lstsq` 求 RSS；三段式搜索；σ_θ 由 RSS 二阶差分）
- [ ] **Step 4: 测试通过** + **Step 5: 验证计算时延 <500 ms**（`time.perf_counter` 打点断言）

### Task 2: 节点集成

**Files:**
- Modify: `src/wave_reconstruction.py`（回调缓冲 + 发布器 + 节流调用）

**Interfaces:**
- Produces: 话题 `/wave/dir_lse`（Float32MultiArray，label `dir_deg,rss_norm,sigma_deg,n_samples,span_sec,n_freq`）

- [ ] **Step 1: 参数定义**（`dir_lse_enable/window_sec/period/scan_step_deg/golden_tol_deg/fmin/fmax/nfreq`，默认见 spec §2.5）
- [ ] **Step 2: 回调累积**——`_callback` 内 `self._dir_lse_buf.append((t, x, y, z))`（t 用 msg 头 stamp；上限 20000，超出 popleft）
- [ ] **Step 3: 节流调用 + 发布**——按 `dir_lse_period` 调用 `estimate_dir_lse`，`valid` 才发布，日志 `[wave][dir_lse] dir=%.2f° σ=%.2f° rss=%.3f n=%d`
- [ ] **Step 4: py_compile + 冒烟**（节点起后 `rostopic hz` 见 ~0.1 Hz，值≈45°±10°）

### Task 3: 派生 R3.5 编排脚本（R3.4 复跑）

**Files:**
- Create: `scripts/run_round3_5_dir_lse.sh`（复制 `run_round3_4_hssweep.sh`）

- [ ] **Step 1: 派生**（仅替换：标题 3.4→3.5、`PREFIX_BASE` `r34_`→`r35_`、记录器清单 +1 路 `"dir_lse:/wave/dir_lse"`；其余不动）
- [ ] **Step 2: 四道防线**（awk 续行扫描 / `bash -n` / `DRYRUN` 5 格 / 检查 `grep -c r34_` = 0）
- [ ] **Step 3: 启动 + 90 s echo 链核验** + **`rostopic echo -n1 /wave/dir_lse` 出值**

### Task 4: 运行与监控

- [ ] 两段式监控（30 min / 65 min）；完成判据：`完成，series` = 5 + "全部 5 格完成"

### Task 5: 后处理派生 + dir_lse 分析

**Files:**
- Create: `postprocess_round3_5{,_spec,_fourhs,_figs}.py`（由 R3.4 版派生：`r34_`→`r35_`、`round34_hssweep_probe1`→`round35_dir_lse`、`fig_r34`→`fig_r35`）

- [ ] **Step 1: 派生 + py_compile**
- [ ] **Step 2: spec 脚本扩展**——读 `dir_lse.csv`（窗内中位 + σ 中位 + rss 中位），并入每格指标行
- [ ] **Step 3: 新增两图**：①`fig_r35_dir_lse_vs_theory.png`（|Δdir| 与 σ_θ vs 域内相位差 2πL/λ_g，双纵轴）；②`fig_r35_dir_compare.png`（三口径条形：dir_lse / grad_dir / 真值线）
- [ ] **Step 4: 跑全链**，核对 dir_lse 列非空、λ_g 趋势方向

### Task 6: 结题报告 + 记忆

- [ ] `src/docs/report/20261023_round35_dir_lse/第3.5轮实验结题报告.md`：算法说明（含公式）/ 单测结果 / 5 格对照表 / λ_g 依赖曲线 / 与 v32.9 的精度对照 / 成功标准判定 / 遗留
- [ ] 图文 1:1 校验；`/memories/repo/r35-dir-lse-conclusions.md`
