# R5.9 补缺口实验 实施计划

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 在统一 6×6 m 几何下，为短峰海况补上 LSE 谱/双峰周期/三类浪向的精度数据，并给长峰主表补齐多种子置信区间。

**Architecture:** 先做四处代码改动（缓冲解耦、入库抽帧、`sigma_enable`、LSE 独立工作线程）把 LSE 从帧回调里摘出来；再建 plan 驱动的实验运行器与真值/分析模块；然后用 3 格先导冻结参数，最后跑 B9（20 格）与 A1（75 格）。

**Tech Stack:** Python 3.8 + numpy 1.17（**无 scipy**）、ROS Noetic/rospy、bash、unittest。

**Spec:** `src/docs/superpowers/specs/2026-11-05-round59-gapfill-crosscrest-and-ci-design.md`

## Global Constraints

- 几何固定：6×6 m 视场、36 点（1 点/m²）、3×3 探针 `zc_probe_radii=1.0`（盒心间距 2 m）、10 Hz。
- 模块开关固定：`lse_spec_enable=true`、`dir_lse_enable=false`、`lse_spec_sigma_enable=false`、`grad_dir_enable=true`、`zc_probe_dir_enable=true`。
- LSE 参数固定：`lse_spec_period=10`、`lse_spec_window_sec=120`、`lse_spec_decim_hz=1.0`、`lse_spec_dir_decim_hz=2.0`、`lse_spec_dir_window_sec=90`、`lse_spec_scan_step_deg=6.0`、`lse_spec_nfreq=48`、`dir_lse_buf_max=12000`。
- 端口：生成端 master 11399、重建端 11398、UDP 5020/5021。**绝不全局 `pkill`，绝不动 `catkin_ws_sp`（11411 / 5000·5001·5010·5011）。**
- 5× 快进时钟；单格 90 s 预热 + 660 s 测量；分析窗 `[300,600]` s；种子 50–57。
- 不使用 scipy；单位与现有 CSV 保持（米/秒/度/%）。
- LSE 相关计算**不得出现在帧回调路径上**。

## Review Focus

1. **线程安全**：快照与回调 append 的交互不能产生竞态或丢帧；线程崩溃不得拖垮节点。
2. **数值不可回退**：`sigma_enable=false` 与缓冲抽帧都不得改变 `dir/hm0/tp`（容差 0.05° / 0.5%）。
3. **缓冲不截断**：130 s 窗口必须完整，`buf_max` 与抽帧后的行数要自洽。
4. **零丢帧可证**：每格 manifest 必须留下 `frames_expected/frames_done` 与 timing p50/p95。
5. **真值口径不混用**：`T13_area` 给 H1/3 类，`T_m0_area` 给 Hm0 类，报告头必须声明。

---

## Task 1: LSE 帧缓冲模块（可单测，无 ROS 依赖） ✅ 已完成（7 测全绿）

**Files:**
- Create: `src/chapter10_tutorials/src/wave_lse_buffer.py`
- Create: `tools/test_wave_lse_buffer.py`

**Interfaces:**
```python
class LseFrameBuffer:
    def __init__(self, keep_sec=130.0, max_rows=12000, decim_sec=0.5): ...
    def append(self, t_sec: float, xyz: "np.ndarray") -> bool   # keep_sec 内去重后返回是否入库
    def snapshot(self) -> "np.ndarray"                          # (N,4) float64，列为 t,x,y,z
    def __len__(self) -> int                                    # 行数
    @property
    def span_sec(self) -> float
```

- [ ] 写失败测试 `tools/test_wave_lse_buffer.py`：
  - 同一时间戳的 36 点必须整帧保留（不是按行去重）；
  - `decim_sec=0.5` 时 10 Hz 输入每秒只留 2 帧；
  - 超出 `keep_sec` 的帧被裁剪；
  - 行数上限生效；
  - `snapshot()` 返回列序 `(t,x,y,z)` 且与 `len()` 一致。
- [ ] `python3 -m unittest tools.test_wave_lse_buffer -v` → 失败。
- [ ] 实现 `wave_lse_buffer.py`（内部用列表存帧 + 行计数，`snapshot` 一次 `np.concatenate`）。
- [ ] 同上测试 → 通过。
- [ ] 提交。

## Task 2: 缓冲解耦与抽帧接入节点 ✅ 已完成（接线测试锁定）

**Files:**
- Modify: `src/chapter10_tutorials/src/wave_reconstruction.py`（约 1516 行附近）

**要点：**
- 回调里的填充条件由 `if self.dir_lse_enable:` 改为 `if (self.dir_lse_enable or self.lse_spec_enable):`，否则 `lse_spectrum` 没有输入。
- 用 `LseFrameBuffer(keep_sec=max(dir_lse_window_sec, lse_spec_win_sec)+10, max_rows=dir_lse_buf_max, decim_sec=1.0/lse_spec_dir_decim_hz)` 替换 `_dir_lse_buf`。
- LSE 调用点改为 `buf.snapshot()`。

- [ ] 加测试 `tools/test_lse_wiring.py`：用桩对象构造的最小用例，断言"`dir_lse_enable=False, lse_spec_enable=True` 时缓冲仍增长"（若节点难以实例化，则把条件抽成模块级函数 `should_fill_lse_buffer(dir_lse_enable, lse_spec_enable)` 并单测该函数）。
- [ ] 先跑测试→失败；实现→通过。
- [ ] 手工核对：`grep -n "_dir_lse_buf" wave_reconstruction.py` 无残留。
- [ ] 提交。

## Task 3: `sigma_enable` 参数 ✅ 已完成（3 测全绿）

**Files:**
- Modify: `src/chapter10_tutorials/src/wave_reconstruction_method_lse_spec.py`
- Create: `tools/test_lse_sigma_switch.py`

- [ ] 写测试：合成 36 点/2 Hz/130 s 缓冲，调用两次（`sigma_enable=True/False`），断言
  - `False` 时 `sigma_deg` 为 NaN、`valid=True`；
  - `dir_deg` 差 ≤0.05°、`hm0_m` 相对差 ≤0.5%；
  - `False` 的耗时 ≤ `True` 的 60%。
- [ ] 跑测试→失败。
- [ ] 实现：签名加 `sigma_enable=True`；`False` 时跳过跨窗 bootstrap（K=0），`sigma=float("nan")`。
- [ ] 通过；并在节点里透传 `~lse_spec_sigma_enable`。
- [ ] 提交。

## Task 4: LSE 工作线程 ✅ 已完成（代码+接线测试；待 P0 实测）

**Files:**
- Modify: `src/chapter10_tutorials/src/wave_reconstruction.py`
- Create: `tools/test_lse_thread.py`

**要点：** 回调只 `append`；一个 `threading.Thread`（`daemon=True`）循环等待 `lse_spec_period` 仿真秒，取 `snapshot()` 后调用 `estimate_lse_spectrum` 并发布；异常捕获后记 warn、继续下一轮。

- [ ] 写测试：用假估计器（sleep 0.2 s 返回固定值）驱动线程，断言 ① 主线程在估计进行中仍能以 ≤5 ms/次完成 100 次 `append`；② 发布次数与周期相符；③ 估计器抛异常时线程存活。
- [ ] 跑测试→失败。
- [ ] 实现线程（含 `stop()` 用于关闭）。
- [ ] 通过；再跑 Task 3 的一致性断言，确认线程版与同步版输出一致。
- [ ] 提交。

## Task 5: `tools/wave_truth.py`

**Files:** Create `tools/wave_truth.py`、`tools/test_wave_truth.py`

- [ ] 测试：单色波（已知解析 H1/3、4σ、周期、方向）与双向短峰合成，验证 `T13_area`、`T_m0_area`、`circular_diff`、`true_dual_peaks` 的解析值复原（容差 2%）。
- [ ] 跑→失败；实现（从 `analyze_round5_7_spatial_ablation.py` 抽出 `dense_area_h13` 并加 `T_m0_area`）；
- [ ] 通过；确认既有分析器测试仍绿。
- [ ] 提交。

## Task 6: plan 驱动运行器

**Files:** Create `src/chapter10_tutorials/scripts/run_round5_9_matrix.sh`、`src/chapter10_tutorials/scripts/plans/r59_pilot.csv` / `r59_b9.csv` / `r59_a1w1.csv`

- [ ] plan CSV 列：`tag,cell,hs,dir_spread_deg,dir_n_sub,rate,variant,seed,notes`。
- [ ] 运行器逐格：`stop_all` → 双 master → 共享 T0 快钟 → 生成端（6×6/36 点）→ 评估栈（3×3 探针）→ 7 路 echo → manifest（含 `frames_expected/frames_done/timing_p50/p95`）。
- [ ] 逐格状态机：`OK / THIN / SLOW / LSE_THIN / DIR_DEGENERATE`，失败不中断整批。
- [ ] `DRYRUN=1` 只打印参数串（不 roscore、不写盘）。
- [ ] 提交。

## Task 7: P0 先导（3 格）

- [ ] `DRYRUN=1` 核对参数串。
- [ ] 跑 `r59_pilot.csv`（h40长 / h40短 / h05短，120 s 测量）。
- [ ] 判定五问（spec §5）；不通过按回退链调整并把结果写回 spec §3.1。
- [ ] 提交先导结论到 `wave_eval/r59p_*_summary.md`。

## Task 8: B9 分析器

**Files:** Create `tools/analyze_round5_9_crosscrest.py`、`tools/test_analyze_round5_9_crosscrest.py`

- [ ] 测试：构造 4 个假格（长/短 × 两个 seed），断言表中 5 波高/2 周期/3 浪向的行数与配对差符号、圆周差跨 0/180 边界、有效解率分母。
- [ ] 跑→失败；实现（读 `_series/_lse_spectrum/_probe_dir/_grad_dir/_params_tp_dual/_probe_grid/_gen_components`）。
- [ ] 通过；输出三个分节表 + 长/短峰配对差 CI。
- [ ] 提交。

## Task 9: 既有分析器扩展

- [ ] 加 `--cells`（h40/h30/h20/h10）与 `--calibers`（zc/4sigma/sig/hm0），复用 `wave_truth`。
- [ ] 扩展 `tools/test_analyze_round5_7_spatial_ablation.py`，断言新口径的 CI 与配对差；全部通过。
- [ ] 提交。

## Task 10: B9 与 A1 运行

- [ ] P1：`r59_b9.csv` 20 格（约 1 h）。
- [ ] P2：`r59_a1w1.csv` 75 格（约 3.8 h，与 P1 重叠 5 格复用）。
- [ ] 每批完成后立刻跑分析器，产物存 `/tmp/r59_*_report.txt`。

## Task 11: 文档同步

- [ ] 论文 §4.8 表 10 填格 + 新增跨谱型配对差表；§4.1 注明几何变更。
- [ ] 缺口清单 B9/A1 状态；证据链 C9。
- [ ] 提交。
