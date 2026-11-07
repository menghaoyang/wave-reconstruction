# 波面上方噪点注入与去噪验证实施计划

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 在生成端注入可复现、带逐点真值的波面上方孤点/稀疏簇，并在重建端以独立 LSE 预测做影子去噪评分，量化噪点检出、真点误报及五种波高口径精度变化。

**Architecture:** 保留 R4.2 `uniform/surface` 与现有生产点云过滤行为；新增 `above_surface` 生成模式和 head-K/sidecar 真值。LSE estimator 输出可重构的模型快照，callback 用上一有效窗口模型给当前帧打三态影子标签；raw LSE 与 shadow-denoised LSE 分开缓冲、分开估计。实验脚本按 clean/noisy 配对运行 F0/F1 与必要消融，后处理联合标签计数、过滤级保留率和测量误差。

**Tech Stack:** ROS Noetic、Python 3.8、NumPy 1.17.4；不新增依赖。已有 `scipy` 可选分支保持可选，测试不能要求安装 SciPy。

**Spec:** `src/docs/superpowers/specs/2026-11-07-above-surface-noise-denoise-design.md`

## Proposed Initial Values

- `noise_layout` 默认 `isolated`；簇模式 `cluster_count=3`、`cluster_spread_xy=(0.5,0.5) m`。
- `noise_offset_min_hs=0.25`、`noise_offset_max_hs=1.0`；筛查固定 `0.5 Hs`，敏感性档为 `0.25/1.0 Hs`。
- shadow classifier 残差阈值不硬编码成固定 sigma 倍数；由独立 clean calibration sequence 的经验分位数确定，并冻结后用于 holdout。

## Global Constraints

- 生成器注噪默认关闭；`noise_enable=false` 时输出、wave RNG 序列和既有基线保持不变。
- 噪点高度基于真值解析波面，且每个注入点严格满足 `z_noise > eta(x,y,t)`。
- 噪点 RNG 与波浪采样 RNG 独立；clean/noisy 配对使用相同 wave seed。
- 不修改现有 12-byte XYZ UDP 点云格式；head-K 通过前置验收后才用于精确标签。
- 首轮分类只影子运行；不自动删除生产输入点，不改变默认测量结果。
- 现有 raw LSE 路径保留；raw/noisy 与 shadow-denoised LSE 结果分开标识。
- 运行环境按 ROS Noetic / Python 3.8 / NumPy 1.17 验证；不得依赖 SciPy 才能通过核心单测。
- 不触碰与本任务无关的已修改文件，不在未获明确授权时提交或启动长批次实验。

## Review Focus

- head-K 标签经 PointCloud2/UDP、旋转、矩形裁剪后是否仍能与逐点真值对齐；测试固定为 P0 的逐帧点数、坐标和噪点标签核对。
- 禁用注噪是否逐点复现旧生成输出；测试同 wave seed 对比 noise disabled 的帧数组和参数流。
- `eta_hat` 时间原点、方向角、频率系数和正余弦约定是否完全一致；测试在拟合样本上的重构误差及 holdout 时间预测。
- LSE invalid、RSS 超阈、模型过期或窗口不足时是否 fail-open 为 `unknown`，不能误删整帧；测试每类门控。
- 稀疏簇虽然簇内相互邻近，但整体可能高于水面；测试孤点、簇状高位噪点都能结合模型残差识别，且真波峰误报率受控。

---

### Task 1: 高于波面的可控噪点生成器

**Files:**
- Modify: `src/chapter10_tutorials/src/wave_irregular_publisher_portable.py`
- Modify: `src/chapter10_tutorials/launch/wave_gen_local_r210.launch`
- Test: `src/chapter10_tutorials/scripts/verify_r42_noise_gen.py`

**Interfaces:**
- Consumes: 现有 `_compute_surface_and_slope(x, y, t)`、R4.2 `noise_enable/noise_seed/noise_per_frame`、head-K 注入位置。
- Produces: `_generate_above_surface_noise(rng, k, x_min, x_max, y_min, y_max, surface_fn, offset_min_m, offset_max_m, layout, cluster_count, cluster_spread_xy) -> np.ndarray[k,3]`；新增 ROS 参数 `noise_layout`、`noise_offset_min_hs`、`noise_offset_max_hs`、`noise_cluster_count`、`noise_cluster_spread_xy`。

- [ ] **Step 1: 写生成器失败测试**：扩展 `verify_r42_noise_gen.py`，断言 isolated/clustered 输出形状固定、seed 可复现、所有噪点 `z > surface_fn(x,y)`、clustered 点落在生成域内，`k=0` 返回空数组；旧 `uniform/surface` 测试继续通过。
- [ ] **Step 2: 运行测试确认失败**：`python3 src/chapter10_tutorials/scripts/verify_r42_noise_gen.py`；预期新 above-surface helper/参数尚不存在而失败。
- [ ] **Step 3: 实现噪点采样 helper**：在 portable publisher 增加 above-surface helper；isolated 在矩形域均匀采样 xy，clustered 先选域内锚点再按二维高斯扩散并裁回域内；z 按 `eta + U(offset_min_hs*Hs, offset_max_hs*Hs)` 生成，确保偏移严格为正。
- [ ] **Step 4: 接线但保持默认关闭**：沿用独立 `rng_noise`，将 noise 参数透传到 generator；噪点继续 vstack 在点数组前 K 位、平台旋转前注入。Launch 新增参数默认值与 spec 一致，旧模式保持不变。
- [ ] **Step 5: 运行验收**：`python3 src/chapter10_tutorials/scripts/verify_r42_noise_gen.py && python3 -m py_compile src/chapter10_tutorials/src/wave_irregular_publisher_portable.py && python3 -c "import xml.etree.ElementTree as ET; ET.parse('src/chapter10_tutorials/launch/wave_gen_local_r210.launch'); print('XML_OK')"`；纯函数断言通过，输出 `XML_OK`。

### Task 2: head-K 真值链路 P0 与过滤级标签传播

**Files:**
- Modify: `src/chapter10_tutorials/src/wave_reconstruction_preprocess.py`
- Modify: `src/chapter10_tutorials/src/wave_reconstruction.py`
- Modify: `src/chapter10_tutorials/launch/wave_reconstruction.launch`
- Modify: `src/chapter10_tutorials/launch/wave_udp_eval.launch`
- Test: `tools/test_noise_truth_tracking.py` (new)

**Interfaces:**
- Consumes: generator's `noise_per_frame=K` and verified head-K order; current `preprocess_points`, `apply_prefilter_mad`, `apply_ror`, `TemporalConsistencyFilter.update_and_filter`, `apply_sor`, `apply_min_cluster_filter`.
- Produces: optional, backwards-compatible `return_keep_indices=False` for the filtering functions. Exact return forms when true: `preprocess_points -> (rotated, compensated, xfiltered, reason, skips, source_indices)`; `apply_prefilter_mad -> (points_out, reason, skips, keep_indices)`; `apply_ror/apply_sor/apply_min_cluster_filter/TemporalConsistencyFilter.update_and_filter -> (points_out, keep_indices)`. Indices are `np.int64` row indices relative to that function's input; pass-through/fallback returns `arange(n)`, full rejection returns an empty index array. Reconstruction composes indices back to raw frame rows. Launch adds `noise_truth_tracking_enable=false` and `noise_truth_count=0`; with tracking enabled and K=0, all rows are truth-labeled as wave points for clean FPR evaluation. `/wave/noise_truth_diag` `Float32MultiArray` is `[stamp_sec,K,n_input_noise,n_after_preprocess,n_after_mad,n_after_ror,n_after_temporal,n_after_sor,n_after_mcf]`.

- [ ] **Step 1: Write failing mask-propagation tests**: build a tagged synthetic frame (first K rows noise, rest wave); test preprocessing bounds, MAD, ROR, SOR, MCF and temporal outputs preserve exact row IDs, including pass-through/fallback cases and `scipy`-unavailable pass-through. Add source-wiring assertions for disabled-by-default truth tracking, K=0 all-clean labels, per-filter label propagation and the frame-keyed layer-diagnostic publisher.
- [ ] **Step 2: Run focused test to confirm missing behavior**: `cd tools && python3 -m unittest test_noise_truth_tracking -v`; expected failure because filters currently return only point arrays.
- [ ] **Step 3: Add optional keep-index returns**: implement per-filter boolean/index masks without changing default return values; in the reconstruction callback apply indices to the parallel truth labels at each filter stage, including tide-protect concatenation.
- [ ] **Step 4: Add frame truth configuration**: pass `noise_truth_tracking_enable=false` and `noise_truth_count=0` through eval/reconstruction launch; at callback entry create `arange(n_points) < K` labels when enabled, including an all-false label array for clean K=0. Do not put labels into PointCloud2 fields or UDP payload.
- [ ] **Step 5: Publish layer truth counts**: publish `/wave/noise_truth_diag` with the exact field order in Interfaces; count noise labels after preprocess, MAD, ROR, temporal, SOR and MCF. Disabled layers report unchanged counts; empty/early-return frames report explicit zero output counts.
- [ ] **Step 6: P0 transport check**: loopback-send a PointCloud2 through the real `_serialize_cloud_to_udp` and `FrameAssembler.feed` implementations, rebuild it with the receiver's `_cloud_from_flat`, and assert exact frame point count, coordinates and first-K order. This validates the production wire codec without launching ROS masters; Task 7 separately performs the authorized ROS-stack short run. If loopback order fails, stop and switch to stable frame-keyed point-ID sidecar before any TPR/FPR report.
- [ ] **Step 7: Run focused tests and compile**: `cd tools && python3 -m unittest test_noise_truth_tracking -v && cd .. && python3 -m py_compile src/chapter10_tutorials/src/wave_reconstruction_preprocess.py src/chapter10_tutorials/src/wave_reconstruction.py`.

### Task 3: LSE model snapshot and pointwise prediction

**Files:**
- Modify: `src/chapter10_tutorials/src/wave_reconstruction_method_lse_spec.py`
- Test: `tools/test_lse_point_prediction.py` (new)

**Interfaces:**
- Consumes: Stage B `th_hat`, `f`, `ks`, linear coefficients `a/b`, and block time origin `t_raw[0]` from `estimate_lse_spectrum`.
- Produces: successful estimate includes `model_snapshot: dict` with `dir_deg: float`, `f_line/a_coef/b_coef: np.ndarray`, `time_origin_sec/window_start_sec/window_end_sec: float`; `predict_lse_surface(model_snapshot: dict, samples_txy: np.ndarray[N,3]) -> np.ndarray[N]` returns predicted z for rows `[t_sec,x_m,y_m]`. Invalid/malformed snapshots return N NaNs for N well-shaped input rows; caller maps these to `UNKNOWN`.
- [ ] **Step 1: Write failing tests**: synthesize a known directional multi-frequency wave; fit the LSE; verify `predict_lse_surface` reproduces the fit samples within numerical tolerance, predicts a held-out later frame, returns N NaNs for a malformed snapshot, and that stale-snapshot gating is handled by Task 4's classifier.
- [ ] **Step 2: Run focused test and confirm missing API**: `cd tools && python3 -m unittest test_lse_point_prediction -v`.
- [ ] **Step 3: Return immutable model snapshot**: populate snapshot only after Stage B succeeds; copy arrays so worker buffers cannot mutate an in-flight model; include exact time origin and window bounds used by the fit.
- [ ] **Step 4: Implement point prediction**: use the same `phase = omega*(t-time_origin) - k*(x*cos(theta)+y*sin(theta))` and `a*cos(phase)+b*sin(phase)` convention as the estimator. Do not re-fit the current frame to predict itself.
- [ ] **Step 5: Verify equivalence**: `cd tools && python3 -m unittest test_lse_point_prediction -v && cd .. && python3 -m py_compile src/chapter10_tutorials/src/wave_reconstruction_method_lse_spec.py`.

### Task 4: Pure shadow noise classifier

**Files:**
- Create: `src/chapter10_tutorials/src/wave_noise_shadow.py`
- Test: `tools/test_wave_noise_shadow.py` (new)

**Interfaces:**
- Consumes: one frame's xyz, LSE `eta_hat`, robust residual scale, model-valid/age/RSS gates, and pointwise local support.
- Produces: frozen `NoiseShadowConfig` with fields `residual_threshold_sigma`, `uncertainty_floor_m`, `support_radius_m`, `min_wave_support`, `cluster_radius_m`, `cluster_min_size`, `max_model_age_sec`, `max_rss_norm`; `classify_noise_candidates(xyz: np.ndarray[N,3], eta_hat: np.ndarray[N], residual_scale_m: float, model_valid: bool, model_age_sec: float, rss_norm: float, config: NoiseShadowConfig) -> tuple[np.ndarray[N] uint8, dict]`. Label constants: `WAVE_LIKE=0`, `NOISE_CANDIDATE=1`, `UNKNOWN=2`.

- [ ] **Step 1: Write behavior tests**: valid model + clean wave/true crest yields low false positives; isolated elevated point and elevated sparse cluster become candidates; invalid/stale/high-RSS model marks all points unknown; malformed arrays return unknown with a diagnostic reason.
- [ ] **Step 2: Run test to confirm failure**: `cd tools && python3 -m unittest test_wave_noise_shadow -v`.
- [ ] **Step 3: Implement deterministic classifier**: normalize positive residual by `max(residual_scale_m, uncertainty_floor_m)`; classify only if normalized residual meets `residual_threshold_sigma` and spatial residual support meets the isolated/cluster rule. Keep every threshold in `NoiseShadowConfig` and report score components.
- [ ] **Step 4: Add clean calibration helper**: implement `calibrate_residual_threshold(clean_scores: np.ndarray, target_fpr: float = 0.01) -> float`; choose the empirical clean-score quantile on calibration-only frames. Freeze this threshold before noisy holdout runs; never tune and score on the same frames.
- [ ] **Step 5: Run pure tests**: `cd tools && python3 -m unittest test_wave_noise_shadow -v`; the module must not import ROS or SciPy.

### Task 5: Reconstruction shadow wiring and separate LSE branch

**Files:**
- Modify: `src/chapter10_tutorials/src/wave_reconstruction.py`
- Modify: `src/chapter10_tutorials/src/wave_lse_buffer.py` only if a distinct branch buffer cannot be composed from the existing class
- Modify: `src/chapter10_tutorials/launch/wave_reconstruction.launch`
- Modify: `src/chapter10_tutorials/launch/wave_udp_eval.launch`
- Test: `tools/test_noise_shadow_wiring.py` (new)

**Interfaces:**
- Consumes: `predict_lse_surface`, `classify_noise_candidates`, generator truth count and point labels.
- Produces: pure helper `select_shadow_points(xyz: np.ndarray[N,3], labels: np.ndarray[N]) -> (kept_xyz, source_indices)`, which drops only `NOISE_CANDIDATE`; raw LSE buffer/output unchanged; separate `shadow_denoised_lse_buf` receives `wave_like + unknown` points; thread-safe immutable raw/candidate model snapshots; `/wave/lse_spectrum_shadow` with the same payload layout as `/wave/lse_spectrum`; `/wave/noise_shadow_diag`, `/wave/noise_shadow_labels`, and `/wave/noise_shadow_scores`, all `Float32MultiArray`.

- [ ] **Step 1: Write wiring regression tests**: assert raw LSE still receives original points; shadow buffer receives only shadow-kept points; callback scores against a snapshot whose `window_end_sec < current_frame_time`; disabled shadow mode creates no output changes.
- [ ] **Step 2: Run focused wiring test to confirm failure**: `cd tools && python3 -m unittest test_noise_shadow_wiring -v`.
- [ ] **Step 3: Add shadow state and launch parameters**: default `noise_shadow_enable=false`; guard all new buffers/topics behind it. Use a lock for immutable model snapshots shared by callback and worker.
- [ ] **Step 4: Order callback safely**: snapshot the last published candidate model before appending current frame; classify current raw frame; append raw points to the existing LSE buffer and `wave_like + unknown` points to the shadow buffer; keep production `b_points` untouched by the shadow classifier.
- [ ] **Step 5: Extend LSE worker**: at existing simulation-time cadence, estimate raw and shadow-denoised snapshots separately; publish current raw result exactly as before; publish/record shadow result and update the next candidate model only after fit succeeds.
- [ ] **Step 6: Publish diagnostics**: `/wave/noise_shadow_diag` payload is `[stamp_sec, model_valid, rss_norm, n_input, n_candidate, n_unknown, candidate_ratio, residual_p50_m, residual_p95_m]`; `/wave/noise_shadow_labels` payload is `[stamp_sec, n_input, label_0, ..., label_(n-1)]`; `/wave/noise_shadow_scores` is `[stamp_sec, n_input, sigma_residual_0, ..., sigma_residual_(n-1)]` for clean FPR calibration, with NaN scores when the model is invalid. Labels/scores remain in raw-frame row order. `/wave/lse_spectrum_shadow` uses the existing LSE message layout and remains analysis-only.
- [ ] **Step 7: Validate**: `cd tools && python3 -m unittest test_noise_shadow_wiring test_lse_thread_wiring -v && cd .. && python3 -m py_compile src/chapter10_tutorials/src/wave_reconstruction.py src/chapter10_tutorials/src/wave_lse_buffer.py`.

### Task 6: Experiment runner and analyzer

**Files:**
- Create: `src/chapter10_tutorials/scripts/run_above_surface_noise.sh`
- Create: `src/chapter10_tutorials/scripts/plans/above_surface_noise_screen.csv`
- Create: `tools/analyze_above_surface_noise.py`
- Test: `tools/test_above_surface_noise_analysis.py` (new)

**Interfaces:**
- Consumes: R4.2 runner safety conventions, noise parameters, filter tags F0/F1/F2/F3, point labels, per-point residual scores and shadow diagnostics.
- Produces: manifest with wave/noise seeds, Hs/dir/domain/K/layout/offset/filter, rows/loss; recorders for `noise_shadow_diag.csv`, `noise_shadow_labels.csv`, `noise_shadow_scores.csv`, and `lse_spectrum_shadow.csv`; analyzer tables for per-layer noise recall/true-point FPR, clean/noisy paired five-height errors, raw/shadow LSE quality and CI.

- [ ] **Step 1: Define screen matrix**: 14 cells: clean-F0/F1 plus K=4/12/24 × isolated/clustered × F0/F1 at `Δz/Hs=0.5`; create optional plan rows for K=12 offset 0.25/1.0 and F2/F3 ablations, not run by default.
- [ ] **Step 2: Add DRYRUN tests**: verify each row's generator and evaluator args, seed pairing, `noise_enable=false` for clean rows, filter tags explicit, no `zc_probe_centers:=""`, and no unsafe global process kill.
- [ ] **Step 3: Add analyzer fixture tests**: known labels verify TPR/FPR and each filter-stage survival; paired synthetic series verify the five-caliber clean/noisy delta and raw-vs-shadow LSE separation.
- [ ] **Step 4: Implement runner**: derive a new runner from `run_round4_2_noise.sh`; retain workspace-scoped process cleanup, port preflight, lock, manifest and generator truth args; do not alter the historical R4.2 runner.
- [ ] **Step 5: Implement analyzer**: use CSV/manifest fields rather than positional assumptions; report missing/invalid LSE windows and unknown labels rather than counting them as correct classifications; compute paired CI only across independent seeds.
- [ ] **Step 6: Verify without starting ROS**: `bash -n src/chapter10_tutorials/scripts/run_above_surface_noise.sh && DRYRUN=1 src/chapter10_tutorials/scripts/run_above_surface_noise.sh src/chapter10_tutorials/scripts/plans/above_surface_noise_screen.csv && cd tools && python3 -m unittest test_above_surface_noise_analysis -v`.

### Task 7: Clean/noisy P0 and controlled experiment

**Files:**
- Data only: `wave_eval/above_noise_*`
- Report: `src/docs/report/20261107_above_surface_noise/` (create after validated runs)

**Interfaces:**
- Consumes: Tasks 1–6, reviewed matrix, and user approval to launch long runs.
- Produces: transport/label P0 result; clean F0/F1 calibration; screen dataset; selected multi-seed confirmation and completion report.

- [ ] **Step 1: Run transport P0**: short clean and K=12 isolated/clustered trials; verify frame IDs, point counts, head-K order or sidecar alignment. Abort quantitative label metrics if any mismatch.
- [ ] **Step 2: Run clean calibration**: use calibration wave seeds that are excluded from evaluation; set and freeze the shadow residual threshold on calibration frames to meet the ≤1% clean FPR target.
- [ ] **Step 3: Run 14-cell screen**: only after P0 and clean calibration pass; record exact manifest and verify no frame loss / stale model rates exceed gates.
- [ ] **Step 4: Choose threshold cases**: use screen results to select worst and transition doses; run at least three paired evaluation wave/noise seeds, disjoint from threshold-calibration seeds, on selected cells. Do not claim population CIs from one seed.
- [ ] **Step 5: Analyze and report**: produce per-layer label metrics, five height-caliber paired errors, raw/shadow LSE results, unknown rate, and limitations; document any metric excluded due to label alignment or invalid LSE.

## Execution gate

This plan is not authorization to change code or launch experiments. After the user reviews and approves this plan, select an execution method. Experiment runs that consume long ROS sessions or modify data require explicit start approval after the implementation/DRYRUN gates pass.
