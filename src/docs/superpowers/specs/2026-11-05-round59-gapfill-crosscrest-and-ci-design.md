# R5.9 补缺口实验设计：短峰 LSE/方向跨谱型验证（B9）+ 长峰多种子 CI（A1）

- 日期：2026-11-05
- 状态：**待用户终审**（未批准前不写代码、不跑实验）
- 前序：R5.6（短峰帧率）→ R5.7（固定探针/面域真值消融，h05/h40，seed 42–43）→ R5.8（h05 补 seed 44–49，48/48 格）
- 对应缺口：`src/docs/report/20261101_five_estimators_paper/论文实验缺口清单.md` 的 **B9**（第 1 优先）与 **A1**（第 2 优先）

---

## 0 本轮目标（一句话）

把论文 §4.8 表 10 里标"未测"的**短峰 LSE 谱 / 双峰周期 / 三类浪向**格子用实测数据填掉，并同时给长峰主表补齐**多种子置信区间**；产出仍落 `wave_eval/` CSV + 分析器表格 + 论文两处更新。

### 0.1 明确不做（本轮）

| 缺口 | 为什么不做 | 何时做 |
|---|---|---|
| A2 同 bag 在线/离线 A/B | 需要新增离线 Welch 分析链路，与本轮的点云仿真链路正交；混在一轮会让运行器承担两套数据源 | 下一轮（已有 B9 与 A1 的 bag 可复用） |
| B5 点密度析因 / B6 窗长扫描 | 与本轮共用"多种子"基础设施，但自变量轴不同，合并会让矩阵膨胀 3 倍 | 本轮统计模块完成后作为纯数据扩展 |
| B3 / B4 / B7 / C10–C15 | 不在 MVP 前四项内 | 后续 |

---

## 1 事实基础（设计的硬约束，均已在本仓库核实）

1. **短峰 runner 显式关闭了 LSE**：`run_round5_8_seed_extend.sh` 每格 `rosparam set /livox_wave_processor/lse_spec_enable false` / `dir_lse_enable false`；`wave_reconstruction.launch` **未声明**这两个参数，故 `rosparam set` 生效路径唯一（不会被 launch 覆盖）。
2. **输出接口固定**（`wave_reconstruction.py:1012–1041`）：
   - `/wave/lse_spectrum` = `[dir_deg, sigma_deg, hm0_m, tp_s, tm01_s, rss_norm, n_samples, span_sec, tp_wind_a, tp_swell_a]`
   - `/wave/dir_lse` = `[dir_deg, rss_norm, sigma_deg, n_samples, span_sec, n_freq]`
   - `/wave/lse_spec_calib` = `k = Hm0_lse / Hm0_4sigma`（仅诊断）
   - `/wave/probe_dir` = `[dir_deg, tau_x, tau_y, corr_x, corr_y, baseline_x, baseline_y]`
   - `/wave/grad_dir` = `[dir_deg(0~180), conf, n_frames, window_sec]`（**180° 歧义**）
   - `/wave/probe_grid_params` = `[Hm0_m, Tp_spec_s, Tm_zc_s, n_used, n_total]`
3. **LSE 的算力来自缓冲点数，不来自帧率**：`estimate_lse_spectrum` 先 `_blocks_mean(decim_hz=1.0)` 按帧抽稀到 1 Hz，再在 `window_sec=120 s` 上做正交频率网格拟合。⇒ **LSE 口径对帧率不敏感（≥2 Hz 即饱和）**，但缓冲区行数 = 点数/帧 × 帧率 × 130 s，R5.3 的 0.8–2.6 s/次正是 81 点×10 Hz 的产物。
4. **`probe_dir` 的几何门槛是实测出来的**（`wave_reconstruction_method_zc.py:825–885`）：自动选最靠中心的探针作 C，再选 **E/N 半平面内最长且 ≤0.45·λ_p 的基线**，带通 `[0.6,1.5]·f_p`，抛物线亚样本细化，靠时滞符号消 180° 歧义。⇒ 需要**十字可辨识的 ≥3 探针**与**足够长的基线**（≥ 采样间隔对应的空间位移，越高海况越宽松）。
5. **`grad_dir` 在稀疏点下已证失效**：R3.5（4 点/2×2 m）中位 89.7–164°，真值 45°；R2.5（2500 点/50×50 m/密度 1 点/m²）abs-mean 2.07°/2.52°。⇒ 梯度口径必须用**面密度 ~1 点/m²、邻域半径内 ≥6 点**的几何。
6. **撒点方式**：`wave_gen_local_r210.launch` 固定 `sampling_mode=uniform`、`resample_each_frame=true`、`sample_seed=42`。⇒ 每帧重撒点是既有行为（dir_lse 的 90° 简并靠它破除），seed 只改相位实现，不改撒点序列——这正好是"独立随机实现"的干净定义。
7. **真值周期映射**（`postprocess_round3_6_fullstat.py:40`）：`tp_auto=True` ⇒ `Tp1 = 5.1·√Hs`，`Tp2 = 2·Tp1`。h40→(10.2, 20.4) s，h05→(3.61, 7.21) s。
8. **时长与加速**：5× 快进时钟已通过与 1× 的全链路等价性验证（稳态 H1/3 差 **0.132%**）；单格 90 s 预热 + 660 s 测量 ≈ **2 min 45 s** 墙钟。
9. **端口与安全**：生成端 master 11399 / 重建端 master 11398 / UDP 5020·5021；绝不全局 `pkill`，绝不动 `catkin_ws_sp`（master 11411、UDP 5000/5001/5010/5011）。

---

## 2 口径清单与分析量

| 口径 | 话题·字段 | 真值 | 误差定义 |
|---|---|---|---|
| ZC H1/3 | `series.zc_h13_m` | `T13_area` | 相对误差 % |
| 4σ | `series.hs_4sigma_m` | `T_m0_area` | 相对误差 % |
| SIG | `series.sig_hs_m` | `T13_area` | 相对误差 % |
| 探针集合谱 Hm0 | `probe_grid[0]` | `T_m0_area` | 相对误差 % |
| **LSE Hm0** | `lse_spectrum[2]` | `T_m0_area` | 相对误差 % |
| **LSE θ** | `lse_spectrum[0]` | 45.0° | 圆周最短角差 |
| **LSE σθ（不确定度）** | `lse_spectrum[1]` | — | 只作诊断，不当方向展宽真值用 |
| **dir_lse θ** | `dir_lse[0]` | 45.0° | 圆周最短角差 |
| **双峰周期** | `lse_spectrum[8]` / `[9]`、`params_tp_dual` | `Tp_wind/Tp_swell` | 秒差 + 命中率(\|Δ\|≤1 s) |
| **探针阵列 θ** | `probe_dir[0]` | 45.0° | 圆周最短角差 |
| **梯度 θ** | `grad_dir[0]` | 45.0° | 圆周最短角差 **mod 180** |

真值定义（新增，`tools/wave_truth.py`）：

- `T13_area`：沿用现有 `dense_area_h13`（5×5 网格的空间中位序列 + 上跨零点 H1/3），与 R5.7/R5.8 完全一致，**不改动**，保证历史可比。
- `T_m0_area`（新）：5×5 网格上**逐点** 4·std(z(t)) 后取面积平均。理由：Hm0 / 4σ 是谱矩量，用"面积中位序列"会随方向展宽额外衰减（短峰衰减更多），逐点方差平均对谱型中立。
- `Tp_wind/Tp_swell`：解析 `tp_true(Hs)`；另用 `_gen_components.csv` 按周期聚类做交叉校验，两者不一致的格标 `TRUTH_CONFLICT`。
- **真值网格随几何走**：G1 用 `[-1,1]²`、`grid_n=5`（与既有分析器一致）；G2 用 `[-6,6]²`、`grid_n=5`（2.4 m 间距，对 λ≥20 m 足够）。真值网格边界不进统计表，只在报告头声明。

---

## 3 实验设计

### 3.1 两种几何（本轮的核心决定）

**G1「LSE 几何」**（与 R3.5–R3.8 严格同构，保证长峰结果可与已有论文数字对照）

| 项 | 值 |
|---|---|
| 生成视场 | 2×2 m（`gen_length_x=2.0 x_offset=-1.0 width_y=2.0`） |
| 点数 | 4（密度 1 点/m²） |
| 拟合域 | x,y ∈ [-3,3] |
| 探针 | 1 个（中心 0,0，r=1.5） |
| 模块 | `lse_spec_enable=true`、`dir_lse_enable=true`、`grad_dir_enable=true`、`zc_probe_dir_enable=true`（后两者仅作 N/A 证据） |
| 帧率 | 10 Hz |
| 缓冲 | `dir_lse_buf_max=30000`（4×10×130=5200 行，余量充足） |

**G2「阵列/梯度几何」**（数据驱动选型，见 §5 先导）

| 项 | 值 |
|---|---|
| 生成视场 | 12×12 m（`gen_length_x=12.0 x_offset=-6.0 width_y=12.0`） |
| 点数 | 144（密度 1 点/m²，与 R2.5 同密度） |
| 拟合域 | x,y ∈ [-6.2,6.2] |
| 探针 | 3×3 显式盒心，间距 5 m：`zc_probe_centers="-5,-5;-5,0;-5,5;0,-5;0,0;0,5;5,-5;5,0;5,5"`（解析规则见 `wave_reconstruction.py:873–885`，分隔符 `;`），`zc_probe_radii=2.5`（每盒约 20 点） |
| 模块 | `lse_spec_enable=false`、`dir_lse_enable=false`、`grad_dir_enable=true`、`grad_dir_nb_radius=2.0` |
| 帧率 | 10 Hz |

> 注：盒心 ±5、半径 2.5 的四个角盒超出拟合域，域内只覆盖约七成面积（约 14 点/盒），仍远高于并发门限；先导会打印 `n_used/n_total` 核实。

**几何选择的物理依据（写进论文的"为什么这样测"）**

- 基线：`probe_dir` 的可测条件是 `τ = d·cosφ / c_p` 大于采样间隔。h40（c_p=15.9 m/s）：5 m ⇒ τ=0.31 s ⇒ 10 Hz 下 3.1 个样本；h05（c_p=5.6 m/s）：5 m ⇒ 0.89 s ⇒ 8.9 个样本。同时 5 m ≤ 0.45·λ_p（h05 的 λ_p=20 m ⇒ 门限 9 m），不会卷绕。
- 梯度：1 点/m² + 邻域 2.0 m ⇒ 每点约 12 个邻居，满足结构张量求逆。
- 算力：G2 为 144 点/帧、LSE 关闭，参照 R2.5（2500 点/帧 @10 Hz 正常）与 R5.7（81 点/帧、LSE 开启时 200 ms/帧）的对比，预估 15–40 ms/帧；**由先导实测确认**。
- G1 与 G2 **不跨几何合并**任何误差；长/短峰配对只在**同一几何内**做。

### 3.2 因子矩阵与机时

| 阶段 | 内容 | 格数 | 机时（5×） |
|---|---|---|---|
| P0 先导 | G1/G2 × 长/短峰 × 1 seed，测量 120 s | 4 | ~0.15 h |
| P1 B9-G1 | {h40,h05} × {长峰,短峰} × 5 seeds | 20 | ~0.9 h |
| P2 B9-G2 | {h40,h05} × {长峰,短峰} × 5 seeds | 20 | ~0.9 h |
| P3 A1-w1 | {h40,h10} × {5,10} Hz × 4 变体 × 5 seeds（**长峰**） | 80 | ~3.7 h |
| P4 A1-w2（可选） | {h30,h20} × {5,10} Hz × 4 变体 × 5 seeds（长峰） | 80 | ~3.7 h |

- B9 只用 `BASE3` 变体：谱/方向口径与 ZC 平滑窗无关（`zc_smooth_window` 不进 LSE 缓冲）。
- A1 用长峰（`dir_spread_deg=0.0`），因为论文 §4.1 主表来自 R3.7/R3.8（长峰）；h05 的短峰 CI 已由 R5.8 关闭。**A1 不复用 R5.7 的 h40 seed 42/43**——那是短峰配置，谱型不同不可合并。
- 种子：**50–57**（与 42–49 不重叠，独立随机实现）。预注册扩样规则见 §3.4。

### 3.3 全链路控制（与 R5.8 一致，不重新发明）

双 master（11399 生成 / 11398 重建）+ 共享 T0 的 5× 快进时钟 + UDP 5020/5021；单格 90 s 预热 + 660 s 测量；分析窗 `[300, 600]` s（真值每隔 30 s 取一次配对点，共 10 个窗口，取中位）。

**新增逐格记录**（`rostopic echo -p`）：`lse_spectrum`、`dir_lse`、`probe_dir`、`grad_dir`、`params_tp_dual`、`probe_grid`、`timing`；`series.csv` 与 `gen_components.csv` 仍由现有 CSV logger / echo 产出。

### 3.4 统计协议（写死，避免事后挑选）

1. 每格先在 `[300,600]` s 内取 10 个配对窗口，误差取**中位**（沿用既有做法，抗离群）。
2. 跨 seed 汇总：`ē ± t_{0.975,n-1}·s/√n`；`n=5 ⇒ df=4 ⇒ t=2.776`，`n=8 ⇒ df=7 ⇒ t=2.3646`。
3. **长/短峰配对差**：同几何、同 Hs、同 seed 求 `e_short − e_long`，再对种子求 CI（这才是 B9 的主统计量）。
4. 方向：圆周最短角差；`grad_dir` 用 **mod 180** 差值。报告**绝对误差均值**与**有效解率**（实际发布次数 ÷ 窗内理论发布次数），不只报均值。
5. **预注册扩样规则**：若某口径 CI 出现"半宽与 |ē| 之差 < 0.5 pp"（即结论卡在 ±5% 边界），自动追加 seed 55–57 到 8 个，并同时报告 5-seed 与 8-seed 两版；不做其他追加。
6. `stable_pass` = CI 完全落在 ±5%；方向口径的 `stable_pass` = |Δθ| 的 CI 上界 ≤ 5°。

### 3.5 通过判据（每格立刻可判，不等到最后）

| 检查 | 判据 | 不通过的动作 |
|---|---|---|
| 处理链未塌 | `timing.csv` 的 `total_ms` 均值 < 0.5×帧间隔，处理帧率 ≥0.99×标称 | 该格标 `SLOW`，降低帧率或减点后重跑，记录在案 |
| LSE 有解 | `lse_spectrum` 有效行数 ≥15（`period=10` 仿真秒 ⇒ 300 s 窗内理论 30 次发布的 50%） | 标 `LSE_THIN`，改用 240 s 窗重跑单格 |
| 方向非退化 | `probe_dir`/`grad_dir` 有效解率 ≥ 80% | 标 `DIR_DEGENERATE`，作为"该几何不可用"的证据保留 |
| 真值自洽 | `T_m0_area` 与解析 Hs 差 ≤2%；双峰真值两条路径一致 | 标 `TRUTH_CONFLICT`，该格不进入统计 |

---

## 4 组件与接口

| 组件 | 类型 | 职责 |
|---|---|---|
| `tools/wave_truth.py` | 新（纯函数） | `T13_area`、`T_m0_area`、`circular_diff`、`true_dual_peaks`、`components_from_csv` |
| `tools/test_wave_truth.py` | 新 | 合成单色波/双向短峰波真值恢复（解析可算的用例） |
| `src/chapter10_tutorials/scripts/run_round5_9_matrix.sh` | 新（plan 驱动） | 读 plan CSV，逐格跑双 master + 5× 时钟 + 生成 + 评估栈 + 8 路 echo，写 manifest |
| `src/chapter10_tutorials/scripts/plans/r59_pilot.csv` 等 | 新 | 阶段矩阵即数据，改实验不改脚本 |
| `tools/analyze_round5_9_crosscrest.py` | 新 | B9：跨谱型×几何×口径表 + 配对差 CI + 有效解率 |
| `tools/analyze_round5_7_spatial_ablation.py` | 扩展 | 加 `--cells`（h40/h30/h20/h10）与 `--calibers`（zc/4sigma/sig/hm0），复用 `wave_truth` |
| `tools/test_analyze_round5_9_crosscrest.py` | 新 | 固定误差→结论映射（含圆周差、有效解率） |
| `tools/test_analyze_round5_7_spatial_ablation.py` | 扩展 | 新口径的 CI 与配对差断言 |

**plan CSV 列**：`tag,geometry,cell,hs,dir_spread_deg,dir_n_sub,rate,variant,seed,lse,dir_lse,notes`

**manifest 列**：`prefix,tag,geometry,cell,crest,rate,variant,seed,rows_series,rows_lse,rows_probe_dir,rows_grad_dir,timing_mean_ms,frames_expected,frames_done,status`

**数据流**：plan → runner（逐格）→ `wave_eval/<prefix>_*.csv` + manifest → analyzers（stdout 表）→ 论文 §4.8 表 10/11 + 缺口清单 + 证据链。

---

## 5 先导验证（Phase 0，必须先做）

4 格 × 120 s 测量（含 90 s 预热，约 5–8 min 墙钟），只为回答 4 个问题：

1. **G2 算力**：144 点/帧 @10 Hz 的 `total_ms` 是否 < 50 ms（零丢帧）？
2. **G2 方向可用性**：`probe_dir` 与 `grad_dir` 是否给出接近 45° 的非退化结果（长峰 h40 应先通过）？
3. **G1 LSE 可用性**：4 点/2×2 m 下 `lse_spectrum` 是否有解、长峰 h40 的 Hm0 是否落在 +3~+6%（R3.8 经验值）？
4. **短峰是否立刻失效**：短峰 G1 的 LSE θ 是否已经明显偏（>10°）？——若如此，这本身就是要写进论文的结论，不算失败。

**回退预案**（先导不通过时，按序尝试并记录）：G2 减点到 64/帧 → 降帧率到 5 Hz → 视场缩到 8×8 m 且探针间距 3.2 m；G1 把 `lse_spec_window_sec` 提到 240 s、`dir_lse_window_sec` 提到 180 s。

先导结论与最终几何参数**写回本 spec 的 §3.1 表格**后再进入 P1。

---

## 6 验收标准（本轮"完成"的定义）

1. **G1 长峰复现**：h40/h05 长峰的 LSE Hm0 误差落在 R3.8 实测区间（+3.2~+6.3%）附近，θ ≤2°。做不到 ⇒ 先查配置漂移，本轮不得出结论。
2. **短峰有数**：表 10 中 `LSE Hm0 / Tp_wind / Tp_swell / LSE θ / probe θ / grad θ` 六格全部有实测值（数值或"该几何下失效 + 失效率"）。
3. **跨谱型配对差**：给出 `Δ = e_short − e_long` 的均值与 95% CI（每几何、每 Hs、每口径）。
4. **A1**：h40/h10（± h30/h20）每口径 `ē ± CI` 表；`stable_pass` 判定；预注册扩样规则执行记录。
5. **可复现**：manifest 格数与 plan 一致，失败格 < 5% 且全部有 `status` 归因。
6. **论文同步**：§4.8 表 10 填格 + 新增"跨谱型配对差"表；缺口清单 B9 状态更新（关闭或写明剩余边界）；证据链 C9 更新。

---

## 7 风险与对策

| 风险 | 影响 | 对策 |
|---|---|---|
| 短峰下 LSE 模型（单方向 + 逐频幅值）系统性低估能量 | Hm0 偏差大，看起来像"实现错误" | 这正是要量化的结论；同时输出 `lse_spec_calib k` 与 `rss_norm` 作为"模型失配"证据，并与长峰对照 |
| G2 算力超预算（144 点 @10 Hz） | 丢帧 → 全部方向结果不可信 | 先导硬门（<50 ms）；回退链：减点→降帧率→缩视场 |
| h05 短峰 `probe_dir` 基线不足 | 方向口径在低海况无效 | 5 m ≤ 0.45λ_p=9 m 已合规；若仍退化，升 5×5 探针并如实报告"低海况需更大基线" |
| 5× 时钟 + LSE 的墙钟成本（`dir_lse_period=10` 仿真秒 = 2 墙钟秒） | 周期性卡顿 | 先导检查 timing 长尾；必要时 `dir_lse_period=20`、`lse_spec_period=20`（仿真秒）并记录 |
| 端口/残留进程 | 整批失败 | 运行前检查 11398/11399/5020/5021 与进程；`stop_all` 只按本链路 launch 名匹配；不全局 pkill、不动 `catkin_ws_sp` |
| 运行中改脚本 | 行为不一致（历史踩坑） | 启动后脚本与 plan 冻结；改动须新前缀重跑 |
| 真值定义改动导致与 R5.7/R5.8 不可比 | 结论混乱 | `T13_area` 一律不改；`T_m0_area` 只用于 Hm0 类口径，并在表头标明 |

---

## 8 非目标

- 不改生成端（不加二阶约束波、不改谱型）；不做实测/水池数据。
- 不动 R5.7/R5.8 已有 CSV 与既有分析器的默认行为（只做加参数式扩展）。
- 不做 A2/B5/B6/B3/B4/B7/C 级（见 §0.1）。
- 不为"更好看"而调参：任何几何/窗长变更必须写入 spec 并全批重跑，不做单格挑参。

---

## 9 实施顺序（供 writing-plans 展开）

1. `wave_truth.py` + 单测（先测后写）
2. 运行器 `run_round5_9_matrix.sh` + plan CSV（含逐格自检与 manifest）
3. **P0 先导** 4 格 → 回填 §3.1 → 得到结论后冻结几何
4. P1（B9-G1）→ 分析器 `analyze_round5_9_crosscrest.py` 与其中并行开发（分析器可用先导数据驱动）
5. P2（B9-G2）
6. P3（A1-w1）→ 扩展 `analyze_round5_7_spatial_ablation.py`
7. 论文/缺口清单/证据链同步
8. P4（A1-w2）视机时与结论需要再定

依赖关系：1 → 2 → 3；4 与 5 只依赖 3；6 只依赖 2；7 依赖 4/5/6。

---

## 10 产物清单

- `wave_eval/r59_*_manifest.csv` 及约 124 格的 `_series/_lse_spectrum/_dir_lse/_probe_dir/_grad_dir/_params_tp_dual/_probe_grid/_timing/_gen_components.csv`
- `tools/wave_truth.py`、`tools/analyze_round5_9_crosscrest.py` 及其单测
- 分析输出：`/tmp/r59_*_report.txt`（表格快照）
- 论文：`波浪要素五类估计口径精度评估_论文.md` §4.8 表 10 填格 + 新增跨谱型配对差表
- 缺口清单：B9 状态、A1 状态
- 证据链：C9
