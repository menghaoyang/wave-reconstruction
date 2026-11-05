# R5.9 补缺口实验设计：短峰 LSE/方向跨谱型验证（B9）+ 长峰多种子 CI（A1）

- 日期：2026-11-05
- 状态：**v2 待用户终审**（未批准前不写代码、不跑实验）
- 前序：R5.6（短峰帧率）→ R5.7（固定探针/面域真值消融，h05/h40，seed 42–43）→ R5.8（h05 补 seed 44–49，48/48 格）
- 对应缺口：`src/docs/report/20261101_five_estimators_paper/论文实验缺口清单.md` 的 **B9**（第 1 优先）与 **A1**（第 2 优先）

## 变更记录

| 版本 | 变更 | 依据 |
|---|---|---|
| v1 | 首版：G1 2×2/4 点、G2 12×12/144 点/探针间距 5 m；同时测 `dir_lse θ` 与 `LSE θ` | — |
| **v2** | ① G2 改为 **6×6 m / 36 点 / 3×3 探针 / 半径 1 m**；② **关闭 `dir_lse θ` 计算**（与 `LSE θ` 重复），短峰只报**主浪向**；③ 新增 **§2.5 LSE 谱原理（通俗版）**；④ 新增 **§3.6 计算速度与 5× 加速**（实测关 σ_θ 可提速 ~10×）；⑤ **A2 明确不做**；⑥ 短峰维持 h40/h05，并给出扩展判据 | 用户 2026-11-05 指令 + 本机实测基准 |

---

## 0 本轮目标（一句话）

把论文 §4.8 表 10 里标"未测"的**短峰 LSE 谱 / 双峰周期 / 主浪向**格子用实测数据填掉，并同时给长峰主表补齐**多种子置信区间**；产出仍落 `wave_eval/` CSV + 分析器表格 + 论文两处更新。

### 0.1 明确不做（本轮，均为用户决定）

| 缺口 | 为什么不做 | 何时做 |
|---|---|---|
| **A2** 同 bag 在线/离线 A/B | **用户决定本轮不做**。且它需要新增离线 Welch 链路，与本轮的点云仿真链路正交 | 不在本计划内 |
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
| **LSE 主浪向 θ** | `lse_spectrum[0]` | 45.0° | 圆周最短角差 |
| ~~LSE σθ~~ | `lse_spectrum[1]` | — | **本轮不计算**（见 §3.6，为提速 10× 关闭；消息字段仍留占位） |
| ~~dir_lse θ~~ | `/wave/dir_lse` | — | **关闭该模块**：与 `LSE θ` 同源同解，重复统计 |
| **双峰周期** | `lse_spectrum[8]` / `[9]`、`params_tp_dual` | `Tp_wind/Tp_swell` | 秒差 + 命中率(\|Δ\|≤1 s) |
| **探针阵列 θ** | `probe_dir[0]` | 45.0° | 圆周最短角差 |
| **梯度 θ** | `grad_dir[0]` | 45.0° | 圆周最短角差 **mod 180** |

真值定义（新增，`tools/wave_truth.py`）：

- `T13_area`：沿用现有 `dense_area_h13`（5×5 网格的空间中位序列 + 上跨零点 H1/3），与 R5.7/R5.8 完全一致，**不改动**，保证历史可比。
- `T_m0_area`（新）：5×5 网格上**逐点** 4·std(z(t)) 后取面积平均。理由：Hm0 / 4σ 是谱矩量，用"面积中位序列"会随方向展宽额外衰减（短峰衰减更多），逐点方差平均对谱型中立。
- `Tp_wind/Tp_swell`：解析 `tp_true(Hs)`；另用 `_gen_components.csv` 按周期聚类做交叉校验，两者不一致的格标 `TRUTH_CONFLICT`。
- **真值网格随几何走**：G1 用 `[-1,1]²`、`grid_n=5`（与既有分析器一致）；G2 用 `[-3,3]²`、`grid_n=5`（1.5 m 间距，对 λ≥20 m 足够）。真值网格边界不进统计表，只在报告头声明。

> 短峰口径只到"**主浪向**"这一层：不做方向展宽的定量反演，也不报 σ_θ。理由：短峰的 σ 是**输入条件**（我们已知 `dir_spread_deg=32.5`），不是待测量；本轮要回答的是"主浪向还准不准"。

### 2.5 LSE 谱法原理（通俗版）

**一句话**：把窗内所有点 $(t,x,y,z)$ 拿去拟合一个"斜着跑的波面"，哪个方向拟合得最好，哪个就是浪向；同一套拟合顺带给出谱和波高。

**为什么能同时拿到方向和波高**

海面上一列平面波写成

$$ z(x,y,t)=A\cos\!\big(\omega t-k(x\cos\theta+y\sin\theta)+\varphi\big) $$

深水波满足色散关系 $k=\omega^2/g$，所以**只要给定频率 ω 和方向 θ，波面的空间形状就完全确定了**，剩下的未知只有振幅 A 和相位 φ 两个。于是：

1. 取一个候选方向 θ，把所有观测点代进模型，对 $(a,b)$ 做**线性最小二乘**（有闭式解，不用迭代）；
2. 算出残差平方和 $\mathrm{RSS}(\theta)$；
3. 把 θ 从 0° 扫到 180°，$\mathrm{RSS}$ 最低的那个方向就是**主浪向**；
4. 在 θ 最优处把每个频率的振幅解出来 $e_j=(a_j^2+b_j^2)/2$，就得到**谱** $S(f)$。

**关键工程细节（决定精度和速度）**

| 细节 | 做法 | 为什么 |
|---|---|---|
| 频率网格 | 取 $\Delta f = 1/T$（T=窗长），不用对数网格 | 只有这个步长下 $\cos\omega t,\sin\omega t$ 在窗内**严格正交**；否则相邻频率共线，系数会互相"偷能量"、幅值爆炸 |
| 加权 | Hann 窗 + 解析窗功率增益 $1/U$ 归一 | 抑制两端截断泄漏；归一化是**解析的**，不引入经验系数 |
| 双峰 | 自适应带：先由 Hm0 估 $T_{p1}=5.1\sqrt{H_s}$ 定位风浪带，涌浪带取 $f_{p1}/2$，带内取峰 + 抛物线插值 | 双峰谱全带 argmax 会在两峰之间跳，必须分带报峰 |
| 方向求解 | θ 粗扫（3°/6°）→ 抛物线插值 → 黄金分割细化到 0.1° | 一维标量函数，三段式最省 |
| σ_θ | 跨 5 个子窗 bootstrap 重新扫 θ | **就是这一步吃掉 90% 时间**（见 §3.6） |

**为什么它慢，以及为什么可以砍**

方向那一层要为每个候选 θ 解一次最小二乘；σ_θ 又要在 5 个子窗里各重做一遍完整扫描。实测（本机，4 点/2×2 m/130 s 缓冲）：完整配置 **1750 ms/次**，关掉 σ_θ 后 **156–187 ms/次**，而主浪向/Hm0/Tp **完全不变**（45.00° / 0.956 m / 13.89 s）。既然本轮只要主浪向，σ_θ 就是纯粹的成本。

**它在本轮实验里怎么用**：G1 每 10 仿真秒出一次结果（`lse_spec_period=10`），分析窗 `[300,600] s` 内约 30 个点，取中位。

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
| 模块 | `lse_spec_enable=true`、**`dir_lse_enable=false`**（用户决定：与 `LSE θ` 重复）、`lse_spec_sigma_enable=false`（新增，见 §3.6）、`grad_dir_enable=true`、`zc_probe_dir_enable=true`（后两者仅作 N/A 证据） |
| 帧率 | 10 Hz |
| 缓冲 | `dir_lse_buf_max=30000`（4×10×130=5200 行，余量充足） |

> **必须同步修一处代码依赖**：`_dir_lse_buf` 目前只在 `dir_lse_enable=true` 时填充（`wave_reconstruction.py:1516`），而 `estimate_lse_spectrum` 正是从这个缓冲取数（`:1908`）。直接关 `dir_lse` 会让 LSE 谱**永远没有输入**。修法：缓冲填充条件改为 `if (self.dir_lse_enable or self.lse_spec_enable)`，只跳过 `estimate_dir_lse` 的调用与 `/wave/dir_lse` 的发布。这是本轮唯一的"改代码而非改参数"项。

**G2「阵列/梯度几何」**（用户 2026-11-05 指定）

| 项 | 值 |
|---|---|
| 生成视场 | **6×6 m**（`gen_length_x=6.0 x_offset=-3.0 width_y=6.0`） |
| 点数 | **36**（密度 1 点/m²） |
| 拟合域 | x,y ∈ [-3.1,3.1] |
| 探针 | **3×3，`zc_probe_radii=1.0`**；盒心留空由 `build_grid_centers` 自动生成（均匀撒点 ⇒ bbox≈[-3,3]² ⇒ 盒心 -2/0/+2，间距 2 m） |
| 每盒点数 | 圆盒半径 1 m ⇒ 面积 π≈3.14 m² ⇒ **约 3.1 点/帧**（9 盒覆盖 28 m²/36 m² ≈ 79%） |
| 模块 | `lse_spec_enable=false`、`dir_lse_enable=false`、`grad_dir_enable=true`、`grad_dir_nb_radius` 保持默认 1.5 m |
| 帧率 | 10 Hz |

**几何选择的物理依据（写进论文的"为什么这样测"）**

- 基线：`probe_dir` 的可测条件是 `τ = d·cosφ / c_p` 大于采样间隔。间距 2 m ⇒ h40（c_p=15.9 m/s）τ=0.126 s（10 Hz 下 **1.26 个样本**，靠抛物线亚样本插值细化）；h05（c_p=5.6 m/s）τ=0.36 s（**3.6 个样本**）。同时 2 m ≪ 0.45·λ_p（h05 门限 9 m），无卷绕风险。
- 梯度：1 点/m² + 邻域 1.5 m ⇒ 每点约 7 个邻居（R2.5 同密度下已验证 abs-mean 2.07°/2.52°）。
- 算力：G2 为 36 点/帧、LSE 关闭 ⇒ 远低于 R2.5（2500 点/帧 @10 Hz 正常）的负载，零丢帧裕度充足；**仍由先导实测确认**。
- G1 与 G2 **不跨几何合并**任何误差；长/短峰配对只在**同一几何内**做。

> **预注册风险**：间距 2 m 在 h40 下时滞只有 1.26 个样本，是本轮最可能退化的点。先导若显示 h40 的 `probe_dir` 有效解率 <80% 或误差 >10°，按序尝试：① 盒心显式设为 ±2.5（`zc_probe_radii` 同步提到 1.25，每盒覆盖 ~4.9 m² ≈ 5 点）；② 5×5 探针同 6×6 视场。任何改动都写回本表并全批重跑。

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

**短峰为什么只用 h40 + h05（回答"是否够"）**

够，理由三条：

1. 长/短峰的差异是**谱型效应**而非波高效应，两档已把 $\lambda_p$ 拉开 8 倍（h40：$T_{p1}$=10.2 s ⇒ λ_p≈162 m；h05：3.61 s ⇒ λ_p≈20 m），正好覆盖"阵列孔径远大于/可比于波长"两个极端；中间档落在两者之间，不产生新机制。
2. 两档同时是论文主表的两端（§4.1 的 h40/h05），配对差可直接写回已有表格。
3. 机时：每多一档 = G1 10 格 + G2 10 格 ≈ **0.9 h**。

**预注册扩展规则**：若 h40 与 h05 的配对差 $\Delta_{short-long}$ **符号相反**或量级差 >3 倍，说明存在非单调的 Hs 依赖，此时追加 h20（G1+G2 共 20 格）再定位转折点；若符号一致、量级同阶，则按"两档代表性"结题。

### 3.3 全链路控制（与 R5.8 一致，不重新发明）

双 master（11399 生成 / 11398 重建）+ 共享 T0 的 5× 快进时钟 + UDP 5020/5021；单格 90 s 预热 + 660 s 测量；分析窗 `[300, 600]` s（真值每隔 30 s 取一次配对点，共 10 个窗口，取中位）。

**新增逐格记录**（`rostopic echo -p`）：`lse_spectrum`、`lse_spec_calib`、`probe_dir`、`grad_dir`、`params_tp_dual`、`probe_grid`、`timing`（`dir_lse` 模块已关闭，不记录）；`series.csv` 与 `gen_components.csv` 仍由现有 CSV logger / echo 产出。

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
| LSE 够快 | 单次 p95 ≤0.4 s；发布间隔中位 ≈10 仿真秒 | 按 §3.6 的 C2→C3 继续降参后重跑 |
| 方向非退化 | `probe_dir`/`grad_dir` 有效解率 ≥ 80% | 标 `DIR_DEGENERATE`，作为"该几何不可用"的证据保留 |
| 真值自洽 | `T_m0_area` 与解析 Hs 差 ≤2%；双峰真值两条路径一致 | 标 `TRUTH_CONFLICT`，该格不进入统计 |

### 3.6 计算速度：达到 5× 加速的前提

**实测基准**（本机，离线直接调 `estimate_lse_spectrum`，4 点/2×2 m/130 s 缓冲 = 5200 行；每配置 3–5 次取 p50；**临时脚本，未入库**）：

| 配置 | 单次耗时 | 相对基线 | 主浪向 / Hm0 / Tp |
|---|---|---|---|
| 现状：σ_θ 开、θ 粗扫 3°、θ 用 5 Hz | **1750 ms** | 1.0× | 45.02° / 0.956 / 13.89 |
| σ_θ 关、粗扫 6°、θ 用 2 Hz | **156–187 ms** | **≈10×** | 45.00° / 0.956 / 13.89 |
| σ_θ 开、粗扫 6°、θ 用 2 Hz | 490 ms | 3.6× | 45.01° / 0.956 / 13.89 |
| 误在 G2 开 LSE（36 点×10 Hz，缓冲触顶 2 万行） | **8700 ms** | 0.2× | — |

结论：**耗时 90% 在 σ_θ 的跨窗 bootstrap**（5 个子窗各重做一次完整 θ 扫描，共 350+ 次最小二乘），而主浪向、Hm0、Tp 都不依赖它。

**四项措施（按收益排序）**

| 编号 | 措施 | 收益 | 风险 |
|---|---|---|---|
| **C1** | 关闭 `dir_lse` 计算（用户决定），并修 §3.1 的缓冲依赖 | 去掉一整条重复链路 | 必须同时改缓冲填充条件，否则 LSE 无输入 |
| **C2** | 新增 `lse_spec_sigma_enable`（默认 `true` 保兼容，本轮设 `false`） | **≈10×**（1750 → 160–190 ms） | `sigma_deg` 字段发 NaN；本轮不分析它 |
| **C3** | `lse_spec_scan_step_deg: 3 → 6`、`lse_spec_dir_decim_hz: 5 → 2` | 在 C2 之上再省 ~15%，且实测方向差 0.01–0.02° | 步长过大可能漏掉最近的局部极小；6° 配 ±9° 黄金细化已覆盖 |
| **C4** | G2 **保持 LSE 关闭**（36 点配置下开 LSE 是 8.7 s/次） | 避免灾难性塌陷 | 需在运行器里对 `geometry=G2` 硬断言 `lse=false` |

**时间预算（为什么这样够）**

- 5× 时钟下 `lse_spec_period=10` 仿真秒 = **2 墙钟秒**；单次 0.19 s ⇒ 占用 **9.5%**。
- 1× 下同样是 0.19 s / 10 s ⇒ **1.9%**。
- 硬门：单次 **p95 ≤ 0.4 s**（= 5× 下 20% 预算）。超过就先按 C2→C3 再砍参数，**不引入线程**（YAGNI：0.19 s 的阻塞不值得承担锁与竞态风险）。
- 若将来确实需要 σ_θ（0.49 s/次，5× 下 24%），仍可用；但要重新验证一遍零丢帧。

**验收**：先导与每格都记 `timing.csv` 的 `total_ms` 分布 + `lse_spectrum` 相邻发布间隔；间隔中位应 ≈10 仿真秒（×5 换算），p95 ≤ 15 仿真秒。

---

## 4 组件与接口

| 组件 | 类型 | 职责 |
|---|---|---|
| `src/chapter10_tutorials/src/wave_reconstruction.py` | **改代码** | ① 缓冲填充条件改为 `dir_lse_enable or lse_spec_enable`；② `dir_lse_enable=false` 时跳过 `estimate_dir_lse` 与 `/wave/dir_lse` 发布，但保留 LSE 谱链路 |
| `src/chapter10_tutorials/src/wave_reconstruction_method_lse_spec.py` | **改代码** | 新增 `sigma_enable` 参数（默认 `True` 保兼容）；`False` 时跳过跨窗 bootstrap，`sigma_deg` 置 NaN |
| `tools/wave_truth.py` | 新（纯函数） | `T13_area`、`T_m0_area`、`circular_diff`、`true_dual_peaks`、`components_from_csv` |
| `tools/test_wave_truth.py` | 新 | 合成单色波/双向短峰波真值恢复（解析可算的用例） |
| `src/chapter10_tutorials/scripts/run_round5_9_matrix.sh` | 新（plan 驱动） | 读 plan CSV，逐格跑双 master + 5× 时钟 + 生成 + 评估栈 + 7 路 echo，写 manifest；对 `geometry=G2` 硬断言 `lse=false` |
| `src/chapter10_tutorials/scripts/plans/r59_pilot.csv` 等 | 新 | 阶段矩阵即数据，改实验不改脚本 |
| `tools/analyze_round5_9_crosscrest.py` | 新 | B9：跨谱型×几何×口径表 + 配对差 CI + 有效解率 |
| `tools/analyze_round5_7_spatial_ablation.py` | 扩展 | 加 `--cells`（h40/h30/h20/h10）与 `--calibers`（zc/4sigma/sig/hm0），复用 `wave_truth` |
| `tools/test_analyze_round5_9_crosscrest.py` | 新 | 固定误差→结论映射（含圆周差、有效解率） |
| `tools/test_analyze_round5_7_spatial_ablation.py` | 扩展 | 新口径的 CI 与配对差断言 |

**plan CSV 列**：`tag,geometry,cell,hs,dir_spread_deg,dir_n_sub,rate,variant,seed,lse,sigma,notes`（`dir_lse` 列移除；`lse`/`sigma` 只允许 G1 为 `true`，G2 必须 `false`/`false`）

**manifest 列**：`prefix,tag,geometry,cell,crest,rate,variant,seed,rows_series,rows_lse,rows_probe_dir,rows_grad_dir,timing_mean_ms,frames_expected,frames_done,status`

**数据流**：plan → runner（逐格）→ `wave_eval/<prefix>_*.csv` + manifest → analyzers（stdout 表）→ 论文 §4.8 表 10/11 + 缺口清单 + 证据链。

---

## 5 先导验证（Phase 0，必须先做）

4 格 × 120 s 测量（含 90 s 预热，约 5–8 min 墙钟），只为回答 5 个问题：

1. **G2 算力**：36 点/帧 @10 Hz 的 `total_ms` 是否 < 50 ms（零丢帧）？
2. **G2 方向可用性**：`probe_dir` 与 `grad_dir` 是否给出接近 45° 的非退化结果（长峰 h40 应先通过）？**特别关注 h40 的 2 m 基线（1.26 个样本）**。
3. **G1 LSE 可用性**：4 点/2×2 m 下 `lse_spectrum` 是否有解、长峰 h40 的 Hm0 是否落在 +3~+6%（R3.8 经验值）？
4. **G1 LSE 速度**：关 σ 后单次是否 ≤0.19 s、发布间隔是否 ≈10 仿真秒（验证 §3.6 的离线结论在真实链路里成立）？
5. **短峰是否立刻失效**：短峰 G1 的 LSE 主浪向是否已经明显偏（>10°）？——若如此，这本身就是要写进论文的结论，不算失败。

**回退预案**（先导不通过时，按序尝试并记录）：

- G2 方向退化 → 显式盒心 ±2.5（`zc_probe_radii` 提到 1.25）→ 5×5 探针；
- G2 算力超预算 → 降帧率到 5 Hz（36 点配置不太可能需要）；
- G1 LSE 无解或太慢 → `lse_spec_window_sec` 提到 240 s（仅在 `LSE_THIN` 时）、`scan_step_deg` 再放到 10°、`dir_decim_hz` 降到 1 Hz。

先导结论与最终几何参数**写回本 spec 的 §3.1 表格**后再进入 P1。

---

## 6 验收标准（本轮"完成"的定义）

1. **G1 长峰复现**：h40/h05 长峰的 LSE Hm0 误差落在 R3.8 实测区间（+3.2~+6.3%）附近，θ ≤2°。做不到 ⇒ 先查配置漂移，本轮不得出结论。
2. **短峰有数**：表 10 中 `LSE Hm0 / Tp_wind / Tp_swell / LSE 主浪向 / probe 主浪向 / grad 主浪向` 六格全部有实测值（数值或"该几何下失效 + 失效率"）。
3. **跨谱型配对差**：给出 `Δ = e_short − e_long` 的均值与 95% CI（每几何、每 Hs、每口径）。
4. **A1**：h40/h10（± h30/h20）每口径 `ē ± CI` 表；`stable_pass` 判定；预注册扩样规则执行记录。
5. **可复现**：manifest 格数与 plan 一致，失败格 < 5% 且全部有 `status` 归因。
6. **论文同步**：§4.8 表 10 填格 + 新增"跨谱型配对差"表；缺口清单 B9 状态更新（关闭或写明剩余边界）；证据链 C9 更新。

---

## 7 风险与对策

| 风险 | 影响 | 对策 |
|---|---|---|
| 只关 `dir_lse_enable` 会连带切断 LSE 谱的输入缓冲 | LSE 完全无输出，整轮空跑 | §3.1 的缓冲解耦改动 + 单元回归测试（关 dir_lse 后 `lse_spectrum` 仍产出） |
| 短峰下 LSE 模型（单方向 + 逐频幅值）系统性低估能量 | Hm0 偏差大，看起来像"实现错误" | 这正是要量化的结论；同时输出 `lse_spec_calib k` 与 `rss_norm` 作为"模型失配"证据，并与长峰对照 |
| G2 盒内只有约 3.1 点/帧 ⇒ 探针序列偶发空帧 | ZC/互相关的样本缺口 | 并发门 1 点；先导打印 `n_used/n_total` 与空帧率，>10% 则把半径提到 1.25 |
| h40 的 2 m 基线只有 1.26 个样本 | `probe_dir` 在 h40 退化 | 预注册回退：盒心 ±2.5 → 5×5 探针（见 §3.1 注） |
| 关 σ_θ 后若有人误以为 σ 是"方向展宽真值" | 结论误读 | 消息字段发 NaN；论文与缺口清单明确"σ 未测，展宽是输入条件" |
| 误在 G2 开 LSE（36 点×10 Hz ⇒ 8.7 s/次） | 处理链塌陷、整批作废 | 运行器对 `geometry=G2` 硬断言 `lse=false`；plan 校验 |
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

1. **代码改动（先测后写）**：① 缓冲填充条件解耦；② `lse_spec_sigma_enable`。回归测试要覆盖"`dir_lse_enable=false` 时 `lse_spectrum` 仍产出""`sigma_enable=false` 时耗时下降且 `dir/hm0/tp` 不变（允许 0.05° 容差）"。
2. `wave_truth.py` + 单测（先测后写）
3. 运行器 `run_round5_9_matrix.sh` + plan CSV（含逐格自检、G2 硬断言、manifest）
4. **P0 先导** 4 格 → 回填 §3.1 → 冻结几何与参数
5. P1（B9-G1）→ `analyze_round5_9_crosscrest.py`（可用先导数据驱动开发）
6. P2（B9-G2）
7. P3（A1-w1）→ 扩展 `analyze_round5_7_spatial_ablation.py`
8. 论文/缺口清单/证据链同步
9. P4（A1-w2）视机时与结论需要再定

依赖关系：1 → 2 → 3 → 4；5 与 6 只依赖 4；7 只依赖 3；8 依赖 5/6/7。

---

## 10 产物清单

- `wave_eval/r59_*_manifest.csv` 及约 124 格的 `_series/_lse_spectrum/_lse_spec_calib/_probe_dir/_grad_dir/_params_tp_dual/_probe_grid/_timing/_gen_components.csv`
- 代码改动：`wave_reconstruction.py`（缓冲解耦）、`wave_reconstruction_method_lse_spec.py`（`sigma_enable`）及其回归测试
- `tools/wave_truth.py`、`tools/analyze_round5_9_crosscrest.py` 及其单测
- 分析输出：`/tmp/r59_*_report.txt`（表格快照）
- 论文：`波浪要素五类估计口径精度评估_论文.md` §4.8 表 10 填格 + 新增跨谱型配对差表
- 缺口清单：B9 状态、A1 状态
- 证据链：C9
