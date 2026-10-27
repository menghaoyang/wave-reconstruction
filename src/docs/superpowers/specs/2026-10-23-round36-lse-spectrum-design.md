# R3.6 实验设计：`lse_spectrum` 一体化（方向 + Hm0 + Tp + Tm）+ 解析归一

- 日期：2026-10-23
- 状态：待用户终审
- 前序：R3.5 已实现 `dir_lse`（方向 0.005–0.83°，但 log 频率仓不可分辨 → 无法出幅值/能量）
- 本轮目标：把 LSE 升级为**方向相干的谱估计器**，一次性给出 θ / Hm0 / Tp / Tm01，并解决 R3.2–R3.5 反复出现的 **Tp 病态**问题

## 1. 目的

1. **一体化估计**：单次 LSE 同时输出方向与谱矩量（不是 4 个独立估计器分别跑）；
2. **消除 Hm0 偏置**：用**解析归一**（正交频率网格 + Hann 加权 + 窗功率增益补偿），不引入经验系数；
3. **Tp 脱离病态**：LSE 是模型拟合而非在周期图上取 argmax，Tp 误差应 ≤1 个频率仓（1/120 Hz）；
4. **计算提速**：分离式展开 + Gram 矩阵预计算，单次 <50 ms（现状 4.6 s），支撑 2 s 级更新；
5. **可部署标定**：以无偏的时域 4σ 为在线参考，监测谱口径偏差 $k$（不依赖真值）。

## 2. 算法定义（`wave_reconstruction_method_lse_spec.py`）

### 2.1 观测与降采样

- 回调侧缓冲原始 `(t,x,y,z)`（10 Hz）；
- 估计时降采样到 **1 Hz**：按 1 s 时窗做**块平均**（`x̄, ȳ, z̄` 逐块平均；时间取块中心）。块平均是抗混叠低通，对 Tp ≥ 3 s 无信息损失；
- 窗长 **T = 120 s** → 480 样本（120 块 × 4 点）。

### 2.2 正交频率网格与加权

- $df = 1/T$（严格正交），$f_j = f_{min} + j\,df$，$j=0..J-1$（0.03–0.50 Hz，J=57）；
- 深水色散 $k_j = (2\pi f_j)^2/g$；
- **Hann 加权（WLS）**：样本权 $w_i = 0.5[1-\cos(2\pi t_i/T)]$，等价于加权设计矩阵 $\tilde{\mathbf A} = \mathbf W^{1/2}\mathbf A$、$\tilde z = \mathbf W^{1/2} z$；
- **窗功率增益补偿**：$U = \frac1N\sum w_i^2$，能量按 $1/U$ 复原。

### 2.3 分离式展开 + Gram 预计算（提速核心）

基函数分解：
$$\cos(\omega t - ks)=\cos(\omega t)\cos(ks)+\sin(\omega t)\sin(ks)$$

- **每窗一次**（与 θ 无关）：$\cos(\omega_j t_i)$、$\sin(\omega_j t_i)$ 两个 $N\times J$ 矩阵；
- **每 θ 一次**：$s_i(\theta)=x_i\cos\theta+y_i\sin\theta$（$N$ 维），对每个 $j$ 求 $\cos(k_j s_i)$、$\sin(k_j s_i)$（$O(NJ)$ 次三角函数），与上面的 $\cos(\omega t)$ 矩阵用和角公式组合出相位基；
- **每 θ 一次**：设 $C_j,S_j$ 为第 $j$ 个频率的 $\cos/\sin$ 相位基列（$N$ 维）。构造 $\mathbf C=[C_1..C_J]$、$\mathbf S=[S_1..S_J]$，只需 6 个 Gram 型量：$\mathbf C^T\mathbf C$、$\mathbf S^T\mathbf S$、$\mathbf C^T\mathbf S$（各 $J\times J$），以及 $\mathbf C^T\tilde z$、$\mathbf S^T\tilde z$（$J$ 维）；
- 求解用正规方程（$2J\times 2J$ 分块，$J=57$）：$O(J^3)\approx 7\times10^5$ flop，远小于重新做 $N\times 2J$ 的 QR；
- 目标：单次估计（60 个粗扫 θ + 细化）< **50 ms**（验收断言）。

### 2.4 谱矩与输出

对最优 $\hat\theta$：
- 各 bin 方差贡献 $e_j=\tfrac12(a_j^2+b_j^2)$（WLS 解）；
- $m_0 = \frac{1}{U}\sum_j e_j$（解析归一；$U$ 为窗功率增益）；
- $H_{m0}=4\sqrt{m_0}$、$T_{m01}=m_0\big/\sum_j f_j e_j$、$T_p = 1/f_{\arg\max e_j}$（可选：抛物线插值细化峰位，输出 `Tp_interp`）；
- 方向不确定度 $\sigma_\theta$：**跨窗 bootstrap**（1 Hz 下子窗样本少，改用相邻 3 个重叠窗各自估计取标准差）；
- 拟合优度 `rss_norm`。

**输出** `/wave/lse_spectrum`（Float32MultiArray，label `dir_deg,sigma_deg,hm0_m,tp_s,tm01_s,rss_norm,n_samples,span_sec`）。

参数：`lse_spec_enable`、`lse_spec_window_sec=120`、`lse_spec_period=5`、`lse_spec_decim_hz=1.0`、`lse_spec_fmin=0.03`、`lse_spec_fmax=0.50`、`lse_spec_taper="hann"`、`lse_spec_scan_step_deg=3`、`lse_spec_golden_tol_deg=0.1`。

## 3. 在线交叉校验（真实海况可用）

- 每个估计窗同时取**时域 4σ**（`hs_4sigma_ts_m`，R3.4 已证 ≤0.7–1.8% 且与谱路径独立）；
- 计算 $k = H_{m0}^{lse} / H_{m0}^{4\sigma}$，发布 `/wave/lse_spec_calib`（Float32 = k）并维护滑动中位数；
- 告警门：$|k-1| > 0.10$ 持续 5 窗 → 日志告警（说明谱形异常或链路退化）；
- **不含经验系数**：k 仅用于诊断/告警，不参与估计。

## 4. 离线验证（上引擎前，全部要过）

| 检验 | 判据 |
|---|---|
| Hm0 无偏性（5 档 Hs，Ochi 双峰） | 解析归一后 \|误差\| ≤ **3%** |
| Tp 精度 | \|ΔTp\| ≤ **1 个 bin**（1/120 Hz → @10 s 峰约 0.84 s；@20 s 峰约 3.4 s） |
| Tm01 | \|误差\| ≤ 5% |
| θ 保持 | \|Δθ\| ≤ 0.2°（1 Hz × 120 s 档） |
| 提速 | 单次 < **50 ms**（`time.perf_counter` 断言） |
| 噪声拒绝 | rss_norm > 0.9 → invalid |
| 交叉校验自洽 | 合成数据上 $k$ 落在 1±0.05 |
| 消融：无 taper vs Hann | 记录 Hm0 偏差对比（证明 taper 必要性） |

## 5. R3.6 运行

- 完全复用 R3.5 实验配置（2×2/4 点/单探针/Hs 4→0.5/阈值=1/发布门 1/无积累/dir=45°）；
- 编排由 `run_round3_5_dir_lse.sh` 派生：前缀 `r36_*`、记录器 +2 路（`lse_spectrum`、`lse_spec_calib`）；
- 时长 ≈ 1 h；报告 `src/docs/report/20261023_round36_lse_spectrum/`。

## 6. 分析计划

1. **一体化对照表**：每格 [真值 Hs/Tp | dir_lse θ | lse_spectrum θ/Hm0/Tp/Tm01 | 时域4σ | k]；
2. **Tp 病态是否终结**（核心）：lse_spectrum Tp vs 现行 probe FFT Tp（R3.5 已现 7.0–13.5 s 乱跳）vs 真值；
3. **Hm0 三口径对照**：lse_spectrum / 集合谱 / 时域 4σ；
4. **λ_g 依赖延续**：θ 精度 vs 域内相位差（接 R3.5 曲线）；
5. **成功标准**：Hm0 ≤3%（≥3 档）、Tp 全部 ≤1 bin、Tm01 ≤5%、θ ≤0.2°、k ∈ [0.9,1.1]、单次 <50 ms。

## 7. 风险与对策

| 风险 | 对策 |
|---|---|
| 1 Hz 块平均丢失 10 Hz 相位信息（对 θ） | R3.5 实验 C 已测：1 Hz×120 s 的 θ 仍有 0.24°，可接受；若劣化超 0.2° 则保留 10 Hz 分支只用于 θ |
| 块平均与波面非线性（平均 4 点 × 10 帧） | 4 点同帧、块内 10 帧跨度 1 s ≪ Tp，等效于时间低通；用合成数据验证 |
| 正规方程条件数（J=57 共线） | 正交网格 + Hann 使 $\tilde{\mathbf A}^T\tilde{\mathbf A}$ 近对角（条件数 ~10²），可加 ridge 1e-9 兜底 |
| Hm0 泄漏残余 | 消融实验量化；若 >3% 则加段平均（Welch 2 段 50% 重叠） |
| Tp 峰位离散 | 抛物线插值输出 `Tp_interp`，并同时报原始 bin Tp 供对照 |

## 8. 非目标

- 不做分带 θ（异向双峰）——列为 R3.7 候选；
- 不改生成器/空白逻辑；不重跑 R3.4/R3.5 的结论。

## 附录 A（2026-10-23 执行期修订，用户确认）

离线验证发现单采样率不可行，改为**双采样率解耦**：

| 量 | 配置 | 依据 |
|---|---|---|
| **θ 与 σ_θ** | **5 Hz × 90 s**（帧抽取 1/2 → 450 样本；σ 用子窗 bootstrap K=5） | 用户指定；10 Hz 档已验证 0.005–0.83° |
| **Hm0 / Tp / Tm01 谱** | **1 Hz 帧抽取 × 120 s**（480 样本）+ df=1/T 正交网格 + Hann WLS + 解析归一 1/U | 离线实测 5 档 Hm0 ≤3%、k=1.027 |

**三条离线教训（已写入代码注释）**：
1. 降采样**必须按帧抽取**（每 1 s 保留 1 帧的**全部点**）；对 x/y/z 分别块平均会产生 (x̄≈0,ȳ≈0,z̄≈0) 的假样本，空间相位信息被抹平（θ 完全失效）；
2. 按行去重会把同帧 4 点削成 1 点（样本数少 4 倍，Hm0 爆至 +1378%）——须按**时间戳**去重；
3. 禁止用 `max(0, zz − coef·rhs)` 算 RSS（参数/观测接近时被裁成 0 → RSS 面塌平 → θ 恒定格点）；Stage A 直接复用 `dir_lse._design + lstsq`。

**Tp 定义**：改**双带报峰**——涌浪带（0.035–0.070 Hz）与风浪带（0.070–0.300 Hz）各报一个峰，另给 `tp_dominant`（全带最大 bin）。原因：双峰谱下全带 argmax 会在两峰间跳（实测 4.32 vs 9.0），是定义歧义而非估计误差。

**σ_θ**：5 Hz × 90 s 下子窗 bootstrap（K=5，每段 ~90 样本）有效；若某段 span <10 s 则跳过。

**耗时预算**：θ 5 Hz×90s ≈ 0.3 s + 子窗 bootstrap ≈ 0.2 s + 谱 1 Hz×120s ≈ 0.15 s ≈ **0.65 s/次**（10 s 节流 15× 余量）。
