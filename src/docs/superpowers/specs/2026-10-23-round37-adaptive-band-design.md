# R3.7 设计：双带边界自适应 + 分带值发布（周期量全档可用）

- 日期：2026-10-23
- 前置：R3.6 结题报告 §6 遗留 1/2/6；合成验证 `r36_lseband_syn.csv`（带内 ≤1.1 s、失配即败）
- 状态：设计完成，待实现

## 1. 问题

R3.6 定论：lse 分带 argmax 在"真峰落带内"时 ≤1.1 s（df=1/300 极限），但**固定带边界
（涌浪 0.035–0.070 Hz / 风浪 0.070–0.30 Hz）与 Hs 依赖真值失配**——生成器 `tp_auto=True`
使 Tp1=5.1√Hs 随 Hs 变：Hs≤1 时 Tp2=10.2/7.2 s 落出涌浪带（14.3–28.6 s），Hs≤2 时风浪峰
绝对能量弱、argmax 被带边泄漏捕获。**带定义问题，非算法缺陷**。另有：分带值
`tp_swell_s/tp_wind_s` 已由模块返回但 8 字段消息未含；h40/h30 的 4σ 参考缺失致 k/4σ/ZC
口径整格缺失。

## 2. 目标与成功标准

| # | 标准 | 度量 |
|---|---|---|
| S1 | 合成验证：自适应带 5 档双 Tp 全命中 | \|e\| ≤ 1.5 s（df 极限内），10/10 |
| S2 | 在线 5 格：tp_wind_a / tp_swell_a 全档命中 | \|e\| ≤ 1.5 s 或 ≤2 bin |
| S3 | 不回退：Hm0 / θ / Tm01 与 R3.6 一致 | ±5% / ±0.05° / ±3% |
| S4 | h40/h30 的 4σ 参考出现 | k 可计算（5/5 格） |
| S5 | Foxglove 面板 norm 话题显示正常 | 人工目视（运维项） |

## 3. 改动设计

### 3.1 模块 `wave_reconstruction_method_lse_spec.py`

- 新增参数：`tp_ratio=2.0`、`band_halfwidth=1.35`、`band_adaptive=True`；
- 自适应带（两步法）：第一遍全带谱 → `tp1_est = 5.1·sqrt(hm0_m)`（tp_auto 经验，
  Hm0≈Hs；clamp Hs∈[0.3, 5]）→ `fp1=1/tp1_est`、`fp2=fp1/tp_ratio` →
  风浪带 `[fp1/1.35, fp1·1.35]`、涌浪带 `[fp2/1.35, fp2·1.35]`（clamp 到
  [fmin, fmin..fmax]；**两带重叠时回退固定带**，记 `band_used`）；
- 同时输出固定带值（对照）：`tp_swell_fix/tp_wind_fix`；自适应值 `tp_swell_a/tp_wind_a`；
- `tp_s`（全带单值）保持不变（前向兼容）；
- `__main__` 自测增 2 节：自适应带 5 档恢复 ±df；单峰谱回退不崩。

### 3.2 节点 `wave_reconstruction.py`

- `/wave/lse_spectrum` 消息 8 → **10 字段**：前 8 位不动（兼容），追加
  `tp_wind_a, tp_swell_a`；label 同步；rosparam `~lse_spec_tp_ratio/…_band_halfwidth/…_band_adaptive`；
- k 交叉校验逻辑不变。

### 3.3 编排 `run_round3_7_adaptive_band.sh`（从 R3.6 派生）

- `r37_` 前缀；`lse_spec_window_sec=300`；新增 3 个 rosparam；
- **轮首预热 90 s**（h40 格前 processor 空跑不录制，让 4σ 参考链路建立）——对应 S4；
- 5 格 Hs 4/3/2/1/0.5 @45°，converge 300 s + measure 300 s（同 R3.6）；
- 记录器 15 路不变（lse_spectrum 同话题扩字段）；
- 结尾打印 Foxglove 验证提示（S5 人工项）。

### 3.4 合成验证扩展 `postprocess_round3_7_lseband_syn.py`

- 从 R3.6 `lseband_syn` 派生：同 5 档 × 2 种子，调用新模块 → 自适应带 vs 固定带 vs
  真值（Tp1/Tp2 解析）对照表 + 命中率。

### 3.5 后处理 `postprocess_round3_7_lsespec.py`

- 从 R3.6 `lsespec` 派生：`tp_wind_a/tp_swell_a` 列；双 Tp 全档命中率；k 列（预期 5/5）。

## 4. 风险与对策

| 风险 | 对策 |
|---|---|
| 首遍 Hm0 冷启动偏差 → tp1_est 偏 | 带半宽 1.35 足够宽 + tp1_est clamp + 重叠回退固定带 |
| 未来单峰谱误分带 | 两带重叠检测 → 回退；`band_used` 字段留痕 |
| numpy 1.17 / 无 scipy | 仅用现有 np API |
| 8→10 字段破坏旧解析 | 前 8 位不动，追加式扩展 |

## 5. 非目标（留 R3.8+）

分带 θ / σ_θ 多窗 bootstrap（低信噪方向专题）；`_design` 矩阵共享计算优化；分量级方向。
