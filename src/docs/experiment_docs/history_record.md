# 实验记录（新阶段：奖励函数精简）

上一阶段完整记录见：`wave_eval/docs/experiment_docs_archive_20260515/history_record.md`

---

## 阶段背景

经过 v5-v35 迭代，三海况已全部收敛：
- Low：`w50.0_k1.00_o1.00`（v22b 验证）
- Mid：`w50.0_k1.00_o1.10`（Plan B v2 probe 更新）
- High：**`w40.0_k1.05_o1.10`**（Iteration 1 confirm 更新，2026-05-16；原 k1.00）

reward_fn 积累了 ~32 个项，其中大量项的 λ 在生产中均为 0。新阶段目标：精简奖励函数，通过渐进 ablation 减少到最小有效集合，使未来迭代更清晰、更快速。

---

## Iteration 1：删除 λ=0 历史项（2026-05-15）

### 目标
删除在所有生产运行（planB_v2_winner_probe_runner.sh 等）中 λ 均为 0 的项，以及它们的辅助函数和参数。

### 删除内容
- 4 个 overlap 四层项（amplitude/shape/pointwise/worst）及 `overlap_reward_component` 函数
- `relative_improvement_score` 辅助函数
- `load_overlap_reference_metrics` / `update_overlap_reference_metrics` 函数
- `OVERLAP_LAYER_KEYS` 常量
- `reward_anomaly_gap/rmse/p90abs`（基础 3 项）
- `reward_anomaly_high`
- `reward_anomaly_low_tail_smooth`
- `reward_high_rebound`
- `reward_branch_anchor_hard` / `reward_branch_anchor_worst_hard`
- `reward_worst_std_ratio_min_hard`
- `reward_pointwise_mean_rmse_gap_hard`
- 对应的 23 个 argparse 参数
- 对应的 overlap_reference_metrics 主循环代码

### 结果

**代码重构 DONE（2026-05-15）**：
- 通过 `refactor_reward_fn_v3.py` 一次性应用 43 处精确替换，全部 OK
- `python3 -m py_compile run_stfit_rl_mvp.py` 通过，`--help` 正确显示精简后的 23 个 lambda 参数
- 备份：`run_stfit_rl_mvp.py.bak_20260515`（原始文件，不可覆盖）

---

## Iteration 1：阈值更新 + 验证 probe 启动（2026-05-15）

### 阈值更新 DONE

- 创建 `wave_eval/docs/experiment_docs/iter1_validation_runner.sh`
- 相对 `planB_v2_winner_probe_runner.sh` 的变更：
  - **移除**已删除的 λ 参数：`--lambda-overlap-amplitude/shape/pointwise/worst`、`--lambda-branch-anchor-hard/worst-hard`、`--lambda-worst-std-ratio-min-hard`、`--lambda-pointwise-mean-rmse-gap-hard`
  - **新增** `--overlap-min-hard-thresh 0.45`（原 0.68，Phase B v2 重校准值）
  - **新增** `--shape-corr-hard-thresh 0.62`（原 0.80，Phase B v2 重校准值）
  - LOGDIR 改为 `wave_eval/docs/experiment_docs/iter1_probe_<TS>/`
  - 支持 probe（12ep）和 confirm（48ep）两种模式

### probe 运行已 launch

- 命令：`bash iter1_validation_runner.sh probe`（12ep × 3 海况）
- 日志目录：`wave_eval/docs/experiment_docs/iter1_probe_20260516_140755/`

### probe 结果（12ep，2026-05-16）

| 海况 | probe best | 预期 winner | 状态 |
|---|---|---|---|
| Low  | `w50.0_k1.00_o1.00` | `w50.0_k1.00_o1.00` | ✅ 确认一致，ep7 后稳定 |
| Mid  | `w50.0_k1.00_o1.10`（ep12 逆转） | `w50.0_k1.00_o1.10` | ⚠️ 胶着（ep7-11 走 k1.05），需 confirm |
| High | `w40.0_k1.05_o1.10`（末段漂移） | `w40.0_k1.00_o1.10` | ⚠️ k1.05 逐渐占优，需 confirm 定论 |

关键观察：High 海况的 k1.00 与 k1.05 之间 reward 差距极小（~0.01），12ep 噪声无法区分；Mid 同样。confirm 48ep 是必要的。

### confirm 运行已 launch

- 命令：`bash iter1_validation_runner.sh confirm`（48ep × 3 海况）
- 日志目录：`wave_eval/docs/experiment_docs/iter1_confirm_20260516_160500/`

### confirm 结果 + 在线验收 DONE（2026-05-16）

| 海况 | confirm(48ep) winner | tail60_risk(ep40+) | p95_rmse(ep40+) | 验收结果 |
|---|---|---|---|---|
| Low  | `w50.0_k1.00_o1.00` | 0.066~0.071 | 0.078~0.079 | ✅ PASS，winner 不变 |
| Mid  | `w50.0_k1.00_o1.10` | 0.042~0.044 | 0.053~0.060 | ✅ PASS，winner 不变 |
| High | **`w40.0_k1.05_o1.10`** | 0.112~0.114 | 0.115~0.119 | ✅ PASS+更新：k1.00→k1.05 |

High 分析：k1.05_o1.10 在 ep32 后稳定占优（k1.00 的 p95_rmse 0.120~0.122 vs k1.05 的 0.115~0.119）。精简后代码揭示 k1.05 更优，性能不劣化，PASS。

shape_corr 和 overlap_min 均未触发 hard penalty（reward 在 -0.2～-0.4 范围，远未达到 λ 惩罚级别），新阈值（0.45/0.62）运作正常。

### ✅ Iteration 1 DONE（2026-05-16）

**更新后 Baselines：**
- Low:  `w50.0_k1.00_o1.00`（不变）
- Mid:  `w50.0_k1.00_o1.10`（不变）
- High: **`w40.0_k1.05_o1.10`**（k1.00→k1.05，Iteration 1 confirm 更新）

---

## Iteration 2：组A 软消融——尾部冗余项（2026-05-17）

### 目标
将 4 个"尾部冗余"奖励项的 λ 置零，验证 winner 不变 + 关键指标不劣化：
- `reward_gap`（λ=0.10 → 0.0）
- `reward_p90`（λ=0.10 → 0.0）
- `reward_p95_p90abs`（λ=0.60 → 0.0）
- `reward_case_spread`（λ=0.50 → 0.0）

Runner：`wave_eval/docs/experiment_docs/iter2_groupA_runner.sh`

### probe 运行已 launch（2026-05-17）

- 命令：`bash iter2_groupA_runner.sh probe`（12ep × 3 海况）
- 日志：`iter2_groupA_probe_20260517_134827/`

### confirm 运行 + 验收结果（2026-05-17）

- 命令：`bash iter2_groupA_runner.sh confirm`（48ep × 3 海况）
- 日志：`iter2_groupA_confirm_20260517_154359/`

| 海况 | confirm best | Iter1 baseline | tail60(ep40+) | p95_rmse(ep40+) | 结果 |
|---|---|---|---|---|---|
| Low  | `w50.0_k1.00_o1.00` | k1.00_o1.00 | 0.062~0.071 | 0.078~0.079 | ✅ PASS |
| Mid  | `w50.0_k1.00_o1.10` | k1.00_o1.10 | 0.042~0.044 | 0.052~0.059 | ✅ PASS |
| High | `w40.0_k1.00_o1.10` | **k1.05_o1.10** | 0.112~0.115 | **0.119~0.122** | ❌ FAIL |

**组A FAIL 原因**：`p95_p90abs`(λ=0.60) 对 High 海况的 k 参数选择有引导作用；置零后 winner 从 k1.05→k1.00，p95_rmse 劣化 +0.003（0.117→0.120）。Low/Mid 不受影响说明该项主要作用于 high 海况的频谱精度方向。

**ROLLBACK**：组A 全部 4 项保持原 λ（gap=0.10, p90=0.10, p95_p90abs=0.60, case_spread=0.50）。

---

## Iteration 2：组A-sub 软消融（gap+p90，2026-05-17）

### 目标
从组A中剥离低权重两项单独验证（p95_p90abs 和 case_spread 已证明不可删除）：
- `reward_gap`（λ=0.10 → 0.0）
- `reward_p90`（λ=0.10 → 0.0）

Runner：`wave_eval/docs/experiment_docs/iter2_groupAsub_runner.sh`

### probe 运行结果（2026-05-17/18）

| 海况 | probe best(ep=12) | 预期 baseline | 状态 |
|---|---|---|---|
| Low | `w50.0_k1.05_o1.00` | k1.00_o1.00 | ⚠️（探索噪声，ep=12 早期） |
| Mid | `w50.0_k1.00_o1.10` | k1.00_o1.10 | ✅ |
| High | `w40.0_k1.00_o1.10` | k1.05_o1.10 | ⚠️（同 Group A 失败模式） |

### confirm 运行 + 验收结果（2026-05-18）

日志：`iter2_groupAsub_confirm_20260518_011951/`

| 海况 | confirm best(ep40+) | Iter1 baseline | tail60 | p95_rmse | 结果 |
|---|---|---|---|---|---|
| Low  | `w50.0_k1.00_o1.00` | k1.00_o1.00 | 0.067~0.072 | 0.078~0.080 | ✅ PASS |
| Mid  | `w50.0_k1.05_o1.10` | **k1.00_o1.10** | 0.037~0.041 | 0.060~0.069 | ❌ FAIL（winner 变化） |
| High | `w40.0_k1.00_o1.10` | **k1.05_o1.10** | 0.113~0.115 | 0.119~0.122 | ❌ FAIL（winner 变化 + 指标劣化） |

**组A-sub FAIL**：去掉仅 gap(0.10)+p90(0.10) 合计 0.20λ，仍造成 Mid 和 High winner 均变化。k1.00/k1.05 的决策边界极度依赖完整 reward 组合。

**结论（Group A 系列全部 FAIL）**：
- gap, p90, p95_p90abs, case_spread 全部不可消融
- 任何子集的移除都会改变 Mid 或 High 的 k 参数选择
- **ROLLBACK**：保留 Group A 全部 4 项，原 λ 不变

---

## Iteration 2：组B 软消融——hard 约束冗余项（2026-05-18）

### 目标
验证以下两个 hard 约束的冗余性（其主体约束已保留）：
- `shape_corr_tail_hard`（λ=1.60 → 0.0）：shape_corr_hard(0.90) 已保留，tail 变体是否多余
- `p90_ratio_excess_mean_hard`（λ=1.10 → 0.0）：p90_ratio_hard(0.80) 已保留，excess_mean 变体是否多余

Runner：`wave_eval/docs/experiment_docs/iter2_groupB_runner.sh`

### probe 运行已 launch（2026-05-18）
