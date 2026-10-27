# 当前计划：奖励函数精简（Iteration-based）

## 执行规则

1. 按照 `current_plan.md` 持续运行，直到当前计划全部完成；不因单次阶段性完成而停止整个计划。
2. `current_status.md` 必须持续更新时间进度条与步骤状态，确保当前进展、剩余时间和下一步动作可直接读取。
3. `history_record.md` 只允许追加新实验记录，不修改既有历史条目；若需修正，使用新增说明条目而不是回写覆盖。
4. 运行计划过程中产生的脚本、日志、结果汇总、阶段性说明等文件，统一归入 `wave_eval/docs/experiment_docs/` 或其下级子目录，不再分散写入其他重复文档目录。

## 总体策略

reward_fn 经过 v5-v35 迭代后积累了 ~32 个项，其中大量项的 λ 在所有生产运行中均为 0，或被其他项覆盖。新阶段通过**渐进 ablation** 精简到最小有效集合。

精简原则：
1. **Iteration 1（当前）**：只删除在所有生产运行中 λ=0 且无历史启用记录的项（无需 ablation 实验，直接删）
2. **Iteration 2**：对仍处于 λ>0 的候选冗余项逐组 ablation（先 λ→0 验证，再删代码）
3. **代码精简**：每轮 ablation 验证通过后，从代码中物理删除确认无用的项

### 什么是渐进 ablation

**Ablation**（消融）指将某个奖励项的权重置零或直接删除，观察策略是否仍能收敛到同等结果。"渐进"的含义是：每轮只消融一组紧密相关的项，通过验证运行确认这组项确实冗余后，才推进到下一组。

**每轮流程**：
1. **确定候选组**：选择语义相近、功能重叠度高的一批项
2. **λ→0（软消融）**：修改 runner 脚本，将这组项的 λ 置 0，但暂不删代码
3. **对比验证运行**：跑 48 ep（probe 12 ep 快速看趋势，confirm 48 ep 严格验收）
4. **验收判据**：winner 不变 + 关键指标（RMSE P50/P90、shape_corr、overlap_min）不劣化
5. **代码删除**：验收 PASS 后，从代码中物理删除该组项（不可逆，需先备份）
6. **进入下轮**：重新确认 baselines，选下一组候选

**与"一次全删"的区别**：若同时消融多组功能不同的项，一旦失败无法定位是哪组导致的。渐进消融每轮故障范围可控，失败时直接 rollback 该组配置即可。

---

## Iteration 1 详细内容

### 已删除项（λ 在生产中均为 0）

| 项 | 删除理由 |
|---|---|
| `reward_overlap_amplitude/shape/pointwise/worst`（4 项） | 所有生产脚本显式设为 0.00 |
| `reward_anomaly_gap/rmse/p90abs`（基础 3 项） | 默认 0，无历史启用记录 |
| `reward_anomaly_high` | 默认 0，被 trigger_high 覆盖 |
| `reward_anomaly_low_tail_smooth` | 默认 0，与 low_tail 高度重叠 |
| `reward_high_rebound` | 默认 0，极少触发 |
| `reward_branch_anchor_hard` | 生产中显式设为 0.00 |
| `reward_branch_anchor_worst_hard` | 生产中显式设为 0.00 |
| `reward_worst_std_ratio_min_hard` | 生产中显式设为 0.00 |
| `reward_pointwise_mean_rmse_gap_hard` | 生产中显式设为 0.00 |

同时删除：`overlap_reward_component`、`relative_improvement_score`、`load_overlap_reference_metrics`、`update_overlap_reference_metrics` 函数，`OVERLAP_LAYER_KEYS` 常量，及 23 个相关 argparse 参数。

### 保留项（Iteration 1 后完整集合）

| 项 | λ（典型值） | 说明 |
|---|---|---|
| `reward_main` | α=1.0, β=0.35 | 核心 RMSE |
| `reward_penalty` | λ=0.5 | 抖动/行数守护 |
| `reward_gap` | 0.10 | 尾部 spread |
| `reward_p90` | 0.10 | P90 阈值 |
| `reward_p95_rmse` | 0.60 | P95 RMSE 尾部 |
| `reward_p95_p90abs` | 0.60 | P95 绝对误差 |
| `reward_case_worst` | 0.90 | 最差 case 地板 |
| `reward_case_spread` | 0.50 | case 间方差 |
| `reward_trigger_case` | 0.80 | trigger rate |
| `reward_trigger_high` | 1.20 | high trigger |
| `reward_anomaly_low_start` | 0~0.60 | low 起始段 |
| `reward_anomaly_low_tail` | 0~0.90 | low 末段 |
| `reward_shape_corr_hard` | 0.90 | shape 硬地板 |
| `reward_shape_corr_tail_hard` | 1.60 | shape 尾部 |
| `reward_pointwise_p90_ratio_hard` | 0.80 | p90 ratio 上限 |
| `reward_pointwise_p90_ratio_excess_mean_hard` | 1.10 | 均值 p90 超限 |
| `reward_overlap_min_hard` | 0.35 | overlap 最小值地板 |
| `reward_worst_std_ratio_max_hard` | 0.25 | std ratio 上限 |

---

## Iteration 2（进行中）：候选 ablation 组

**当前执行**：组A-sub（gap+p90，2026-05-17）

| 组 | 候选删除项 | λ 置零参数 | 状态 |
|---|---|---|---|
| 组A：尾部冗余 | gap, p90, p95_p90abs, case_spread | — | ❌ FAIL：High winner k1.05→k1.00，p95_rmse+0.003，ROLLBACK |
| 组A-sub：低权重子集 | gap(0.10), p90(0.10) | `--lambda-gap 0.0 --lambda-p90 0.0` | ❌ FAIL：Mid winner k1.00→k1.05，High winner k1.05→k1.00，ROLLBACK |
| **组B**：hard floor 冗余 | shape_corr_tail_hard, p90_ratio_excess_mean_hard | `--lambda-shape-corr-tail-hard 0.0 --lambda-pointwise-p90-ratio-excess-mean-hard 0.0` | 🔄 probe 进行中 |
| 组C：std ratio | worst_std_ratio_max_hard | `--lambda-worst-std-ratio-max-hard 0.0` | ⏳ 待组B完成 |

**Group A 结论**：gap/p90/p95_p90abs/case_spread 全部不可消融，k1.00/k1.05 决策边界需要完整 reward 组合支撑。

**当前 Runner**：`wave_eval/docs/experiment_docs/iter2_groupB_runner.sh`

---

## 验证标准（每轮）

- `online acceptance = PASS`，`rollback_next_sum = 0`
- `tail60_p50_mean` 不劣于当前 baseline
- `trigger_cases` 不升高
- `shape_corr`、`overlap_min` 守住校准后阈值（见下节）

---

## Hard 阈值校准说明（shape_corr / overlap_min）

**结论：v33 默认阈值在 Phase B v2 修复后已过时，Iteration 1 验证运行时须覆盖。**

代码当前默认值（沿用 v33，runner 脚本未覆盖）：`shape_corr_hard_thresh = 0.80`，`overlap_min_hard_thresh = 0.68`。
Phase B v2 修复 warm-up clamp bug 后，报告明确记录重校准结论：

> *"overlap_min_hard: 0.68 → 0.45，shape_corr_hard: 0.80 → 0.62"*

### Winner 运行实测数据（planB_v2_best_ep_comparison）

| 海况 | min_overlap_score | overlap p10 | corr p10 | corr p50 |
|---|---|---|---|---|
| Low  `w50_k1.00_o1.00` | **0.707** | 0.733 | 0.475 | 0.738 |
| Mid  `w50_k1.00_o1.10` | **0.559** | 0.740 | 0.688 | 0.875 |
| High `w40_k1.05_o1.10` | **0.551** | 0.694 | 0.540 | 0.859 |

老阈值 0.68 会在 mid/high winner（min_overlap 0.55）上频繁触发惩罚；老阈值 0.80 会在 low winner（corr p10=0.475）上约 10~30% 的帧触发惩罚，方向错误。

### 建议更新值

| 参数 | 当前默认 | 建议更新 | 依据 |
|---|---|---|---|
| `--overlap-min-hard-thresh` | 0.68 | **0.45** | 报告重校准 + winner 实测 min 0.55 |
| `--shape-corr-hard-thresh` | 0.80 | **0.62** | 报告重校准 + winner p10 corr 0.47~0.69 |

**执行方式**：在 runner 脚本加入这两个参数即可，无需改代码默认值（待验证通过后再同步更新默认值）。
