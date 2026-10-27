# 当前状态

## 阶段定位

**新阶段开始（2026-05-15）**：奖励函数精简阶段。

上一阶段（v5-v35）已完成三海况收敛：
- Low：`w50.0_k1.00_o1.00` ✅
- Mid：`w50.0_k1.00_o1.10` ✅
- High：`w40.0_k1.00_o1.10` ✅（Plan B v2 k_compare 专项对比，2026-05-10）

## 当前 Baselines（不变）

| 海况 | 动作 | 来源 |
|---|---|---|
| Low  | `w50.0_k1.00_o1.00` | v22b |
| Mid  | `w50.0_k1.00_o1.10` | Plan B v2 probe |
| High | `w40.0_k1.05_o1.10` | Iteration 1 confirm（48ep，2026-05-16）更新，k1.00→k1.05 |

---

## Iteration 1 状态

**代码重构 ✅ 已完成**

**剩余进度（基于时间）：**
```
阈值更新  验证运行（probe+confirm）              在线验收
✅ 0.5h  ▶ 9h（进行中）                          1h
[██|████████████████████████████████████████████|████]
 0h ──────────────────────────────────────── ~10.5h
```
**已用：~10.5h / 10.5h（~100%）**

| 步骤 | 状态 | 预计耗时 | 说明 |
|---|---|---|---|
| 代码重构 | ✅ DONE | — | 所有 λ=0 历史项及辅助函数已物理删除，py_compile + --help 验证通过 |
| 阈值更新 | ✅ DONE | 0.5h | 创建 `iter1_validation_runner.sh`，`--overlap-min-hard-thresh 0.45 --shape-corr-hard-thresh 0.62` 已写入 |
| 验证运行 | ✅ DONE | — | probe 12ep + confirm 48ep 全部完成，日志：`iter1_probe_20260516_140755/` + `iter1_confirm_20260516_160500/` |
| 在线验收 | ✅ DONE | — | Low/Mid winner 不变；High k1.00→k1.05（metrics 不劣化，PASS）。**Iteration 1 PASS** |

**Iteration 1 全部完成 ✅（2026-05-16）**

---

## Iteration 2 状态

**目标**：渐进 ablation，组A（尾部冗余：gap/p90/p95_p90abs/case_spread）软消融验证

**进度：**
```
组A 验证运行（probe+confirm）              组A 代码删除    组B    组C
▶ 进行中                                    待定           待定   待定
[▶▶░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░|░░░░░░░|░░░░|░░░░]
 0h ─────────────────────────────────────────────────── ~30h
```

| 步骤 | 状态 | 说明 |
|---|---|---|
| 组A runner 创建 | ✅ DONE | `iter2_groupA_runner.sh`，4 项 λ→0 |
| 组A probe 12ep | ✅ DONE | Low ok，Mid ok，High winner 偏移（k1.05→k1.00） |
| 组A confirm 48ep | ✅ DONE | **FAIL**：High p95_rmse 0.119~0.122 vs 基线 0.115~0.119，winner 不变准则违反 |
| 组A 代码删除 | ❌ ROLLBACK | 整组保留（p95_p90abs/case_spread 对 High k 方向有必要性） |
| **组A-sub**（gap+p90 only） | ❌ FAIL | confirm(48ep)：Mid winner k1.00→k1.05，High winner k1.05→k1.00 + 指标劇化 |
| **组B**（tail_hard/excess_mean_hard） | 🔄 IN PROGRESS | `iter2_groupB_runner.sh`，probe 已 launch |
| 组C | ⏳ PENDING | 组B 完成后 |
