# 波面上方噪点去噪验证：P0 与校准结论

日期：2026-11-07

## 结论

已启动并完成传输 P0、clean 残差校准、独立 clean holdout，以及短阈值/支持度扫描。**14 格筛查未启动**：在当前 LSE shadow 分类器上，没有找到同时满足 clean 假阳性率不高于 1% 且对注入高位噪点具有可用召回的阈值/支持度组合。继续长批次会产生大量不能支持去噪结论的数据，因此在此停止。

这些结果仅代表本地仿真配置（Hs=2.0 m、方向 45°、6×6 m、每帧 36 个波面点），不代表真实 LiDAR 或真实海况的普适性能。

## 传输与标签 P0

初始短测 `above_noise_p0_20261107_175551` 的 clean 与 isolated 条件逐帧对齐；clustered 有 1 条 truth-only 边界诊断帧，因此 analyzer 按 gate 将该格的定量 recall/FPR 标为无效。此后 runner 将 recorder 提前到 warmup 前，并以 manifest 的共同 `measurement_start_sec` 裁剪所有 topic。

新版 runner 的 P0 repeat `above_noise_p0repeat_20261107_185400` 与 q99 P0 `above_noise_p0q99_20261107_185719` 均满足：clean、K=12 isolated、K=12 clustered 各 100/100 帧匹配；点数分别为 36、48、48；bad point/noise-count 均为 0。head-K/UDP 标签链路在这些短测中通过。

## Clean 校准与独立 holdout

Age 45 s 配置的两个 calibration seeds（106、107）和独立 residual holdout seed（108）各记录 600 个测量帧、21,600 点；frame alignment 全部 600/600，model-valid 帧比例均为 100%。UNKNOWN 点率分别为 18.09%、15.29%、16.62%。

按 model-valid 同帧 scores 校准：

| Score tail target | Frozen threshold | Seed 108 residual holdout FPR | 结果 |
|---:|---:|---:|---|
| 1%（q99） | 12.498569 sigma | 0.7639% | 通过 residual-score gate |
| 0.1%（q99.9） | 14.202600 sigma | 0.0324% | 通过 residual-score gate |

残差分数门通过不等于点级 classifier 门通过；两者分别报告。

## 点级分类器验证

clean FPR 按全体已知波面点计算，UNKNOWN 单独计数，不视作正确分类。短测结果：

| 条件 | clean FPR | K=12 isolated recall | K=12 clustered recall | 说明 |
|---|---:|---:|---:|---|
| 初始 3 sigma、support=2 | P0 clean 10.09% | P0 45.21% | P0 64.39%* | `*` clustered 有 unmatched truth 帧，按 alignment gate 不作有效定量结论 |
| 14.202600 sigma、support=2 | 0% | 0.83% | 0% | 100 帧/格短 P0；召回过低 |
| 12.498569 sigma、support=2 | 0% | 0% | 0% | 100 帧/格短 P0；没有候选点 |
| 8 sigma、support=2 | 4.78% | 9.33% | 1.92% | clean FPR 超门槛 |
| 9 sigma、support=2 | 9.69% | 7.42% | 0% | clean FPR 超门槛 |
| 10 sigma、support=2 | 0% | 0% | 0% | 召回为零 |
| 14.202600 sigma、support=1 | 8.92% | 0% | 0% | 降低支持门槛并未改善召回，且 clean FPR 恶化 |

第三个独立 clean seed 109 在 q99 frozen threshold（12.498569 sigma）、age45、support=2 下得到：600/600 帧对齐，clean FPR 6.89%，UNKNOWN 点率 9.44%，model-valid 帧 100%。因此实际 classifier 的 ≤1% clean FPR gate 未通过。

阈值扫描呈非单调行为。诊断显示评分使用上一窗口的 candidate LSE 模型，而 candidate 模型又由 shadow 保留点更新；阈值会改变保留集，继而改变后续评分模型。故调阈值并非固定模型下的单变量检验。降低 `min_wave_support` 也没有带来召回改善。

## LSE 与数据口径

修复 analyzer 对 `rostopic echo -p` 中逗号分隔 MultiArray label 的解析后，seed104（age20、q99.9 候选阈值）测得 raw LSE 3 个、shadow LSE 2 个有效窗口；Hm0 中位相对误差分别约 +4.11% 和 +3.25%。这是短测诊断，不纳入去噪验收结论。

Invalid/stale 模型帧的 residual scores 不参与 clean 阈值标定；frame alignment 不完整时 analyzer 保留诊断计数，但 recall/FPR 与 layer survival 不给出定量值。

## 运行数据

- P0 初测：`wave_eval/above_noise_p0_20261107_175551_*`
- Age20 calibration/holdout：`wave_eval/above_noise_cal_20261107_180351_*`
- Seed104 frozen-threshold 验证：`wave_eval/above_noise_threshold_valid_20261107_182428_*`
- Age45 calibration/holdout：`wave_eval/above_noise_age45_20261107_183420_*`
- P0 repeat（q99.9、q99、support=1）：`wave_eval/above_noise_p0repeat_20261107_185400_*`、`wave_eval/above_noise_p0q99_20261107_185719_*`、`wave_eval/above_noise_p0support1_20261107_190105_*`
- 阈值扫描：`wave_eval/above_noise_q8_20261107_190502_*`、`wave_eval/above_noise_q10_20261107_190741_*`、`wave_eval/above_noise_q9_20261107_191543_*`
- Seed109 frozen-threshold P0：`wave_eval/above_noise_seed109_20261107_192234_*`

## 后续建议

不要继续执行 14 格筛查或声称当前分类器达到去噪目标。先将 threshold calibration 与模型评分解耦：使用固定的 raw-noisy 前窗模型做阈值校准/点级评估，同时保留 candidate shadow 模型作为独立对照；再预先定义 clustered 噪点最低召回目标，使用新的 calibration seeds 与独立 holdout 重做 P0。只有 clean classifier FPR ≤1%、有效模型比例与 UNKNOWN 率可接受、且 clustered/isolated 召回达到预设门槛后，才启动 14 格筛查。
