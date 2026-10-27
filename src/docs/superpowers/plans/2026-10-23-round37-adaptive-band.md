# R3.7 实现计划：双带边界自适应 + 分带值发布

对应 spec：`2026-10-23-round37-adaptive-band-design.md`

## Task 1：模块自适应带边界（lse_spec.py）
1. `estimate_lse_spectrum` 签名增 `tp_ratio=2.0, band_halfwidth=1.35, band_adaptive=True`
2. Stage B 出 `hm0` 后：`tp1_est=5.1·sqrt(clamp(hm0,0.3,5))` → fp1/fp2 → 自适应带；
   两带重叠（fp1·hw ≥ fp2/hw）→ 回退固定带，`band_used` 记录
3. 输出增：`tp_wind_a, tp_swell_a, tp_wind_fix, tp_swell_fix, band_used, tp1_est`
4. `__main__` 增 2 节自测（自适应 5 档 ±df；单峰回退）

## Task 2：节点集成（wave_reconstruction.py）
1. rosparam：`~lse_spec_tp_ratio / ~lse_spec_band_halfwidth / ~lse_spec_band_adaptive`
2. 消息 8→10 字段（尾部追加 tp_wind_a, tp_swell_a），label 同步

## Task 3：合成验证脚本（postprocess_round3_7_lseband_syn.py）
- 从 r36 lseband_syn 派生：自适应带/固定带/真值三列对照 + 命中率；跑通 = S1

## Task 4：编排脚本（run_round3_7_adaptive_band.sh）
- r37_ 前缀 + 3 rosparam + 轮首预热 90 s + Foxglove 提示

## Task 5：运行 5 格（~40 min）→ 数据核验（S2/S4）

## Task 6：后处理（postprocess_round3_7_lsespec.py）+ 结题报告 + 记忆

## 成功标准
spec §2 的 S1–S5。
