# R3.8 实现计划：分带峰位插值 + 鲁棒扫描 + 计算优化

spec：`2026-10-24-round38-band-interp-design.md`

## Task 1 模块（lse_spec.py）
1. `_parab_tp(f, e, mask, df)` 内部函数
2. tp_sw/tp_wd/tp_sw_a/tp_wd_a 改插值版
3. Stage A 两段式扫描（粗扫半降采样 + 细化全块），节 9 自测（θ 差 ≤0.05° + 耗时）
4. 节 8 自测（插值 |e| ≤ 0.5 bin）

## Task 2 鲁棒扫描（postprocess_round3_8_robust.py）
- tp_ratio {1.5,1.75,2.0,2.5} × Hs {2,1,0.5}；单峰 × Hs {4,1}；hw 子集 {1.2,1.5}
- 判定输出 = S3

## Task 3 编排派生 run_round3_8_band_interp.sh（r38_ 前缀）

## Task 4 运行 5 格（~75 min 含每格预热）→ 后处理 postprocess_round3_8_lsespec.py

## Task 5 结题报告 + 记忆

成功标准 = spec §2 S1–S5。
