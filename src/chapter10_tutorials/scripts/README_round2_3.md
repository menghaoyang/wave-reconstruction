# 第 2.3 轮连续实验定义

**状态**：已定义（脚本就绪，未运行）

## 轮次定位

第 2.1 / 2.2 轮分两轮运行以隔离跨段残波污染。本轮在两项性能修复落地后，
用**一次连续调度**完成十工况：

| 修复项 | 效果 |
|---|---|
| 中值滤波向量化（`as_strided` + 单次 `median`） | ZC 逐探针 859 ms → 207 ms |
| 零上跨向量化（`flatnonzero` + `reduceat`） | 该部分 53 ms → 9 ms（6.1×，结果逐位一致） |
| A 链瘦身（跳过 144 次逐探针 FFT，Hm0 取集合谱） | ZC 244~352 ms → 142~236 ms |
| 关闭 RViz 进程 | 让出 26% CPU |

合计：B 段帧率 **0.50 Hz → 2.90 Hz**；Hm0 误差 21~26% → **0.46%**。

## 实验配置

| 项 | 配置 |
|---|---|
| 生成端 | JONSWAP γ=3.3，N=10，等能量离散（`jonswap_equal_energy=true`），Tp = 5.1·√Hs |
| 波场 | 50×50 m，均匀采样 **3000 点/帧** @10 Hz，背波面保留 15%，x∈[1, 50] m |
| 海况 | **升海况顺序**：Hs=0.5 m × 5 向（5/45/90/135/175°）→ Hs=4.0 m × 5 向（同向序） |
| 段长 | 每段 600 s + 60 s 过渡；共 10×600 + 9×60 = **6540 s（109 分钟）** |
| 重建端 | 统一探针架构 12×12 = 144 探针（分位边界、半径 2 m）：零上跨（H1/3 / Hm0 / Tp / Tm，集合谱融入）、阵列测向（自适应基线 ≤ 0.45 λp）、Welch 集合谱；梯度张量浪向（对照） |
| 可视化 | Foxglove 7 面板（波浪谱 Plot / 周期 / 波向 / 波高 / 3D 单色点云 / 潮位 / 点数），ws://localhost:8765 |
| 性能开关 | `zc_probe_spec_enable=false`（A 链瘦身，默认）；`rviz_enable=false` |

### 顺序设计的理由

连续调度下 300 s 滑动窗必然跨段。旧轮「高海况→低海况」会使大波残留在小波段，
造成 ZC Hm0 误差高达 82%~492%；本轮改为**小波在前、大波在后**，跨段残波是
「0.5 m 残波混入 4.0 m 段」，相对量级可忽略，因而无需分轮即可规避污染。

## 运行方式

```bash
bash /home/ouc/catkin_ws/src/chapter10_tutorials/scripts/run_round2_3_continuous.sh
```

脚本要点：
- 实验 launch 内 `foxglove_enable:=false`（内置 nodelet 版曾在 2.1 轮崩溃中断实验），
  可视化由脚本 `ensure_bridge()` 检测并启动 **standalone bridge** 提供，互不干扰
- 数据前缀 `round23_<时间戳>`，落在 `/home/ouc/catkin_ws/wave_eval/`
- 额外记录 `/wave/probe_grid_spectrum`（谱）与 `/wave/reconstruction_timing`（B 段耗时）

## 分析注意事项

1. **稳态窗应取 SKIP ≥ 300 s**：A 链瘦身后集合谱需 120 s 窗，且 ZC 滑动窗为 300 s；
   常规 180 s 会在前段过早统计（Hm0 尚未可用）
2. 瘦身后 CSV 中 `base_hm0_spec_m`、`upper_env_hm0_spec_m`、`probe_hm0_sorted_*`
   为 NaN（逐探针谱诊断已停用）；Hm0 请读 `fused_hm0_spec_m`
3. 每段前 120 s Hm0 为 NaN 属预期（集合谱窗口未满）

## 产物

- 脚本：`scripts/run_round2_3_continuous.sh`
- 数据：`wave_eval/round23_<ts>_{series,samples,stats,zc_probe,probe_dir,probe_grid,grad_dir,params_sig,grid_stats,probe_grid_spectrum,timing}.csv`
