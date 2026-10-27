# wave_reconstruction_method_sig 模块说明

## 1. 算法定位
SIG（Significant Wave Height）是时间域统计链路，用于直接从原始点云估计有义波高，作为频域方法之外的稳健参考。

## 2. 当前实现口径（重要）
当前代码采用“全帧 + 全点云”方案：

1. 不再使用“每秒点数最多帧”给 SIG 做输入，SIG 使用所有帧。
2. 不再使用体素化探针与网格插值，直接使用每帧所有点云 `z` 值。
3. 潮位：每帧先取 `z` 均值，10 分钟窗口内再取均值。
4. 幅值：每帧计算 `|z - 单帧均值|`，5 分钟窗口内取有义幅值。
5. 有义波高：`Hs_sig = 2 * A_sig`。
6. 时间戳按秒离散，窗口按 1 秒步进滑动。

## 3. 核心公式

1. 单帧均值：`z_mean_frame = mean(z_i)`
2. 潮位（10 分钟）：`tide = mean(z_mean_frame in tide window)`
3. 单帧点幅值：`a_i = abs(z_i - z_mean_frame)`
4. 有义幅值（5 分钟）：`A_sig = mean(top frac amplitudes in amp window)`
5. 有义波高：`Hs_sig = 2 * A_sig`

## 4. 详细流程（逐步）

1. 输入检查
   若当前帧点云为空，直接返回，不更新窗口。

2. 计算单帧统计
   从当前帧所有点提取 `z`，得到：
   `z_mean_frame = mean(z)`
   `amps_frame = abs(z - z_mean_frame)`

3. 更新潮位窗口（10 分钟）
   将 `(t_sec, z_mean_frame)` 写入 `tide_series`。
   裁掉 `t_sec < now - tide_window_sec` 的样本。
   对窗口中所有单帧均值取平均，得到 `tide`。

4. 更新幅值窗口（5 分钟）
   将 `(t_sec, amps_frame)` 写入 `amp_series`。
   裁掉 `t_sec < now - sig_window_sec` 的样本。
   将窗口内所有帧的幅值拼接为一维数组 `amp_vals`。

5. 计算有义幅值与波高
   对 `amp_vals` 降序排列，取前 `ceil(sig_top_fraction * N)` 个求均值，得到 `A_sig`。
   计算 `Hs_sig = 2 * A_sig`。

6. 发布
   发布到 `/wave/params_sig`：`[Hs_sig, A_sig, tide, n_points]`。

## 5. 参数影响图（调参方向）

```mermaid
flowchart TB
    Zmean["frame mean: mean(z)"]
    Amp["amp per point: |z - frame_mean|"]
    Asig["A_sig: top-fraction mean in 5-min window"]
    Hs["Hs_sig = 2 * A_sig"]
    Tide["tide: mean(frame_mean in 10-min window)"]

    Zmean --> Amp --> Asig --> Hs
    Zmean --> Tide

    P1["sig_top_fraction: up -> Hs down, down -> Hs up"]
    P2["sig_window_sec: up -> smoother/slower, down -> faster/noisier"]
    P3["tide_window_sec: up -> tide smoother, down -> tide more adaptive"]
    P4["sig_publish_period: up -> slower output cadence, down -> faster output cadence"]

    P1 --> Asig
    P2 --> Asig
    P3 --> Tide
    P4 --> Hs
```

## 6. 参数影响速查表

| 参数 | 变大时影响 | 变小时影响 | 说明 |
|---|---|---|---|
| `sig_top_fraction` | `Hs` 常见下降 | `Hs` 常见上升 | Top 集合变宽会拉低均值 |
| `sig_window_sec` | 更平滑、更慢 | 更敏捷、更抖 | 主要影响动态响应 |
| `tide_window_sec` | 潮位更稳 | 潮位更跟随 | 影响 `|z-z_mean|` 的基准稳定性 |
| `sig_publish_period` | 输出频率降低 | 输出频率升高 | 不改变窗口内统计本质 |

## 7. 推荐默认参数组（保守/灵敏/抗噪）

| 参数 | 保守（稳） | 灵敏（快） | 抗噪（脏数据） |
|---|---:|---:|---:|
| `tide_window_sec` | `600.0` | `420.0` | `600.0` |
| `sig_window_sec` | `300.0` | `120.0` | `300.0` |
| `sig_top_fraction` | `0.40` | `0.22` | `0.33` |
| `sig_publish_period` | `1.0` | `0.5` | `1.0` |

### 7.1 选型建议

1. 保守（稳）
   适合长期监测和稳态显示，峰值响应更保守。

2. 灵敏（快）
   适合快速跟踪海况变化，代价是结果抖动更明显。

3. 抗噪（脏数据）
   适合回波污染较多时，优先稳定输出。

### 7.2 快速切换示例（launch 参数）

```xml
<!-- 灵敏（快）示例 -->
<param name="tide_window_sec" value="420.0" />
<param name="sig_window_sec" value="120.0" />
<param name="sig_top_fraction" value="0.22" />
<param name="sig_publish_period" value="0.5" />
```

## 8. 兼容保留但当前不参与核心计算的参数

以下参数为兼容旧接口保留，当前全点云算法中基本不影响结果：

1. `sig_probe_mode`
2. `sig_probe_step`
3. `sig_voxel_size`
4. `sig_max_probes`
5. `sig_probe_use_grid`
6. `sig_probe_use_gaussian`
7. `sig_fusion_mode`
8. `sig_fusion_weight`
9. `sig_probe_radius`
10. `sig_probe_sigma`
11. `sig_probe_min_points`
12. `sig_clip_low_pct`
13. `sig_clip_high_pct`
14. `sig_frame_stat`
15. `sig_trim_ratio`
16. `sig_outlier_method`
17. `sig_outlier_k`

## 9. 输出

1. 话题：`/wave/params_sig`
2. 字段：`[Hs_sig, A_sig, tide, n_points]`

## 10. 代码位置

1. `src/chapter10_tutorials/src/wave_reconstruction_method_sig.py`
2. `src/chapter10_tutorials/src/wave_reconstruction.py`
