# wave_reconstruction_method_zc 模块说明

## 1. 算法定位

ZC（Zero-Crossing）是当前工程中的时间域波参估计链路，输入为每帧原始点云，输出为：

- `Hs_h13`：零上跨定义下的显著波高（最高 1/3 单波波高均值）
- `Tp`：由平均零上跨周期乘以系数得到的谱峰周期近似值（`Tp = k_tp * mean(T_i)`）
- `Hm0_spec`：谱定义有义波高，基于一侧功率谱积分计算，`Hm0_spec = 4 * sqrt(m0)`
- `n_waves`：当前融合结果对应的窗口内有效单波数
- `valid_probes`：通过门控并参与融合的有效探针个数

发布话题：`/wave/params_zc`，字段顺序：`[Hs_h13_m, Tp_s, Hm0_spec_m, n_waves, valid_probes]`。

诊断话题：`/wave/zc_probe_diagnostics`，字段顺序：`[probe_x_m, probe_y_m, samples, probe_idx, valid_probes, n_waves, fused_h13_m, fused_hm0_m]`。

- `probe_x_m/probe_y_m`：当前被选中探针中心坐标
- `samples`：该探针滑窗内样本数
- `probe_idx`：当前被选中探针索引（从 0 开始）
- `valid_probes`：当前参与融合的探针数量
- `n_waves`：代表探针对应的有效波数
- `fused_h13_m/fused_hm0_m`：当前短窗平滑后的融合输出

此外，节点内部还维护一组 ZC 诊断状态，用于调试自适应逻辑：

- `min_waves_base`：配置给定的基础最小波数
- `min_waves_required`：自适应计算后实际采用的最小波数阈值
- `min_waves_adaptive`：是否启用自适应最小波数
- `fusion_mode_used`：本次融合实际采用的模式
- `fusion_rel_spread`：探针间 `Hs_h13` 相对离散度，用于驱动自适应融合

## 2. 入口与调用关系

ZC 核心函数在：

- `src/chapter10_tutorials/src/wave_reconstruction_method_zc.py`

主节点调用在：

- `src/chapter10_tutorials/src/wave_reconstruction.py`

调用模式分两种：

- `zc_use_all_frames=true`（默认）：每帧点云都更新 ZC 序列
- `zc_use_all_frames=false`：仅在“最佳帧”路径上更新

发布节流由 `zc_publish_period` 控制（默认 `1.0` 秒）。

## 3. 详细流程（与代码一致）

整体流程可以概括为：

```mermaid
flowchart TD
S[每帧原始点云] --> F[有限值过滤与可选平面去趋势]
F --> P[解析或自动生成多探针中心]
P --> U[逐探针提取当帧代表水位并更新时间序列]
U --> B{自动探针本帧是否全部失败}
B -- 是 --> R[峰值测线或全局值兜底补样]
B -- 否 --> W[直接进入滑窗维护]
R --> W[对每条探针序列做滑窗截断]
W --> M[逐探针计算 H1/3 Tp Hm0_spec n_waves]
M --> G{是否通过最小波数门控}
G -- 否 --> N[返回 None 不发布]
G -- 是 --> A[自适应或固定方式融合多探针结果]
A --> H[对 H1/3 与 Hm0 做短窗中值平滑]
H --> O[发布 /wave/params_zc 与诊断信息]
```

### 3.1 数据预检查与有限值过滤

输入 `points` 必须非空且至少包含 `x,y,z` 三列；随后对 `z` 做 `isfinite` 过滤。

若过滤后无有效点，直接返回 `None`。

### 3.2 可选去趋势（平面拟合）

当 `detrend=true` 时，在当前帧原始点云上拟合平面：

`z = a*x + b*y + c`

并执行残差化：

`z <- z - (a*x + b*y + c)`

用途：减弱传感器姿态/场景倾斜导致的基线漂移。

### 3.3 构造每帧代表水位 `z_rep`

当前实现中，每个探针独立维护自己的代表水位时间序列；窗口统计完成后，再在探针层做门控和融合。

#### A) 多探针集合

通过参数配置多个探针中心 `zc_probe_centers=[[x1,y1],[x2,y2],...]`，每个中心依次尝试半径 `zc_probe_radii`。

每个中心首次满足点数 `>= zc_probe_min_points` 的半径即采用，得到该探针当帧代表值（`zc_series_mode=mean/median`）。

每个探针的时间序列分别维护；探针间不在单帧做空间平均，而是在窗口末端做稳健融合。

当 `zc_probe_centers` 为空时，自动退化为旧逻辑：

- 自动生成一组多探针中心，而不是单中心：中心点 + x/y 正负方向四个偏置点
- 默认半径 `[0.5, 1.0]`
- 最小点数阈值 `4`

自动中心默认由点云 `20/50/80` 分位位置构造，并在首次生成后缓存到 `zc_series["auto_centers"]`，后续帧复用，避免时间序列中心漂移。

#### B) 峰值测线兜底（仅自动探针模式且本帧全部探针失败时）

分别按 `y`（列）与 `x`（行）分箱，统计每个 bin 的 `std(z)`，寻找起伏最大测线。

- `zc_line_axis=col`：强制按列
- `zc_line_axis=row`：强制按行
- `zc_line_axis=auto`：在列/行峰值标准差中择优

得到测线后，兜底值取该测线上的 `mean` 或 `median`，并只补到第一个探针序列中，避免整帧完全断样。

#### C) 全局兜底（仅自动探针模式）

若前两种都不可用，`z_rep` 取全局 `z` 的 `mean` 或 `median`。

### 3.4 滑动时间窗维护与主探针选择

对每条探针序列执行滑窗维护，并在维护后选择样本数最多的探针序列进入后续计算。

- `t_now` 来源于消息时间戳 `stamp.to_sec()`
- 窗口长度：`win = max(5.0, zc_window_sec)`
- 对每条探针序列删除 `t < t_now - win` 的历史样本
- 记录滑窗后样本数最多的探针作为“当前代表探针”

若代表探针样本少于 `8`，返回 `None`（样本不足不估计）。

这里的“代表探针”主要用于诊断输出；最终发布值不再只依赖该探针，而是来自通过门控后的多探针融合结果。

### 3.5 单探针窗口内预处理：去均值 + 可选平滑

对窗口序列做去均值：

`z_d = z_arr - mean(z_arr)`

当 `zc_smooth_window >= 3` 时启用中值平滑：

- 若窗口为偶数会自动 `+1` 成奇数
- 采用边界复制 `edge` 填充
- 逐点中值滤波，抑制噪声伪过零

### 3.6 零上跨检测与插值

扫描相邻点，寻找 `z_d[k] < 0` 且 `z_d[k+1] >= 0` 的上跨事件。

对每个上跨用线性插值得到过零时刻：

`tc = t_k + alpha * (t_{k+1} - t_k)`

`alpha = (-z_k) / (z_{k+1} - z_k + 1e-12)`

若上跨次数少于 `2`，返回 `None`。

### 3.7 单探针指标提取

设上跨对应区间索引为 `indices`，计算：

- 周期候选：`T_i = tc_{i+1} - tc_i`
- 区间波高：`H_i = max(seg_i) - min(seg_i)`

其中 `seg_i` 为两个上跨之间的 `z_d` 子序列。

过滤条件：

- `T_i` 必须满足 `zc_min_period <= T_i <= zc_max_period`
- `H_i > 0`

若有效 `H_i` 或 `T_i` 为空，返回 `None`。

在每个探针上，最终形成四元指标：

- `Hs_h13`：有效单波波高降序后，取前 `1/3` 均值
- `Tp`：`zc_tp_mean_coeff * mean(valid T_i)`
- `Hm0_spec`：对一侧谱密度在波浪频带内积分得到 `m0`，再由 `4 * sqrt(m0)` 计算
- `n_waves`：通过周期门限筛选后的有效单波个数

### 3.8 自适应最小波数门控

当前版本不再固定使用 `zc_min_waves` 作为绝对门槛，而是支持按海况和窗口可观测波数动态调整。

基础逻辑：

- 基础门槛为 `base_min_waves = max(1, zc_min_waves)`
- 若 `zc_min_waves_adaptive=false`，直接使用基础门槛
- 若 `zc_min_waves_adaptive=true`，则根据探针集合统计值动态计算

自适应计算依据：

- `tp_med`：所有有效探针 `Tp` 的中位数
- `hm0_med`：所有有效探针 `Hm0_spec` 的中位数
- `waves_available = zc_window_sec / tp_med`：窗口理论可观测波数
- `waves_cap = floor(0.85 * waves_available)`：不让门槛超过可观测波数的 `85%`

海况调节策略：

- `Hm0_spec >= 2.0 m`：门槛乘以 `0.70`
- `1.5 m <= Hm0_spec < 2.0 m`：门槛乘以 `0.80`
- `1.0 m <= Hm0_spec < 1.5 m`：门槛乘以 `0.90`
- `0.6 m <= Hm0_spec < 1.0 m`：门槛保持 `1.00`
- `Hm0_spec < 0.6 m`：门槛乘以 `1.15`

最终实际门槛：

- 不低于 `3`
- 不高于 `waves_cap`

只有 `n_waves >= min_waves_required` 的探针，才会进入后续融合。

### 3.9 多探针自适应融合

通过门控后的探针集合不再固定采用单一融合方式，而是根据探针间离散度自动选择。

权重定义：

- `weight_i = max(1, samples_i) * max(1, n_waves_i)`

离散度定义：

- `rel_spread = std(Hs_h13_i) / mean(abs(Hs_h13_i))`

融合策略：

- 当有效探针数 `>= 4` 且 `rel_spread <= 0.10`：采用 `weighted_mean`
- 当有效探针数 `>= 3` 且 `rel_spread <= 0.22`：采用 `trimmed_mean`
- 其他情况：采用 `median`

其中：

- `weighted_mean` 更偏向样本长、有效波多的探针
- `trimmed_mean` 在中等离散时兼顾平滑性与抗异常值
- `median` 在离散较大时优先保证稳健性

融合同时作用于：

- `Hs_h13`
- `Tp`
- `Hm0_spec`
- `n_waves`

本次实际采用的模式会记录到 `fusion_mode_used`。

### 3.10 短窗平滑与发布输出

显著波高与周期定义：

- `Hs_h13 = mean(top 1/3 of H_i)`
- `Tp = zc_tp_mean_coeff * mean(valid T_i)`

在完成多探针融合后：

- `Hs_h13` 与 `Hm0_spec` 会分别进入一个短窗中值滤波器
- 滤波窗口为 `zc_hs_median_window`
- 若配置为偶数，会自动加一转成奇数长度

最终发布数据：

- `msg.data[0] = Hs_h13`
- `msg.data[1] = Tp`
- `msg.data[2] = Hm0_spec`
- `msg.data[3] = round(n_waves_fused)`
- `msg.data[4] = valid_probes`

因此当前 ZC 节点同时提供了时间域有义波高、谱定义代理有义波高、周期以及融合质量信息。

## 4. 关键参数（默认值）

来自 `wave_reconstruction.py`：

- `zc_window_sec=600.0`：统计时间窗长度（秒）
- `zc_min_period=2.0`：最小周期阈值（秒），同时用于谱峰搜索上限频率 `1/zc_min_period`
- `zc_max_period=20.0`：最大周期阈值（秒），同时用于谱峰搜索下限频率 `1/zc_max_period`
- `zc_smooth_window=3`：中值平滑窗口
- `zc_tp_mean_coeff=1.2`：`Tp` 由平均零上跨周期乘以该系数得到
- `zc_probe_centers=[]`：多探针中心列表，空表示自动生成多探针中心
- `zc_probe_radii=[0.5,1.0]`：每个中心尝试的半径序列
- `zc_probe_min_points=4`：单探针最小点数阈值
- `zc_use_peak_line=true`：探针失败时启用峰值测线
- `zc_line_axis=auto`：测线选择策略（`row/col/auto`）
- `zc_series_mode=median`：代表水位统计方式（`mean/median`）
- `zc_min_waves=20`：基础最小有效波数阈值
- `zc_min_waves_adaptive=true`：是否按海况与窗口可观测波数自适应调整最小波数
- `zc_fusion_mode=adaptive`：多探针融合方式，可取 `adaptive/auto/median/mean/trimmed_mean/weighted_mean`
- `zc_trim_ratio=0.2`：截尾均值比例；自适应进入截尾模式时会约束到 `0.10~0.35`
- `zc_hs_median_window=3`：融合后 `Hs_h13/Hm0_spec` 短窗中值平滑窗口
- `zc_use_all_frames=true`：是否每帧更新
- `zc_publish_period=1.0`：发布节流周期（秒）

## 5. 结果解读与工程注意事项

- `Hs_h13` 是时间域零上跨定义，不等同于严格谱积分得到的 `Hm0`；在规则波或窄带工况中，两者可能存在系统性差异。
- `Hm0_spec` 是谱积分定义量，较基于方差的代理量更接近标准海浪谱定义，但仍受窗口长度、重采样和频带限制影响。
- 自适应 `zc_min_waves` 的目的，是避免长周期恶劣海况下因为固定门槛过高而长期无输出。
- 自适应融合的目的，是在探针一致时提高平滑性，在探针分歧变大时保持稳健性。
- `Hs_h13` 对代表序列质量敏感：探针位置、分箱有效点数、平滑窗口都会影响结果。
- 窗口越长越稳定，但瞬态响应越慢。
- `zc_min_period/zc_max_period` 过窄会误删有效波，过宽会引入噪声跨越。
- 当评估模式设为 `eval_mode=sig` 且 `est_topic=/wave/params_zc` 时，评估器通常使用：
- `msg.data[0]` 作为时间域 `H1/3` 估计值
- `msg.data[2]` 作为谱定义代理有义波高估计值

因此在做评估或画图时，需要明确当前比较的是 `H1/3` 还是 `Hm0_spec`。

## 6. 参数推荐值

以下给出一套可直接起跑的推荐值，目标是在大多数不规则波工况下兼顾稳定性与响应速度。

| 参数 | 推荐值 | 说明 |
|---|---:|---|
| `zc_window_sec` | `600` | 统计稳定性优先，适合在线评估和离线对比 |
| `zc_min_period` | `2.0` | 剔除过短噪声伪波 |
| `zc_max_period` | `20.0` | 覆盖常见中长周期海况 |
| `zc_smooth_window` | `3` | 轻度抑制高频抖动，避免过度平滑 |
| `zc_tp_mean_coeff` | `1.2` | 把平均零上跨周期映射到谱峰周期的经验系数 |
| `zc_probe_radii` | `[0.5, 1.0]` | 先局部后放宽，平衡局地性和可用样本 |
| `zc_probe_min_points` | `4` | 保证单探针代表值不至于过稀疏 |
| `zc_series_mode` | `median` | 对离群点更稳健 |
| `zc_min_waves` | `20` | 作为基础门槛，由自适应逻辑再修正 |
| `zc_min_waves_adaptive` | `true` | 建议默认开启 |
| `zc_fusion_mode` | `adaptive` | 建议默认开启 |
| `zc_trim_ratio` | `0.2` | 自适应进入截尾均值时的基础比例 |
| `zc_hs_median_window` | `3` | 输出短窗稳态滤波 |

如果你更关注实时性（而非最稳结果），可以先做两项调整：

- 把 `zc_window_sec` 从 `600` 下调到 `300~420`
- 把 `zc_hs_median_window` 从 `3` 下调到 `1~3`

## 7. 不同海况调参建议

### 7.1 平稳海况（低波高、短到中周期）

典型特征：`Hm0` 较小，探针间离散度低，序列较平顺。

推荐范围：

- `zc_window_sec=300~480`
- `zc_min_period=1.5~2.0`
- `zc_max_period=12~16`
- `zc_min_waves=18~24`，`zc_min_waves_adaptive=true`
- `zc_fusion_mode=adaptive`（通常会落到 `weighted_mean` 或 `trimmed_mean`）
- `zc_hs_median_window=3~5`

调参目标：降低随机抖动，提升长期均值精度。

### 7.2 中等海况（中等波高、周期分布较宽）

典型特征：探针间有一定差异，但仍保持较好一致性。

推荐范围：

- `zc_window_sec=480~720`
- `zc_min_period=2.0`
- `zc_max_period=18~22`
- `zc_min_waves=16~22`，`zc_min_waves_adaptive=true`
- `zc_fusion_mode=adaptive`
- `zc_trim_ratio=0.15~0.25`
- `zc_hs_median_window=3`

调参目标：在稳定性和跟踪速度之间取平衡。

### 7.3 恶劣海况（高波高、长周期或方向分散强）

典型特征：探针离散度明显上升，局部异常更常见，且有效波数增长较慢。

推荐范围：

- `zc_window_sec=600~900`
- `zc_min_period=2.0~2.5`
- `zc_max_period=20~26`
- `zc_min_waves=12~18`，`zc_min_waves_adaptive=true`
- `zc_fusion_mode=adaptive`（多半回落到 `median`）
- `zc_trim_ratio=0.20~0.30`
- `zc_hs_median_window=5`
- `zc_probe_radii` 可扩展为 `[0.5, 1.0, 1.5]`

调参目标：优先保证可用输出与鲁棒性，接受一定响应滞后。

### 7.4 快速排障建议（按现象反推参数）

- 现象：长时间无输出
- 建议：确认 `zc_min_waves_adaptive=true`，并把 `zc_min_waves` 下调到 `12~16` 或上调 `zc_window_sec`
- 现象：`Hs_h13` 抖动大
- 建议：上调 `zc_hs_median_window` 到 `5`，并检查 `zc_series_mode=median`
- 现象：响应过慢
- 建议：下调 `zc_window_sec` 到 `300~480`，并把 `zc_hs_median_window` 调到 `1~3`
- 现象：`Tp` 明显偏离主周期
- 建议：收窄 `zc_min_period/zc_max_period` 到目标周期附近，减少带外峰值干扰
- 现象：多探针差异很大
- 建议：保持 `zc_fusion_mode=adaptive`，必要时临时强制 `median` 并复核探针覆盖范围

## 8. 代码位置

- 核心算法：`src/chapter10_tutorials/src/wave_reconstruction_method_zc.py`
- 主节点调用：`src/chapter10_tutorials/src/wave_reconstruction.py`
- 评估节点：`src/chapter10_tutorials/src/wave_reconstruction_eval.py`
- CSV/绘图：`src/chapter10_tutorials/src/wave_reconstruction_csv_logger.py`
