# wave_reconstruction_eval.launch 参数速查表

基于文件：`launch/wave_reconstruction_eval.launch`

以下按八种算法 README 顺序整理：
`fft -> grid -> mls -> spec_ls -> poisson -> neural -> sig -> zc`

## 全局入口（方法选择）
| 参数 | 默认值 | 所属节点 | 说明 |
|---|---:|---|---|
| `reconstruction_method` | `fft` | `livox_wave_processor` | 选择重构方法：`fft/grid/mls/spec_ls/poisson/neural` |

## FFT（`README_wave_reconstruction_method_fft.md`）
当前 `wave_reconstruction_eval.launch` **未显式暴露** FFT 专用参数（如 `cutoff`、`fft_filter`、`peak_*`、`wave_height_source`）。
这些参数将使用 `wave_reconstruction.py` 内部默认值或外部覆盖值。

## Grid（`README_wave_reconstruction_method_grid.md`）
| 参数 | 默认值 | 所属节点 | 说明 |
|---|---:|---|---|
| `grid_gaussian_kernel` | `7` | `livox_wave_processor` | 高斯核大小 |
| `grid_gaussian_sigma` | `1.6` | `livox_wave_processor` | 高斯平滑尺度 |

## MLS（`README_wave_reconstruction_method_mls.md`）
| 参数 | 默认值 | 所属节点 | 说明 |
|---|---:|---|---|
| `mls_radius` | `1.5` | `livox_wave_processor` | 邻域半径 |
| `mls_regularization` | `1e-6` | `livox_wave_processor` | 法方程正则项 |
| `mls_batch_size` | `4096` | `livox_wave_processor` | 分批计算大小 |
| `mls_poly_order` | `2` | `livox_wave_processor` | 局部多项式阶数（0/1/2） |
| `mls_min_points` | `12` | `livox_wave_processor` | 每查询点最小拟合样本数 |

## Spec-LS（`README_wave_reconstruction_method_spec_ls.md`）
| 参数 | 默认值 | 所属节点 | 说明 |
|---|---:|---|---|
| `spec_ls_regularization` | `1e-6` | `livox_wave_processor` | 谱最小二乘正则项 |
| `spec_ls_max_points` | `8000` | `livox_wave_processor` | 参与拟合的点数上限 |
| `spec_ls_k_batch_size` | `64` | `livox_wave_processor` | 频点批次大小 |
| `spec_ls_top_components` | `8` | `livox_wave_processor` | 反合成网格使用主频分量数 |

## Poisson（`README_wave_reconstruction_method_poisson.md`）
| 参数 | 默认值 | 所属节点 | 说明 |
|---|---:|---|---|
| `poisson_depth` | `8` | `livox_wave_processor` | 八叉树深度 |
| `poisson_scale` | `1.1` | `livox_wave_processor` | 重构尺度 |
| `poisson_density_quantile` | `0.05` | `livox_wave_processor` | 密度分位裁剪阈值 |
| `poisson_normal_radius` | `1.5` | `livox_wave_processor` | 法向估计半径 |
| `poisson_normal_nn` | `20` | `livox_wave_processor` | 法向估计近邻数 |
| `poisson_ray_margin` | `2.0` | `livox_wave_processor` | 射线投射边界余量 |

## Neural（`README_wave_reconstruction_method_neural.md`）
| 参数 | 默认值 | 所属节点 | 说明 |
|---|---:|---|---|
| `neural_hidden` | `64` | `livox_wave_processor` | 隐层宽度 |
| `neural_layers` | `2` | `livox_wave_processor` | 隐层层数 |
| `neural_epochs` | `60` | `livox_wave_processor` | 训练轮数 |
| `neural_batch` | `512` | `livox_wave_processor` | 批大小 |
| `neural_lr` | `1e-3` | `livox_wave_processor` | 学习率 |
| `neural_l2` | `1e-6` | `livox_wave_processor` | 权重衰减 |
| `neural_train_points` | `12000` | `livox_wave_processor` | 训练样本上限 |

## SIG（`README_wave_reconstruction_method_sig.md`）
当前 `wave_reconstruction_eval.launch` **未显式暴露** SIG 专用参数（如 `sig_window_sec`、`sig_probe_*`）。
如需在 launch 中固定，建议在 `livox_wave_processor` 节点下追加对应 `<param>`。

## ZC（`README_wave_reconstruction_method_zc.md`）
当前 `wave_reconstruction_eval.launch` **未显式暴露** ZC 专用参数（如 `zc_window_sec`、`zc_min_period`、`zc_max_period`、`zc_*`）。
如需在 launch 中固定，建议在 `livox_wave_processor` 节点下追加对应 `<param>`。

## 评估与落盘（补充）
### 评估器 `wave_reconstruction_eval`
- `use_model_params=false`
- `gen_use_params=true`
- `gen_use_dispersion=true`
- `dir_ambiguity_180=true`
- `dir_thresh_deg=10.0`
- `height_thresh_m=0.1`
- `period_thresh_s=0.5`

### CSV 记录器 `wave_reconstruction_csv_logger`
- `output_dir=$(arg csv_output_dir)`
- `use_timestamp_dir=$(arg csv_use_timestamp_dir)`
- `timestamp_format=%Y%m%d_%H%M%S`
- `prefix=$(arg csv_prefix)`
- `flush_each_write=true`

## 可直接复制的 launch 参数模板块（八算法分段）

> 用法：将对应算法段复制到 `wave_reconstruction_eval.launch` 的 `livox_wave_processor` 节点内部。

### 1) FFT 模板块
```xml
<!-- FFT -->
<param name="reconstruction_method" value="fft" />
<param name="cutoff" value="0.2" />
<param name="fft_filter" value="gaussian" />

<!-- 峰值搜索 -->
<param name="peak_use_lp" value="true" />
<param name="peak_min_k_ratio" value="0.02" />
<param name="peak_max_k_ratio" value="-1.0" />
<param name="peak_use_weighted" value="true" />
<param name="peak_energy_ratio" value="0.5" />

<!-- 波高估计 -->
<param name="wave_height_source" value="raw" />
<param name="wave_height_blend" value="0.4" />
<param name="wave_clip_low" value="0.0" />
<param name="wave_clip_high" value="100.0" />
<param name="wave_detrend" value="false" />
```

### 2) Grid 模板块
```xml
<!-- Grid -->
<param name="reconstruction_method" value="grid" />
<param name="grid_gaussian_kernel" value="7" />
<param name="grid_gaussian_sigma" value="1.6" />
```

### 3) MLS 模板块
```xml
<!-- MLS -->
<param name="reconstruction_method" value="mls" />
<param name="mls_radius" value="1.5" />
<param name="mls_regularization" value="1e-6" />
<param name="mls_batch_size" value="4096" />
<param name="mls_poly_order" value="2" />
<param name="mls_min_points" value="12" />
```

### 4) Spec-LS 模板块
```xml
<!-- Spec-LS -->
<param name="reconstruction_method" value="spec_ls" />
<param name="spec_ls_regularization" value="1e-6" />
<param name="spec_ls_max_points" value="8000" />
<param name="spec_ls_k_batch_size" value="64" />
<param name="spec_ls_top_components" value="8" />
```

### 5) Poisson 模板块
```xml
<!-- Poisson -->
<param name="reconstruction_method" value="poisson" />
<param name="poisson_depth" value="8" />
<param name="poisson_scale" value="1.1" />
<param name="poisson_density_quantile" value="0.05" />
<param name="poisson_normal_radius" value="1.5" />
<param name="poisson_normal_nn" value="20" />
<param name="poisson_ray_margin" value="2.0" />
```

### 6) Neural 模板块
```xml
<!-- Neural -->
<param name="reconstruction_method" value="neural" />
<param name="neural_hidden" value="64" />
<param name="neural_layers" value="2" />
<param name="neural_epochs" value="60" />
<param name="neural_batch" value="512" />
<param name="neural_lr" value="1e-3" />
<param name="neural_l2" value="1e-6" />
<param name="neural_train_points" value="12000" />
```

### 7) SIG 模板块（时间域统计）
```xml
<!-- SIG -->
<param name="sig_enable" value="true" />
<param name="tide_window_sec" value="300.0" />
<param name="sig_window_sec" value="300.0" />
<param name="sig_probe_mode" value="grid" />
<param name="sig_probe_step" value="1" />
<param name="sig_voxel_size" value="1.0" />
<param name="sig_max_probes" value="1200" />
<param name="sig_probe_radius" value="1.0" />
<param name="sig_probe_sigma" value="0.5" />
<param name="sig_probe_min_points" value="6" />
<param name="sig_probe_use_grid" value="false" />
<param name="sig_probe_use_gaussian" value="true" />
<param name="sig_fusion_mode" value="gaussian" />
<param name="sig_fusion_weight" value="0.5" />
<param name="sig_clip_low_pct" value="0" />
<param name="sig_clip_high_pct" value="100.0" />
<param name="sig_frame_stat" value="mean" />
<param name="sig_trim_ratio" value="0.1" />
<param name="sig_outlier_method" value="std" />
<param name="sig_outlier_k" value="5.0" />
<param name="sig_use_all_frames" value="true" />
<param name="sig_top_fraction" value="0.333" />
<param name="sig_publish_period" value="1.0" />
```

### 8) ZC 模板块（零上跨）
```xml
<!-- ZC -->
<param name="zc_enable" value="true" />
<param name="zc_use_peak_line" value="true" />
<param name="zc_line_axis" value="auto" />
<param name="zc_window_sec" value="300.0" />
<param name="zc_series_mode" value="median" />
<param name="zc_min_period" value="2.0" />
<param name="zc_max_period" value="20.0" />
<param name="zc_smooth_window" value="3" />
<param name="zc_use_all_frames" value="true" />
<param name="zc_publish_period" value="1.0" />
```

## 一键切换算法（launch arg 示例）

下面是最小示例：只改一个启动参数 `method`，即可在 `fft/grid/mls/spec_ls/poisson/neural` 之间切换。

```xml
<launch>
	<!-- 一键切换：fft / grid / mls / spec_ls / poisson / neural -->
	<arg name="method" default="fft" />

	<node pkg="chapter10_tutorials" type="wave_reconstruction.py" name="livox_wave_processor" output="screen">
		<param name="reconstruction_method" value="$(arg method)" />

		<!-- 可按需保留七算法参数（下面仅示例保留常用项） -->
		<param name="grid_gaussian_kernel" value="7" />
		<param name="grid_gaussian_sigma" value="1.6" />
		<param name="mls_radius" value="1.5" />
		<param name="mls_regularization" value="1e-6" />
		<param name="mls_batch_size" value="4096" />
		<param name="mls_poly_order" value="2" />
		<param name="mls_min_points" value="12" />
		<param name="spec_ls_regularization" value="1e-6" />
		<param name="spec_ls_max_points" value="8000" />
		<param name="spec_ls_k_batch_size" value="64" />
		<param name="spec_ls_top_components" value="8" />
		<param name="poisson_depth" value="8" />
		<param name="poisson_scale" value="1.1" />
		<param name="poisson_density_quantile" value="0.05" />
		<param name="poisson_normal_radius" value="1.5" />
		<param name="poisson_normal_nn" value="20" />
		<param name="poisson_ray_margin" value="2.0" />
		<param name="neural_hidden" value="64" />
		<param name="neural_layers" value="2" />
		<param name="neural_epochs" value="60" />
		<param name="neural_batch" value="512" />
		<param name="neural_lr" value="1e-3" />
		<param name="neural_l2" value="1e-6" />
		<param name="neural_train_points" value="12000" />
	</node>
</launch>
```

示例命令：

```bash
# 切到 mls
roslaunch chapter10_tutorials wave_reconstruction_eval.launch method:=mls

# 切到 neural
roslaunch chapter10_tutorials wave_reconstruction_eval.launch method:=neural
```

若你当前 launch 里参数名是 `reconstruction_method`（而不是 `method`），则命令写成：

```bash
roslaunch chapter10_tutorials wave_reconstruction_eval.launch reconstruction_method:=poisson
```
