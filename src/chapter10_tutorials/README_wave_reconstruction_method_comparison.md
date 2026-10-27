# 六种重构算法与评估指标说明（fit-only 基准版）

本 README 统一说明以下六种重构算法在 fit-only 评估中的含义与指标计算口径：
- fft
- grid
- mls
- neural
- poisson
- spec_ls

适用脚本：
- `src/chapter10_tutorials/scripts/run_fit_recon_method_batch.sh`
- `src/chapter10_tutorials/scripts/plot_fit_recon_method_results.py`

说明：fit-only 模式下仅评估“拟合精度 + 拟合速度”，不输出/不比较 Hs、Tp、Dir。

## 1. 评估流程总览

1) 启动重构节点并设置 `fit_only_mode:=true`。  
2) 对每个方法采集两个话题：
- `/wave/reconstruction_error`
- `/wave/reconstruction_timing`
3) 每个方法运行结束后生成该方法的逐帧 CSV，并汇总到：
- `fit_speed_summary_all.csv`
4) 由绘图脚本输出三种海况对比图和总览图。

## 2. 六种算法详细说明

### 2.1 FFT（`fft`）

- 核心思想：规则网格后执行 2D FFT，在频域低通，再逆变换得到重构面。
- 实现入口：`wave_reconstruction_method_fft.analyze_wave(..., reconstruction_method="fft")`
- 特点：频域可解释性强、速度快，适合作为主链路与实时基线。
- 局限：依赖网格填充质量；多峰混叠或高噪声场景下精度会下降。
- 关键参数：`cutoff`、`fft_filter`、峰值搜索窗口参数。

### 2.2 Grid（`grid`）

- 核心思想：对网格做带掩码归一化高斯平滑（值卷积/权重卷积）。
- 实现入口：`wave_reconstruction_method_grid.reconstruct_surface(...)`
- 特点：实现简单、计算量低、稳定性好。
- 局限：仅做局部平滑，不显式建模波谱，细节保真有限。
- 关键参数：`grid_gaussian_kernel`、`grid_gaussian_sigma`。

### 2.3 MLS（`mls`）

- 核心思想：在每个查询网格点邻域内，做加权局部多项式最小二乘拟合。
- 实现入口：`wave_reconstruction_method_mls.reconstruct_surface(...)`
- 特点：对稀疏/不规则采样较稳，重构精度通常较高。
- 局限：计算开销较大；半径、阶数、正则参数较敏感。
- 关键参数：`mls_radius`、`mls_regularization`、`mls_poly_order`、`mls_min_points`。

### 2.4 Neural（`neural`）

- 核心思想：用 MLP 学习连续映射 `f(x,y)=z`，在网格上推理重构面。
- 实现入口：`wave_reconstruction_method_neural.reconstruct_surface(...)`
- 特点：非线性表达能力强，可处理复杂形态。
- 局限：训练耗时明显，实时性最弱；对超参数敏感。
- CUDA 说明：不强制要求 GPU。若环境安装了 `torch` 且 `torch.cuda.is_available()` 为真，则自动使用 CUDA；否则自动回退到 CPU。若 `torch` 不可用，会继续回退到 NumPy 的 `_TinyMLP` 实现。
- 关键参数：`neural_hidden`、`neural_layers`、`neural_epochs`、`neural_lr`、`neural_train_points`。

### 2.5 Poisson（`poisson`）

- 核心思想：先基于点+法向做 Poisson 隐式曲面重建，再回采样到规则网格。
- 实现入口：`wave_reconstruction_method_poisson.reconstruct_surface(...)`
- 特点：曲面连续性好，几何外观平滑自然。
- 局限：依赖法向质量与参数，耗时高于 FFT/Grid。
- 关键参数：`poisson_depth`、`poisson_scale`、`poisson_density_quantile`、法向估计参数。

### 2.6 Spec-LS（`spec_ls`）

- 核心思想：在不规则点云上直接做频点最小二乘谱估计，再用主频分量反合成表面。
- 实现入口：`wave_reconstruction_method_spec_ls.reconstruct_surface_and_spectrum(...)`
- 特点：避免先栅格化再 FFT 的误差，主波数估计更贴近谱模型。
- 局限：频点拟合计算开销较高，参数较多。
- 关键参数：`spec_ls_regularization`、`spec_ls_max_points`、`spec_ls_k_batch_size`、`spec_ls_top_components`。

## 3. 精度指标如何计算（逐帧）

指标来源函数：
- `wave_reconstruction_method_fft.compute_reconstruction_error(...)`

### 3.1 残差定义

对每个有效原始点 `(x_i, y_i, z_i)`：
1) 在重构网格上找到其所在单元；
2) 用四邻域网格值做双线性插值得到 `z_interp,i`；
3) 对参与计算的原始点高度先去均值，再与插值值求残差：

$$
r_i = (z_i - \bar{z}) - z_{interp,i}
$$

其中 `\bar{z}` 是当前有效点集合的均值。

### 3.2 三个误差指标

设有效样本数为 $N$：

- RMSE：Root Mean Square Error（均方根误差）
- MAE：Mean Absolute Error（平均绝对误差）
- MedianAbs：Median Absolute Error（绝对误差中位数）

$$
RMSE = \sqrt{\frac{1}{N}\sum_{i=1}^{N} r_i^2}
$$

$$
MAE = \frac{1}{N}\sum_{i=1}^{N} |r_i|
$$

$$
MedianAbs = \operatorname{median}(|r_i|)
$$

并发布 `count = N`。

### 3.3 话题格式

`/wave/reconstruction_error` 按顺序发布：
- `[rmse_m, mae_m, median_m, count]`

## 4. 速度指标如何计算（逐帧）

指标来源函数：
- `wave_reconstruction.py::_publish_reconstruction_timing(...)`

话题 `/wave/reconstruction_timing` 按顺序发布：
- `[analyze_ms, total_ms, analyze_fps, total_fps, best_count, res, used_points, total_points]`

其中核心速度量定义为：

$$
analyze\_fps = \frac{1000}{analyze\_ms},\quad
total\_fps = \frac{1000}{total\_ms}
$$

本项目对“拟合速度”的主指标采用 `total_fps`（越大越快）。

## 5. 汇总 CSV 指标如何计算

汇总脚本：`run_fit_recon_method_batch.sh`

单个方法完成后，汇总行字段：
- `err_rows`: `reconstruction_error.csv` 的有效数据行数（去表头）
- `rmse_mean`: 所有逐帧 RMSE 的算术平均
- `mae_mean`: 所有逐帧 MAE 的算术平均
- `med_mean`: 所有逐帧 MedianAbs 的算术平均
- `time_rows`: `timing.csv` 的有效数据行数（去表头）
- `analyze_ms_mean`: 所有逐帧 `analyze_ms` 的算术平均
- `total_ms_mean`: 所有逐帧 `total_ms` 的算术平均
- `total_fps_mean`: 所有逐帧 `total_fps` 的算术平均

为兼容 `rostopic echo -p` 的前置时间列与布局列，脚本按“末尾列偏移”取值（`NF-*`），而不是写死固定列号。

## 6. 四张图的指标口径

绘图脚本：`plot_fit_recon_method_results.py`

1) 实时精度曲线（每海况 1 张）
- 从 `err_csv` 读取逐帧 RMSE（error 行倒数第 4 列）
- 横轴为相对起始时间（分钟）

2) 实时速度曲线（每海况 1 张）
- 从 `timing_csv` 读取逐帧 `total_fps`（timing 行倒数第 5 列）
- 横轴为相对起始时间（分钟）

3) 总精度条形图
- 使用 `fit_speed_summary_all.csv` 中 `rmse_mean`

4) 总速度条形图
- 使用 `fit_speed_summary_all.csv` 中 `total_fps_mean`

## 7. 指标解读建议

- 精度优先：优先看 `rmse_mean`，再参考 `mae_mean` 与 `med_mean`。
- 速度优先：优先看 `total_fps_mean`，并结合 `total_ms_mean` 交叉检查。
- 稳定性检查：同时关注 `err_rows` 和 `time_rows`，避免“样本太少导致均值失真”。
- 综合折中：建议按海况分别排序，再看跨海况均值，避免单一海况结论偏置。

## 8. 一键复现

```bash
cd ~/catkin_ws
source devel/setup.bash
bash src/chapter10_tutorials/scripts/run_fit_recon_method_batch.sh 600
```

输出目录默认在：
- `wave_eval/fit_cmp_时间戳/`

核心产物：
- `fit_speed_summary_all.csv`
- `low_accuracy_speed_compare.png`
- `mid_accuracy_speed_compare.png`
- `high_accuracy_speed_compare.png`
- `all_cases_accuracy_speed_overview.png`
