# plot_pointcloud_by_frame.py 指南

## 概览
`tools/plot_pointcloud_by_frame.py` 用于按帧浏览 LiDAR 波浪点云，可在 Matplotlib 中生成交互式 2D/3D 动画，并可导出 Plotly HTML 或 FFmpeg MP4。脚本会自动检测 Tk/Qt/Wx 后端并尝试预置 CSV 路径，默认使用 `1_point_2025-07-20_15-48-49.csv`。

## 主要特性
- **逐帧动画**：空格播放/暂停，左右键逐帧，底部 Slider 可拖动。
- **3D/2D 切换**：默认 3D，传入 `--no-3d` 退回 2D（x,y 平面，颜色映射 z）。
- **静默模式**：传入 `--no-show` 可禁止弹出 Matplotlib 窗口，仅用于生成文件。
- **旋转视角**：脚本内置固定旋转（默认逆时针 20°），沿 Y 轴旋转点云以保持观测坐标一致。
- **稠密区域聚焦**：`--focus-dense-grid` 与 `--grid-size-m`、`--dense-scan-frames` 结合，可自动裁剪最密集的 10m×10m（可调）范围。
- **高效导出**：支持 `--save-html`（Plotly）与 `--save-mp4`（Matplotlib+ffmpeg）。HTML 导出默认采用分块读取 (`--fast-html`) 以避免一次性载入整份 CSV。
- **自定义轴范围**：若手动聚焦，脚本会使用检测到的 bbox 固定 X/Y，Z 则采用百分位范围，避免动画跳动。
- **波面重构**：通过 `--reconstruct grid|mls|fft` 为每帧拟合稠密栅格，输出 NPZ/CSV/Plotly，可快速比对不同算法的 RMSE。
- **高阶拟合**：新增 `poisson`（open3d Poisson Surface + 光线投射）与 `neural`（小型 MLP 隐式场）两种模式，便于评估更精细的波面细节。

## 快速上手
```powershell
# 仅播放动画
& "D:/python 3.9.4/python.exe" tools/plot_pointcloud_by_frame.py

# 同时导出 Plotly HTML（浏览器播放），避免弹窗
& "D:/python 3.9.4/python.exe" tools/plot_pointcloud_by_frame.py --save-html pointcloud_preview.html --no-3d

# 聚焦最稠密 10m×10m，限制 200 帧，每帧 3000 点
& "D:/python 3.9.4/python.exe" tools/plot_pointcloud_by_frame.py --focus-dense-grid --grid-size-m 10 --limit-frames 200 --downsample-per-frame 3000

# Demo 下验证波面重构（grid）并写出 NPZ
python tools/plot_pointcloud_by_frame.py --demo --backend Agg --reconstruct grid --recon-max-frames 2 --recon-output out/demo_recon.npz

# 对实测 CSV 运行 MLS 重构，同时导出 Plotly Surface 与 mesh CSV
python tools/plot_pointcloud_by_frame.py --csv data/1_point_2025-07-20_15-48-49.csv --reconstruct mls \
  --recon-max-frames 50 --recon-output out/wave_recon.npz --recon-mesh-dir out/mesh_csv --recon-plotly-html out/wave_surface.html

# 启用 Poisson（需 pip install open3d）并输出 Plotly Surface
python tools/plot_pointcloud_by_frame.py --csv data/1_point_2025-07-20_15-48-49.csv --reconstruct poisson \
  --recon-poisson-depth 9 --recon-plotly-html out/poisson_surface.html

# Neural implicit（MLP）拟合 40 帧，并保存 NPZ
python tools/plot_pointcloud_by_frame.py --csv data/1_point_2025-07-20_15-48-49.csv --reconstruct neural \
  --recon-max-frames 40 --recon-neural-epochs 600 --recon-output out/neural_recon.npz
```

## 波面重构概览
1. **统一坐标**：所有点在载入后沿 Y 轴固定逆时针 20° 旋转（与动画保持一致）。
2. **自适应网格**：`--recon-domain-percentile` 控制 padding，随后根据 `--recon-grid-resolution` 生成方形栅格。
3. **算法切换**：
  - `grid`：网格平均 + 高斯卷积，适合平滑趋势评估。
  - `mls`：批量 MLS / RBF 插值，留住局部细节，可调 `--recon-mls-radius`。
  - `fft`：先网格化，再在频域低通 (`--recon-fft-cutoff`) 以抑制噪声。
  - `poisson`：调用 open3d Poisson Surface Reconstruction，随后沿 -Z 方向光线追踪到栅格上（需 `pip install open3d`）。
  - `neural`：使用轻量 MLP 将 (x,y) -> z 的隐式函数拟合，支持层数/宽度/训练轮数自定义。
4. **误差反馈**：每帧都会打印 `[recon] frame=.. rmse=..`，误差计算基于原始 z 与对应栅格采样的差值。
5. **统一导出**：`finalize_recon_outputs` 会在动画前一次性写出 NPZ / mesh CSV / Plotly Surface。

## 波面重构算法原理（详细）

### 1. `grid`：网格平均 + 高斯平滑

**思路**：先把不规则点云投影到规则网格上做局部平均，再用二维高斯卷积平滑，得到一张连续、光滑的高度场。

- **网格化**：在 $[x_{\min},x_{\max}] \times [y_{\min},y_{\max}]$ 上按 `recon_grid_resolution` 划分为 $N\times N$ 小方块，对每个 bin 统计落入点的平均高度
  $$z_{\text{bin}} = \frac1{n_{\text{bin}}} \sum_{i\in\text{bin}} z_i$$
  无点的格子记为 NaN，后续统一用卷积和均值处理。
- **高斯卷积平滑**：用 `_gaussian_kernel` 生成二维高斯核 $G$，对网格高度做卷积
  $$z_{\text{smooth}} = G * z_{\text{bin}}$$
  等价于在空间域做低通滤波，高频噪声被削弱，只保留大尺度波动。

**特点**：实现简单、数值稳定，适合作为基线方案或整体趋势的估计，但会显著抹平高频细节（尖锐波峰、短周期波纹）。

#### 二维高斯卷积平滑的详细说明

在 `grid` 算法中，对初始网格高度 $z_{\text{bin}}(x,y)$ 进行的平滑步骤，本质上是和一个二维高斯核 $G$ 做离散卷积（convolution）。

1. **二维高斯核的形式**  
连续情形下，标准化的二维高斯函数为：
$$
G(x,y) = \frac{1}{2\pi\sigma^2}
\exp\left(-\frac{x^2 + y^2}{2\sigma^2}\right),
$$
其中 $\sigma$ 控制平滑尺度：$\sigma$ 越大，核越“宽”，平滑越强，细节越模糊；$\sigma$ 越小，核越“窄”，平滑范围越局部，能保留更多细节。在代码中，通过 `_gaussian_kernel(size, sigma)` 先离散化这个函数，生成一个有限大小（例如 $5\times5$ 或 $7\times7$）的核矩阵 $K[i,j]$，并做归一化
$$
\sum_{i,j} K[i,j] = 1.
$$

2. **卷积操作的含义**  
对每个网格节点 $(i,j)$，平滑后的高度 $z_{\text{smooth}}[i,j]$ 是邻域内高度的加权平均：
$$
z_{\text{smooth}}[i,j]
= \sum_{u,v} K[u,v]\; z_{\text{bin}}[i-u,\; j-v].
$$
权重 $K[u,v]$ 来自高斯核，离当前点越近的格子权重大，越远的权重越小。这可以理解为：我们假设“真实水面高度”在空间上是连续且平滑的，那么局部高度应当是周围观测高度的加权平均，且权重随距离按高斯衰减。在实现上，由于网格是有限大小，需要在边界处做填充（代码中使用 `reflect` 模式），以避免卷积时访问越界。

3. **频域视角：低通滤波器**  
从频率角度看，二维高斯卷积与对高度场做一个高斯低通滤波器等价：卷积在空间域对应频域的乘法
$$
\mathcal{F}\{z_{\text{smooth}}\}
= \mathcal{F}\{G\} \cdot \mathcal{F}\{z_{\text{bin}}\},
$$
而二维高斯函数的傅里叶变换仍然是一个高斯函数，只不过在频域以波数 $(k_x,k_y)$ 为自变量：
$$
\widehat{G}(k_x,k_y) \propto
\exp\left(-2\pi^2\sigma^2 (k_x^2+k_y^2)\right).
$$
这意味着：波数（频率）越高的成分衰减越强，短波、锯齿状噪声被压制；低频成分（长波）基本保留。

4. **对波浪数据的影响**  
应用到波浪点云时，高斯平滑会产生如下效果：保留主导的长周期波（主波系）的形状和趋势；削弱测量噪声、小尺度涟漪、高频扰动等；过大的核尺寸会把尖锐波峰、陡峭波前过度抹平，看起来像被“糊掉”的水面。因此，在 `grid` 算法中，高斯核大小 `recon_gaussian_kernel` 与标准差 `recon_gaussian_sigma` 实际上是在控制“过滤掉多细的波纹、保留多光滑的波面”，需要根据采样间距与目标波长做适当调节。

### 2. `mls`：基于核的局部加权拟合（移动最小二乘思想）

**思路**：对每个网格节点 $(x_g,y_g)$，只看其邻近点，根据距离赋权，然后对高度做加权平均，得到一个局部平滑、连续的曲面。

- **权重定义**：对第 $i$ 个观测点有
  $$d_i^2 = (x_i-x_g)^2 + (y_i-y_g)^2$$
  用高斯核计算权重
  $$w_i = \exp\Big(-\frac{d_i^2}{2\sigma^2}\Big)$$
  若设置有限半径 `recon_mls_radius`，超出半径的点权重强制为 0，仅保留局部邻域。
- **局部加权平均**：对每个网格点的高度估计为
  $$z_g = \frac{\sum_i w_i z_i}{\sum_i w_i + \lambda}$$
  其中 $\lambda$ 来自 `recon_mls_regularization`，避免分母过小时数值不稳定。

**与经典 MLS 的关系**：完整 MLS 通常在局部拟合一个低阶多项式（例如平面、二次曲面），这里采用的是零阶模型（常数项），相当于核回归 / RBF 平滑，是 MLS 思想的一个简化版本。

**特点**：比简单网格平均更能保留局部结构，不规则采样下也能生成较光滑的表面；但计算量更大，对半径/正则等超参数较敏感。

### 3. `fft`：频域低通滤波重构

**思路**：先在规则网格上得到一个基础高度场（同 `grid`），然后通过二维傅里叶变换，把空间上的波动拆解成不同波数成分，并对高频成分做截断，从而得到平滑的波面。

- **FFT 变换**：对网格高度 $z(x,y)$ 做 2D FFT
  $$\hat Z(k_x,k_y) = \mathcal{F}\{z(x,y)\}$$
  这里 $k_x,k_y$ 是离散频率（波数），对应不同方向、不同波长的波。
- **低通掩码**：根据 `recon_fft_cutoff` 构造掩码 $M(k_x,k_y)$，当 $|k_x|,|k_y|$ 均小于给定阈值时保留该频率，否则置零。意味着只保留长波、滤掉短波噪声。
- **反变换**：对滤波后的频谱做 IFFT
  $$z_{\text{filtered}}(x,y) = \mathcal{F}^{-1}\{\hat Z(k_x,k_y) M(k_x,k_y)\}$$
  若在进入频域前做了去平面趋势，则最后再加回趋势项，避免整体斜坡被当成噪声抹掉。

**特点**：可显式控制保留的波长范围，非常适合从频谱角度分析长短波；缺点是对边界和缺失数据较敏感，需要规则网格和合理的填充策略。

### 4. `poisson`：泊松隐式表面 + 光线投射

**思路**：把点云和法向输入到 open3d 的泊松表面重构器中，求解一个隐式标量场，其梯度与点云法向匹配；再从该隐式场提取三角网格，并沿 -Z 方向用射线投射还原到规则高度场上。

- **法向估计**：在 Open3D 里对点云做基于半径/邻域数的法向估计，使每个点都有一个近似法向 $\mathbf{n}_i$。
- **泊松方程**：引入隐式函数 $\chi(\mathbf{x})$，希望其梯度接近法向场：
  $$\nabla\chi(\mathbf{x}_i) \approx \mathbf{n}_i$$
  在体积域上构造泊松方程
  $$\Delta \chi = \nabla\cdot \mathbf{n}$$
  用多分辨率八叉树离散并求解得到标量场 $\chi$。
- **等值面提取**：在标量场上取某个等值面（如 $\chi=c$），用 Marching Cubes 等方法生成封闭三角网格，这就是重建出的水面近似。
- **光线投射到规则网格**：对规则网格上的每个 $(x_g,y_g)$，从上方 $z_{\text{top}}$ 发射一条垂直向下的射线，与三角网格求交，交点高度就是该栅格的 $z_g$；若射线无交点则用均值或邻域插值处理。

**特点**：能生成几何连续性很好、平滑且封闭的表面，适合做 3D 可视化和下游几何处理；但算法复杂，对法向质量与参数（深度、scale、密度阈值等）比较敏感，计算开销也相对较大。

### 5. `neural`：MLP 神经网络隐式波面

**思路**：把每一帧的水面视为一个函数 $z = f(x,y)$，用一个小型多层感知机 MLP 去拟合这个函数；训练好之后，在规则网格上用网络预测高度，从而得到平滑的波面。

- **归一化输入**：对当前帧的 $x,y$ 做线性变换，将坐标规范到 $[-1,1]^2$，得到输入特征 $\mathbf{p}_i=[\tilde x_i,\tilde y_i]$，有利于稳定训练。
- **网络结构**：`_TinyMLP` 构造若干层 `tanh` 激活的全连接网络
  $$f_\theta: \mathbb{R}^2 \to \mathbb{R},\quad (x,y)\mapsto \hat z$$
  隐层宽度、层数、训练轮数由 `recon_neural_*` 系列参数控制。
- **训练目标**：最小化预测高度与观测高度的均方误差，并加入 L2 正则
  $$\mathcal{L}(\theta) = \frac1N\sum_i (f_\theta(\mathbf{p}_i) - z_i)^2 + \lambda\sum_l \|W_l\|_2^2$$
  通过随机打乱 + mini-batch SGD 迭代优化参数，必要时对点云下采样到 `recon_neural_train_points` 以内。
- **推理出栅格高度**：训练完成后，对规则网格上每个 $(x_g,y_g)$ 归一化后喂入网络，得到预测高度并 reshape 成 2D 网格，即为该算法的波面重构结果。

**特点**：表达能力强，可以拟合复杂非线性波形，在噪声中仍能学出平滑表面；但训练成本相对较高，对超参数较敏感，可解释性也弱于 Poisson/FFT 等物理/频域方法。

## 常用参数速览
| 参数 | 说明 | 默认 |
| --- | --- | --- |
| `--csv` | CSV 路径；若忽略则尝试默认文件 | 自动检测 |
| `--has-header` | CSV 是否有表头 | True |
| `--frame-col/-x/-y/-z` | 以 1 为起点的列索引 | 3/4/5/6 |
| `--limit-frames` | 限制帧数（Matplotlib 动画） | 1000 |
| `--downsample-per-frame` | 每帧最大点数 | 4000 |
| `--interval-ms` | 动画间隔（毫秒） | 100 |
| `--focus-dense-grid` | 仅保留最密集区域 | False |
| `--grid-size-m` | 稠密区域宽度 | 10.0 |
| `--grid-bin-m` | 密度寻找的网格步长 | 0.5 |
| `--dense-scan-frames` | 扫描前 N 帧估计密度 | 60 |
| `--save-html` | Plotly 输出路径 | None |
| `--html-downsample-per-frame` | HTML 每帧最大点数 | 800 |
| `--fast-html` | Chunk 模式生成 HTML | True |
| `--save-mp4` | 以 ffmpeg 保存动画 | None |
| `--no-show` | 禁止弹出交互窗口 | False |

### 波面重构参数
| 参数 | 说明 | 默认 |
| --- | --- | --- |
| `--reconstruct` | 选择 `grid` / `mls` / `fft`（`none` 时跳过） | none |
| `--recon-max-frames` | 最多重构的帧数，避免整段 CSV 过大 | 30 |
| `--recon-grid-resolution` | 栅格边长（nx=ny）；越大越精细 | 128 |
| `--recon-domain-percentile` | 放大 bbox 的百分位 padding | 1.0 |
| `--recon-gaussian-kernel` | baseline 高斯核尺寸（奇数） | 5 |
| `--recon-gaussian-sigma` | baseline 高斯 sigma | 1.2 |
| `--recon-mls-radius` | MLS/RBF 影响半径（米） | 1.5 |
| `--recon-mls-regularization` | MLS 稳定项 lambda | 1e-3 |
| `--recon-mls-batch` | 每批处理的栅格节点数 | 2048 |
| `--recon-fft-cutoff` | 频域低通阈值（0~0.5） | 0.35 |
| `--recon-poisson-depth` | Poisson 八叉树深度（open3d） | 8 |
| `--recon-poisson-scale` | Poisson `scale` 参数 | 1.2 |
| `--recon-poisson-density` | 密度分位（0~0.5），过滤悬浮三角形 | 0.05 |
| `--recon-poisson-normal-radius` | 估计法线半径（米） | 1.0 |
| `--recon-poisson-normal-nn` | 估计法线的最大邻域点数 | 32 |
| `--recon-poisson-ray-margin` | 光线起点距数据的 z 方向裕量 | 1.0 |
| `--recon-neural-hidden` | Neural 隐层宽度 | 64 |
| `--recon-neural-layers` | Neural 隐层层数 | 3 |
| `--recon-neural-epochs` | Neural 训练轮数 | 800 |
| `--recon-neural-batch` | Neural mini-batch 大小 | 2048 |
| `--recon-neural-lr` | Neural 学习率 | 1e-3 |
| `--recon-neural-l2` | Neural L2 正则 | 1e-4 |
| `--recon-neural-train-points` | Neural 训练采样点上限 | 6000 |
| `--recon-output` | 写入 `.npz`（含 frames/grid/height/rmse） | None |
| `--recon-mesh-dir` | 每帧输出 `frame_xxxxx.csv` 网格 | None |
| `--recon-plotly-html` | 生成 Plotly Surface 动画 | None |

> 更详细的 CLI 描述可运行 `python tools/plot_pointcloud_by_frame.py -h`。

## 稠密区域工作流
1. **检测 bbox**：启用 `--focus-dense-grid` 时，脚本先调用 `_find_densest_bbox`；可用 `--grid-size-m` 控制窗口大小。
2. **过滤数据**：检测完成后，仅保留 bbox 内点，并重新构建帧索引。
3. **固定轴范围**：X/Y 锁定在 bbox；Z 用 1%～99% 百分位避免极端噪声。

## Plotly HTML 导出细节
- 默认启用 `--fast-html`：按块读取 CSV，仅采样需要的帧/点；若需完整加载，可添加 `--fast-html 0`。
- `--html-downsample-per-frame` 控制每帧写入 HTML 的点数，兼顾浏览器性能。
- HTML 中自带播放/暂停按钮与 slider；支持自动打开浏览器 (`auto_open=True`)。

## 常见问题
1. **窗口未弹出**：尝试 `--backend TkAgg` 或安装 Qt (`pip install pyqt5`).
2. **ffmpeg 未安装**：`--save-mp4` 失败时请在系统 PATH 中添加 ffmpeg。
3. **Plotly 依赖**：若提示 `RuntimeError("plotly is not installed")`，运行 `pip install plotly`。
4. **运行缓慢**：增大 `--interval-ms`、减小 `--downsample-per-frame` 或启用 `--focus-dense-grid`。

## 输出
- Matplotlib 交互窗口（可选）。
- `--save-html` 指定路径下的 Plotly HTML。
- `--save-mp4` 则写出 MP4 动画（若安装 ffmpeg）。
- `--recon-output`：压缩 NPZ，包含 `frames`, `grid_x`, `grid_y`, `heights`, `rmse` 五个数组，方便下游数值分析。
- `--recon-mesh-dir`：每帧一份 CSV（列为 x,y,z），可直接导入 MATLAB / ParaView。
- `--recon-plotly-html`：基于 Plotly Surface 的波面动画，可滑动帧索引对比不同算法。
- Poisson 模式需 open3d≥0.16；若未安装，将回退至高斯栅格并打印提示。
- Neural 模式默认采用轻量 MLP（tanh 激活 + Adam-like SGD），必要时可调 `--recon-neural-*` 控制训练强度。

### 如何查看 `.npz` 波面结果
```powershell
# 列出数组并查看形状
python - <<'PY'
import numpy as np
data = np.load(r"out\demo_recon_grid.npz")
print('arrays:', data.files)
print('frames:', data['frames'])
print('heights shape:', data['heights'].shape)
print('rmse:', data['rmse'])
PY

# 导出第 0 帧为 CSV 网格
python - <<'PY'
import numpy as np, pandas as pd
data = np.load(r"out\demo_recon_grid.npz")
idx = 0
df = pd.DataFrame({
  'x': data['grid_x'].ravel(),
  'y': data['grid_y'].ravel(),
  'z': data['heights'][idx].ravel(),
})
df.to_csv(f"out/frame_{int(data['frames'][idx]):05d}.csv", index=False)
PY
```
> `heights` 维度为 `(frame_count, ny, nx)`；可用 `idx` 选择帧，再结合 `frames[idx]` 对齐时间戳。

## 推荐流程
1. 使用 `--save-html` 生成浏览器动画，方便分享。
2. 若需要定量波面，直接在本脚本中启用 `--reconstruct mls/grid/fft`，或尝试 `poisson`（open3d）与 `neural`（MLP）以对比高频细节；记得查看 `[recon] rmse` 日志。
3. 如需更高级别的拟合，可继续切换到 `reconstruct_quadratic_first_frame.py` 或 `realtime_o3d_cubic_fit.py`，并结合本脚本生成的 NPZ/Plotly 输出进行验证。
