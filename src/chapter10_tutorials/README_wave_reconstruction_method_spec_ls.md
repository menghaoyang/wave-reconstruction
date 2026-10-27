# wave_reconstruction_method_spec_ls 模块说明

## 1. 算法定位
Spec-LS（点云最小二乘谱估计）用于在不规则采样点云上直接估计波数谱，不依赖先栅格化再 FFT。

## 2. 算法原理
对每个候选波数 `(kx, ky)`，拟合模型：

`z(x,y) = a*cos(2*pi*(kx*x + ky*y)) + b*sin(2*pi*(kx*x + ky*y))`

通过正则化最小二乘求 `a,b`，并以 `A=sqrt(a^2+b^2)` 作为该波数幅值。

为避免实值信号在 `+k/-k` 上的镜像双计，Spec-LS 只在单侧规范半平面上拟合与选峰；
反合成后再通过全局增益 `gain` 做方差匹配，使重构面能量与原始点云方差一致。

每个候选频点是一个 2x2 小系统：

`(A^T A + lambda*I)[a,b]^T = A^T z`

其中 `A=[cos(phase), sin(phase)]`。

## 3. 算法流程
1) 构造频率网格 `kx, ky` 并按 `k` 范围筛候选
2) 仅保留单侧规范频点（去除 `+k/-k` 镜像重复）
3) 在原始点云（可下采样）上按批次拟合每个候选频点
4) 得到谱图并选主峰 `(peak_kx, peak_ky)`
5) 取能量最大的若干分量反合成网格表面
6) 用拟合点云方差对反合成结果做一次全局增益标定

## 4. 关键参数与影响
- `spec_ls_regularization`：最小二乘正则，稳住病态解
- `spec_ls_max_points`：参与拟合的点数上限，控制计算量
- `spec_ls_k_batch_size`：频点批次大小，影响速度与内存
- `spec_ls_top_components`：反合成表面使用的主频分量数量

## 5. 优缺点
### 优点
- 直接使用不规则点云坐标
- 主方向/主波数估计更贴近谱模型
- 避免镜像频点双计导致的振幅翻倍问题
- 振幅尺度通过方差标定与输入点云保持一致

### 局限
- 计算量高于常规 FFT 栅格法
- 对参数（频率搜索范围、正则、采样点数）较敏感

## 6. 输入与输出
- 输入：`x,y,z` 点云与目标网格 `x_centers,y_centers`
- 输出：重构表面、谱图、`kx/ky` 网格、主峰波数

## 7. 代码位置
- `src/chapter10_tutorials/src/wave_reconstruction_method_spec_ls.py`
