# wave_irregular_publisher 生成端详细说明

本文档面向生成端节点 `wave_irregular_publisher.py`，目标是让你能快速做三件事：

- 明确该节点发布了什么、每个字段如何解释。
- 按需配置采样、分量、相位和姿态扰动。
- 在评估链路中稳定复现规则波/不规则波工况。

## 1. 节点定位

`wave_irregular_publisher.py` 是一个“可控海面点云发生器”，按多分量线性波叠加模型实时发布 `PointCloud2`，并同步发布生成端真值参数。

典型用途：

- 重建算法回归测试（FFT/SIG/ZC 等）。
- 评估节点的真值输入来源（`/wave/summary_gen`、`/wave/params_gen`）。
- 不同空间采样密度与分布对重建稳定性的影响分析。

## 2. 快速开始

### 2.1 独立启动（仅生成端）

```bash
source /home/ouc/catkin_ws/devel/setup.bash

rosrun chapter10_tutorials wave_irregular_publisher.py \
  _topic:=/livox/lidar \
  _rate:=10.0 \
  _length_x:=120.0 \
  _width_y:=40.0 \
  _random_sampling:=true \
  _fixed_rot_y_deg:=-15.0 \
  _fixed_z_offset_m:=-10.0
```

### 2.2 与评估链路联动启动（推荐）

单分量（后向兼容）：

```bash
source /home/ouc/catkin_ws/devel/setup.bash

roslaunch chapter10_tutorials wave_reconstruction_eval.launch \
  method:=fft reconstruction_method:=fft \
  sig_enable:=true zc_enable:=false \
  gen_use_components_arg:=false \
  gen_amp:=0.20 gen_wavelength:=100.0 gen_period:=8.0 \
  gen_dir_deg:=0.0 gen_phase0:=0.0
```

多分量（不规则波）：

```bash
source /home/ouc/catkin_ws/devel/setup.bash

roslaunch chapter10_tutorials wave_reconstruction_eval.launch \
  method:=fft reconstruction_method:=fft \
  sig_enable:=true zc_enable:=false \
  gen_use_components_arg:=true \
  gen_components:='[[0.18,100.0,8.0,18.0,0.0],[0.15,81.0,7.2,25.0,0.0],[0.13,125.0,9.0,12.0,0.0]]'
```

### 2.3 启动后自检

```bash
rostopic list | grep -E '/livox/lidar|/wave/params_gen|/wave/summary_gen|/wit/imu|/wave/image_name'
rostopic echo -n 1 /wave/summary_gen
rostopic echo -n 1 /wave/params_gen
rostopic echo -n 1 /wave/image_name
```

## 3. 话题与消息格式

### 3.1 发布话题

- `/livox/lidar`（`~topic`）：`sensor_msgs/PointCloud2`。
- `/wit/imu`（`~rot_topic`）：`sensor_msgs/Imu`，将 roll/pitch 参与的随机姿态扰动编码到 `orientation` 四元数中，yaw 固定为 0；当 `rot_enable=false` 时仍会发布单位姿态消息，保持重建端同步链路可用。
- `/wave/params_gen`（`~params_topic`）：`std_msgs/Float32MultiArray`，按分量展平为 `[amp, wl, period, dir_deg, phase0, ...]`。
- `/wave/summary_gen`（`~summary_topic`）：`std_msgs/Float32MultiArray`，顺序 `[Hs, Tp, Dir_mean_deg]`。
- `/wave/image_name`（`~image_name_topic`）：`std_msgs/String`，图片名字符串，格式 `时间戳.jpg`。

### 3.2 数组维度约定

`/wave/params_gen` 的 `layout.dim`：

- 第 0 维：`components`，`size = N`，`stride = N*5`。
- 第 1 维：`amp_wl_period_dir_phase0`，`size = 5`，`stride = 5`。

`/wave/summary_gen` 的 `layout.dim`：

- `label = Hs_Tp_DirMean`，`size = 3`，`stride = 3`。

`/wave/image_name` 的消息格式：

- `data`：`"<timestamp_ms>.jpg"`，其中 `<timestamp_ms>` 为毫秒时间戳整数。
- 发布频率由 `~image_name_rate` 控制，默认 `10 Hz`。

## 4. 数学模型与统计量定义

节点采用平面波分量线性叠加：

$$
z(x,y,t)=\sum_{i=1}^{N} A_i\sin\left(k_i(\cos\theta_i\,x+\sin\theta_i\,y)-\omega_i t+\phi_{0,i}\right)
$$

其中：

- $A_i$：振幅（m）。
- $\lambda_i$：波长（m），$k_i = 2\pi/\lambda_i$。
- $T_i$：周期（s），$\omega_i = 2\pi/T_i$。
- $\theta_i$：传播方向（deg）。
- $\phi_{0,i}$：初始相位（rad）。

生成端统计量由分量能量估计得到：

- 分量能量：$E_i=0.5A_i^2$。
- 谱矩近似：$m_0=\sum_i E_i$。
- 有义波高：$H_s=4\sqrt{m_0}$。
- 谱峰周期：取能量最大分量的 `period`。
- 平均浪向：按 $E_i$ 对方向做圆统计加权平均。

### 4.1 真实激光雷达波浪点云的观测规律

上面的公式描述的是“理想连续海面”。如果目标是让生成端更接近船载激光雷达实际扫到的波浪点云，还需要在海面模型之外额外考虑观测层规律。

1. 不同区域的回波反射率不同，点云密度会显著不均匀。
  - 有的区域反射率强，点云更密；有的区域反射率弱，点云更稀；有的区域几乎没有有效回波，直接缺测。
  - 因此真实波浪点云通常不是“整片海面均匀采样”，而是空间上存在密度起伏和局部空洞。
  - 某些时刻如果整帧区域整体反射率偏低，这一帧的总点数也会明显下降。
  - 真实点云通常还会同时出现“近处密、远处稀”和“某些坡面成片缺点”，因为量程、入射角和局部坡面朝向会进一步改变有效回波概率。

2. 船体匀速前进会让海面点云在雷达坐标系中表现为匀速向后运动。
  - 从传感器视角看，同一片海面结构会持续向船尾方向退去。
  - 因此更真实的生成端不应只模拟 `z(x,y,t)` 起伏，还应允许点云采样位置或观测纹理在传感器坐标系内带有稳定平移速度。

3. 船体横摇和纵摇会叠加到点云观测上。
  - 这一点当前程序已经支持，通过 `rot_enable`、`rot_signal_mode` 等参数可对点云施加 roll/pitch 姿态扰动。
  - 后续若继续增强拟真度，应把这部分理解为“观测坐标系在运动”，而不只是海面在运动。

4. 工况命名建议优先使用“几级海况”这类定量描述。
  - 文档、脚本和实验记录中，建议直接写“3 级海况”“4 级海况”之类的目标等级，而不是只写“低/中/高/恶劣海况”。
  - 如果保留 `low/mid/high/severe` 作为内部代号，也应同时标注其对应的目标海况等级。

5. 真实天然海浪质点运动更接近“圆周畸变并带前向漂移”，不会严格回到原点。
  - 线性波模型常把质点轨迹近似为闭合圆或椭圆，但天然海浪更接近带有净漂移的畸变轨迹。
  - 如果后续要提高生成端真实感，应考虑把这种前向漂移和非闭合轨迹纳入观测模型，而不是只保留理想正弦叠加表面。

6. 激光雷达扫海面时会在空中产生噪点。
  - 飞沫、湿气、离群回波和多路径反射都可能形成悬空点。
  - 更真实的空中噪点通常集中在浪尖上方、船艏迎风方向和飞沫带附近，而不是整个空间均匀撒点，因此噪点最好具有空间相关性和方向性。

7. 真实海面不只有稀疏化，也会出现局部“高反射白沫区”。
  - 某些白沫区、碎浪区会让点云突然变密、变亮、变厚，局部统计容易被这些高反射区劫持。
  - 这类区域不应只用“保留更多点”来理解，还应看成一种局部观测分布被重新加权的现象。

8. 真实点云不会完美贴着单一数学波面。
  - 海面附近常会形成几厘米到几十厘米的厚层，来源包括测距噪声、浪沫、激光脚印尺寸和局部多路径。
  - 这个厚度会让海面看起来更“毛”，也会让基于局部平滑曲面的算法更容易受扰。

9. 真实海况常带有局部非平稳性。
  - 主浪与次浪、风浪与涌浪叠加、短时能量突增和浪群效应，会让局部海面在短时间内出现“更强、更乱、更碎”的观测表现。
  - 因此即使真值仍用固定分量叠加表达，观测层也最好允许这种短时局部增强和粗糙化。

可以把生成端建模目标分成两层：

- 第一层：当前代码已经能生成“理想海面 + 姿态扰动”的可控点云，适合做可重复算法验证。
- 第二层：如果目标是逼近真实船载激光雷达观测，则还需要继续叠加回波缺测、密度不均匀、整体后移、空中噪点以及非闭合质点运动等观测效应。

当前代码已经新增一个可开关的“观测效应模块”，用于在理想海面点云基础上叠加上述近似效应。默认 `obs_enable=false`，以保持旧实验的可重复性；需要拟真观测时再显式开启。

### 4.2 观测效应模块当前实现

当 `obs_enable=true` 时，生成端会在“理想海面采样完成后、姿态扰动与固定外参之前”叠加一层观测效应：

1. 回波缺测与密度不均匀。
  - 通过一个随空间位置缓慢变化的反射率场控制每个点的保留概率。
  - 同时支持“整帧弱回波”概率，用于模拟某些帧整体点数骤降。
  - 当前实现还额外叠加了量程衰减和坡面缺测近似，因此会同时出现“近处密、远处稀”和“某些坡面成片缺点”。

2. 整体后移。
  - 通过 `obs_ship_speed_mps` 在雷达坐标系内给点云施加随时间累积的后移量。

3. 非闭合质点运动近似。
  - 在理想 `(x,y)` 采样点上叠加一层水平轨道位移，并附加随时间积累的前向漂移项。
  - 这不是严格流体力学求解，而是一个面向观测拟真的轻量近似。

4. 白沫区高反射与海面厚层。
  - 会在局部高波峰区域估计白沫/碎浪区，使这些区域更容易保留、局部更厚。
  - 同时给海面增加基础厚层噪声，并在白沫区和突增强区进一步放大厚层与毛糙感。

5. 非平稳局部增强。
  - 会在缓慢变化的空间-时间场上制造局部短时增强区，让部分区域在短时间内表现得更强、更乱、更碎。

6. 空中噪点。
  - 不再只做全局均匀撒点，而是优先锚定在浪尖/白沫区附近，并对前向区域做偏置，形成更接近飞沫带的空间相关噪点。

## 5. 采样与数值实现

### 5.1 规则网格模式

当 `random_sampling=false`：

- 在 $x\in[0,L_x]$、$y\in[-W_y/2,W_y/2]$ 上按 `dx`、`dy` 构建网格。
- 预计算每个分量的空间项，降低每帧计算开销。

点数近似为：

$$
N_{grid}\approx\left(\left\lfloor\frac{L_x}{dx}\right\rfloor+1\right)\left(\left\lfloor\frac{W_y}{dy}\right\rfloor+1\right)
$$

### 5.2 随机采样模式

当 `random_sampling=true`：

- `uniform`：区域内均匀采样。
- `gaussian`：二维高斯采样（中心 `gaussian_center`，尺度 `gaussian_std`）。
- `mixture`：高斯 + 均匀混合，比例由 `mixture_ratio` 控制高斯占比。

`gaussian_truncate=true` 时会拒绝越界样本并重采样；为 `false` 时先采样后裁剪到边界。

`resample_each_frame=true` 时每帧重采样 `(x,y)`，否则点位固定仅 `z` 随时间变化。

## 6. 姿态扰动（旋转）

启用 `rot_enable=true` 后，点云可按随机姿态旋转，旋转顺序：

$$
R = R_z R_y R_x
$$

点变换为 `pts @ R^T`，并以 `sensor_msgs/Imu` 发布 `/wit/imu`。

当前实现行为说明：

- `rot_each_frame=true`：每帧重新采样 roll/pitch，yaw 固定为 0。
- `rot_each_frame=false`：保持常量转角。按当前代码初值，该常量默认为 `[0,0,0]`。

连续姿态模式（用于模拟真实平台晃动）：

- `rot_signal_mode=legacy`：兼容旧逻辑，沿用 `rot_each_frame` 和随机采样。
- `rot_signal_mode=sine`：低频正弦姿态，使用 `rot_sine_amp_deg` 与 `rot_sine_freq_hz`。
- `rot_signal_mode=random_walk`：随机游走姿态，步长由 `rot_walk_step_deg` 控制，范围由 `rot_max_deg` 限幅。

当前默认值为 `rot_each_frame=true`，即默认每帧更新姿态。

当 `rot_enable=false` 时，节点不再注入随机姿态扰动，但仍会向 `/wit/imu` 发布单位四元数，避免下游重建端因等待 IMU 而停止更新。

零位相关行为：

- `rot_zero_enable=true` 时，生成端会在本地估计零位并用于点云姿态（零位就绪后输出相对姿态到点云变换分支）。
- `rot_publish_relative_imu=false`（默认）时，`/wit/imu` 始终发布原始真实姿态，适合重建端同时独立做 `imu_zero_enable=true` 标定。
- `rot_publish_relative_imu=true` 时，`/wit/imu` 在零位就绪后改为发布相对姿态；此模式下若重建端也开 `imu_zero_enable`，会产生重复去零位。

## 7. 固定外参变换（新增）

除随机姿态扰动外，节点在发布前还会对点云施加固定外参变换：

- 绕 y 轴旋转 `fixed_rot_y_deg`（默认 `-15.0` 度）。
- z 方向平移 `fixed_z_offset_m`（默认 `-10.0` 米，向下）。

当 `rot_enable=true` 且 `fixed_transform_enable=true` 时，执行顺序为：

1. 先应用随机姿态旋转（`Rz*Ry*Rx`）。
2. 再应用固定外参变换（绕 y 轴 + z 平移）。

`rot_enable` 与 `fixed_transform_enable` 是独立开关：

- `rot_enable` 仅控制随机姿态扰动（roll/pitch）。
- `fixed_transform_enable` 仅控制固定外参变换（`fixed_rot_y_deg` 与 `fixed_z_offset_m`）。

如果你需要完全关闭固定外参，请设置：

```bash
_fixed_transform_enable:=false
```

## 8. 参数总表（与代码默认值对齐）

### 8.1 基础与输出

| 参数 | 类型 | 默认值 | 说明 |
|---|---|---|---|
| `~topic` | string | `/livox/lidar` | 点云发布话题 |
| `~frame_id` | string | `livox_frame` | 点云坐标系 |
| `~rate` | float | `10.0` | 发布频率 Hz |
| `~params_topic` | string | `/wave/params_gen` | 分量参数话题 |
| `~summary_topic` | string | `/wave/summary_gen` | 统计量话题 |
| `~rot_topic` | string | `/wit/imu` | 转角话题（`sensor_msgs/Imu`） |
| `~image_name_topic` | string | `/wave/image_name` | 图片名话题（`std_msgs/String`） |
| `~image_name_rate` | float | `10.0` | 图片名发布频率 Hz |

### 8.2 空间域与采样

| 参数 | 类型 | 默认值 | 说明 |
|---|---|---|---|
| `~length_x` | float | `80.0` | x 方向长度 m |
| `~width_y` | float | `30.0` | y 方向宽度 m |
| `~dx` | float | `0.25` | 规则网格 x 分辨率 m |
| `~dy` | float | `0.25` | 规则网格 y 分辨率 m |
| `~random_sampling` | bool | `false` | 是否使用随机采样 |
| `~n_points` | int | `20000` | 随机采样点数 |
| `~sample_seed` | int | `42` | 随机采样种子 |
| `~sampling_mode` | string | `gaussian` | `uniform/gaussian/mixture` |
| `~resample_each_frame` | bool | `false` | 随机采样点是否每帧重采样 |

### 8.3 高斯与混合采样

| 参数 | 类型 | 默认值 | 说明 |
|---|---|---|---|
| `~gaussian_center` | list[2] | `[length_x*0.6, 0.0]` | 高斯中心 `(cx, cy)` |
| `~gaussian_std` | list[2] | `[length_x*0.15, width_y*0.2]` | 高斯标准差 `(sx, sy)` |
| `~mixture_ratio` | float | `0.7` | 混合模式中高斯占比 |
| `~gaussian_truncate` | bool | `true` | 是否拒绝越界样本并重采样 |

### 8.4 波分量与相位

| 参数 | 类型 | 默认值 | 说明 |
|---|---|---|---|
| `~components` | list | 见代码内置样例 | 分量格式 `[amp, wl, period, dir_deg, phase0]` |
| `~phase_random` | bool | `false` | 是否随机化初始相位 |
| `~phase_seed` | int | `1` | 相位随机种子 |

### 8.5 姿态扰动

| 参数 | 类型 | 默认值 | 说明 |
|---|---|---|---|
| `~rot_enable` | bool | `true` | 是否启用旋转扰动 |
| `~rot_signal_mode` | string | `legacy` | 姿态模式：`legacy`/`sine`/`random_walk` |
| `~rot_max_deg` | list[3] | `[5.0, 5.0, 0.0]` | roll/pitch 最大绝对角度，yaw 固定为 0 |
| `~rot_seed` | int | `7` | 姿态随机种子 |
| `~rot_each_frame` | bool | `true` | 是否每帧重采样姿态 |
| `~rot_sine_amp_deg` | list[3] | `[2.0, 2.0, 0.0]` | `sine` 模式下 roll/pitch 振幅（度） |
| `~rot_sine_freq_hz` | list[3] | `[0.05, 0.07, 0.0]` | `sine` 模式下 roll/pitch 频率（Hz） |
| `~rot_walk_step_deg` | list[3] | `[0.15, 0.15, 0.0]` | `random_walk` 模式每帧随机步长标准差（度） |
| `~rot_zero_enable` | bool | `false` | 是否启用生成端零位标定 |
| `~rot_zero_init_samples` | int | `30` | 生成端零位标定样本数 |
| `~rot_publish_relative_imu` | bool | `false` | 是否在零位就绪后把 `/wit/imu` 切为相对姿态（默认保持原始姿态） |

### 8.6 固定外参变换（新增）

| 参数 | 类型 | 默认值 | 说明 |
|---|---|---|---|
| `~fixed_transform_enable` | bool | `true` | 是否启用固定外参变换（与 `~rot_enable` 独立） |
| `~fixed_rot_y_deg` | float | `-15.0` | 发布前固定绕 y 轴旋转角度（度） |
| `~fixed_z_offset_m` | float | `-10.0` | 发布前固定 z 方向平移（米，负值向下） |

### 8.7 观测效应模块（新增）

| 参数 | 类型 | 默认值 | 说明 |
|---|---|---|---|
| `~obs_enable` | bool | `false` | 是否启用观测效应模块 |
| `~obs_reflectivity_enable` | bool | `true` | 是否启用反射率驱动的缺测/密度不均 |
| `~obs_reflectivity_field_scale_xy` | list[2] | `[18.0, 8.0]` | 反射率场在 x/y 方向的变化尺度（m） |
| `~obs_keep_ratio_min` | float | `0.35` | 最低保留比例，值越小缺测越明显 |
| `~obs_keep_ratio_max` | float | `1.0` | 最高保留比例 |
| `~obs_frame_dropout_prob` | float | `0.08` | 整帧弱回波概率 |
| `~obs_frame_dropout_scale_min` | float | `0.15` | 触发整帧弱回波时的最小缩放系数；调到很小可产生几十点级超稀疏帧 |
| `~obs_frame_dropout_scale_max` | float | `0.55` | 触发整帧弱回波时的最大缩放系数 |
| `~obs_range_decay_ref_m` | float | `45.0` | 量程衰减参考距离，越小越容易出现“近密远疏” |
| `~obs_slope_drop_scale` | float | `0.55` | 坡面缺测强度尺度，越小越容易出现成片坡面缺点 |
| `~obs_ship_speed_mps` | float | `0.0` | 雷达坐标系中的海面后移速度（m/s） |
| `~obs_particle_motion_enable` | bool | `true` | 是否启用非闭合质点运动近似 |
| `~obs_particle_orbit_scale` | float | `0.35` | 水平轨道位移比例 |
| `~obs_particle_drift_scale` | float | `0.04` | 前向漂移强度 |
| `~obs_foam_enable` | bool | `true` | 是否启用白沫/碎浪高反射区近似 |
| `~obs_foam_field_scale_xy` | list[2] | `[12.0, 5.0]` | 白沫区空间变化尺度（m） |
| `~obs_foam_z_quantile` | float | `0.88` | 用于估计高波峰/白沫区的 z 分位数 |
| `~obs_surface_thickness_enable` | bool | `true` | 是否启用海面厚层噪声 |
| `~obs_surface_thickness_sigma_m` | float | `0.03` | 基础海面厚层标准差（m） |
| `~obs_surface_thickness_foam_sigma_m` | float | `0.08` | 白沫区海面厚层标准差（m） |
| `~obs_nonstationary_enable` | bool | `true` | 是否启用非平稳局部增强 |
| `~obs_nonstationary_field_scale_xy` | list[2] | `[20.0, 7.0]` | 非平稳增强场尺度（m） |
| `~obs_nonstationary_burst_gain` | float | `0.18` | 局部短时增强强度 |
| `~obs_nonstationary_roughness_sigma_m` | float | `0.03` | 局部变乱/变碎额外粗糙度（m） |
| `~obs_air_noise_enable` | bool | `true` | 是否注入空中噪点 |
| `~obs_air_noise_ratio` | float | `0.01` | 空中噪点数量相对海面点数的比例 |
| `~obs_air_noise_count` | int | `0` | 额外固定注入的空中噪点数量 |
| `~obs_air_noise_z_range` | list[2] | `[0.5, 3.0]` | 空中噪点 z 轴范围（m） |
| `~obs_air_noise_cluster_spread_xy` | list[2] | `[0.8, 0.5]` | 空中噪点簇在 x/y 方向的扩散尺度（m） |
| `~obs_air_noise_forward_bias` | float | `1.2` | 空中噪点向前向区域集中的偏置强度 |
| `~obs_air_noise_crest_offset_z` | list[2] | `[0.3, 1.2]` | 空中噪点相对浪尖锚点的抬升范围（m） |

## 9. components 配置规则

`parse_components` 支持每个分量最少 3 项：

- 3 项：`[amp, wl, period]`，方向和相位自动补 `0.0`。
- 4 项：`[amp, wl, period, dir_deg]`，相位自动补 `0.0`。
- 5 项：`[amp, wl, period, dir_deg, phase0]`。

非法输入（非列表/元组，或长度小于 3）会被忽略；若全部分量无效，节点报错并退出。

## 10. 评估链路中的推荐用法

### 9.1 在 `wave_reconstruction_eval.launch` 里使用多分量

设置：

- `gen_use_components_arg:=true`
- `gen_components:='[[...],[...]]'`

该模式会把完整分量数组透传给生成端节点。

### 9.2 批量脚本复用

仓库内脚本已采用上述方式（例如 `run_sig_irregular_realtime_batch.sh`、`run_zc_irregular_attachment_batch.sh`），可直接作为工况模板。

如果你需要把“采样模板静态偏置”和“观测层动态缺测”分开看，可以直接运行：

```bash
/home/ouc/catkin_ws/.venv/bin/python src/chapter10_tutorials/scripts/scan_wave_generator_coverage_baseline.py \
  --run-sec 1200 \
  --output-dir /home/ouc/catkin_ws/wave_eval/generator_coverage_scan_20260427
```

该脚本会对 `range decay` 与高斯采样中心做解耦扫描，输出固定 x 带的 `coverage_ratio` 时间序列图和 CSV，并打印每个采样模板对应的 `expected_band_weights`，供重建端 experimental local SIG 的 `sig_local_expected_band_weights` 直接使用。

现在如果不手填这组常数，experimental local SIG 会先尝试从 `/wave_irregular_publisher/*` 的采样模式、`gaussian_center`、`gaussian_std`、`obs_range_decay_ref_m`、`obs_ship_speed_mps` 以及重建端 `x_min/x_max` 自动推导 fixed-band 的 expected weight，把“采样几何分布”、`range decay` 的静态可见性、以及 ship-shift 叠加前向观测区裁剪后的长期占空一起折进模板；如果是实际观测数据、当前又没有实际扫描几何模板，则会退化成慢时标在线基线学习，用长期 band count 估计“几何期望覆盖”后再做 coverage-aware 修正。

`/wave/sig_local_band_diagnostics` 现在也会直接带出每带的 `effective_expected_weight`、`online_expected_weight`、`configured_expected_weight` 和 `online_frozen_flag`。当 fallback 在线基线满足冻结判据后，`online_frozen_flag` 会切到 `1`，后续权重先锁定；如果后续一段时间内观测分布相对冻结权重再次发生持续漂移，系统会自动解冻并恢复在线学习，待新分布重新稳定后再冻结。

与这套“先学一段，稳定后锁住；漂移变大再自动解冻重学”对应的参数除了原有的
`sig_local_expected_band_online_freeze_window_sec`、`sig_local_expected_band_online_freeze_std_thresh`、`sig_local_expected_band_online_freeze_drift_thresh` 外，还新增了：

- `sig_local_expected_band_online_unfreeze_window_sec`：冻结后用于观察是否发生持续漂移的时间窗。
- `sig_local_expected_band_online_unfreeze_drift_thresh`：冻结权重与近期观测均值之间允许的最大漂移；超过该阈值就自动解冻。

### 10.3 开启观测效应模块的示例

如果你要让生成端更接近真实船载激光雷达观测，可以在 launch 中显式开启：

```bash
source /home/ouc/catkin_ws/devel/setup.bash

roslaunch chapter10_tutorials wave_irregular_with_rviz.launch \
  obs_enable:=true \
  obs_ship_speed_mps:=1.5 \
  obs_keep_ratio_min:=0.20 \
  obs_frame_dropout_scale_min:=0.05 \
  obs_frame_dropout_scale_max:=0.30 \
  obs_range_decay_ref_m:=35.0 \
  obs_slope_drop_scale:=0.40 \
  obs_foam_enable:=true \
  obs_surface_thickness_sigma_m:=0.04 \
  obs_surface_thickness_foam_sigma_m:=0.10 \
  obs_nonstationary_burst_gain:=0.24 \
  obs_frame_dropout_prob:=0.15 \
  obs_air_noise_ratio:=0.02 \
  obs_air_noise_forward_bias:=1.5 \
  obs_particle_drift_scale:=0.06
```

### 10.4 正式推荐 preset：低空中噪点 + 20~200 点区间波动

如果目标是同时满足下面两点：

- 浪尖附近空中噪点尽量克制，不要明显盖过主波面；
- 单帧点数主要落在 `20~200` 区间内波动，便于做极稀疏观测条件下的算法验证；

建议直接使用下面这组已验证 preset：

```bash
source /home/ouc/catkin_ws/devel/setup.bash

roslaunch chapter10_tutorials wave_irregular_with_rviz.launch \
  obs_enable:=true \
  n_points:=320 \
  obs_ship_speed_mps:=1.2 \
  obs_keep_ratio_min:=0.08 \
  obs_frame_dropout_prob:=0.20 \
  obs_frame_dropout_scale_min:=0.20 \
  obs_frame_dropout_scale_max:=0.60 \
  obs_range_decay_ref_m:=55.0 \
  obs_slope_drop_scale:=0.70 \
  obs_surface_thickness_sigma_m:=0.02 \
  obs_surface_thickness_foam_sigma_m:=0.05 \
  obs_nonstationary_burst_gain:=0.12 \
  obs_nonstationary_roughness_sigma_m:=0.02 \
  obs_air_noise_ratio:=0.005 \
  obs_air_noise_cluster_spread_xy:='[0.6, 0.35]' \
  obs_air_noise_forward_bias:=1.1 \
  obs_air_noise_crest_offset_z:='[0.2, 0.8]'
```

这组参数的用途定位：

- `obs_air_noise_ratio=0.005`：把空中噪点压到更保守档位。
- `n_points=320`：先把原始随机采样点数压低到小样本量级，使最终点数上界自然落到两百点附近。
- `obs_frame_dropout_prob=0.20` + `obs_frame_dropout_scale_min/max=0.20/0.60`：保留一定整帧弱回波波动，但不再把点数打到个位数或十几点。
- `obs_keep_ratio_min=0.08`：把点数下界抬回到几十点区间，避免过度掉点。
- `obs_range_decay_ref_m=55.0`、`obs_slope_drop_scale=0.70`：保留近远稀疏与坡面缺测，但避免梯度过陡。
- `obs_surface_thickness_*` 与 `obs_nonstationary_*`：保持白沫区和局部毛糙感存在，但不过早糊掉主波面。

这组 preset 在一次 50 帧短验证中的结果为：

- `count_min = 27`
- `count_p05 = 65.55`
- `count_median = 170.5`
- `count_p95 = 191.2`
- `count_max = 196`

也就是说，它已经可以把单帧点数稳定压进 `20~200` 目标区间，同时保留低空中噪点与真实海况式的稀疏波动。

建议调参顺序：

1. 先调 `obs_ship_speed_mps`，让整体后移速度符合船速量级。
2. 再调 `obs_keep_ratio_min`、`obs_range_decay_ref_m` 和 `obs_slope_drop_scale`，控制“近密远疏”和坡面缺测。
3. 然后调 `obs_foam_*` 与 `obs_surface_thickness_*`，控制白沫区高反射、变厚和海面毛糙感。
4. 再调 `obs_air_noise_*`，让空中噪点更接近浪尖/飞沫带附近的空间相关分布。
5. 最后调 `obs_nonstationary_*` 与 `obs_particle_drift_scale`，增强局部短时更强、更乱、更碎的非平稳表现。

## 11. 性能建议

- 规则网格优先用于稳态评估，保证时域可重复性。
- 大场景下优先降低点数开销：
  - 规则网格：增大 `dx/dy`。
  - 随机采样：控制 `n_points` 并优先 `resample_each_frame=false`。
- 若重建端对近场更敏感，可用 `sampling_mode=mixture`，并提高 `mixture_ratio`。

## 12. 常见问题与排障

### 12.1 没有点云输出

- 检查 `~components` 是否被正确解析。
- 查看日志是否出现 `No valid components provided; nothing to publish`。

### 12.2 `/wave/summary_gen` 没有数据

- 该话题按连接触发发布，确认有订阅者。
- 用 `rostopic echo -n 1 /wave/summary_gen` 触发一次订阅可快速验证。

### 12.3 设置了 `rot_enable=true` 但角度一直是 0

- 当前默认即 `rot_each_frame=true`，会每帧更新随机角度。
- 若手动设置 `rot_each_frame=false`，则会保持常量角度（当前实现初值为 0）。

### 12.4 launch 传了 `gen_components` 但未生效

- 确认 `gen_use_components_arg:=true`。
- 确认 `gen_components` 是合法 YAML/rosparam 列表字符串。

### 12.5 点云整体看起来“下沉并前后倾斜”

- 这是固定外参变换生效后的预期现象。当前 launch 默认会应用 `-15°` + `-10m`，与 `rot_enable` 是否开启无关。
- 如需完全关闭固定外参，请设置 `_fixed_transform_enable:=false`。

## 13. 示例工况（离散分量输入）

以下示例可直接用于 `gen_components`。实际项目中建议优先按“目标海况等级”命名和归档，而不是只用“低/中/高海况”这类定性标签。

### 工况 A（目标海况等级示例 1）

```text
[[0.10,47.0,5.5,-6.0,0.0],[0.08,39.0,5.0,8.0,0.0],[0.07,30.0,4.4,3.0,0.0],[0.06,58.0,6.1,-12.0,0.0],[0.05,70.0,6.7,10.0,0.0]]
```

### 工况 B（目标海况等级示例 2）

```text
[[0.18,100.0,8.0,18.0,0.0],[0.15,81.0,7.2,25.0,0.0],[0.13,125.0,9.0,12.0,0.0],[0.11,156.0,10.0,30.0,0.0],[0.10,64.0,6.4,5.0,0.0],[0.09,196.0,11.2,22.0,0.0]]
```

### 工况 C（目标海况等级示例 3）

```text
[[0.28,156.0,10.0,-28.0,0.0],[0.24,125.0,9.0,-35.0,0.0],[0.22,196.0,11.2,-20.0,0.0],[0.18,225.0,12.0,-40.0,0.0],[0.16,100.0,8.0,-15.0,0.0],[0.14,64.0,6.4,-5.0,0.0]]
```

## 14. 备注

- 本节点是“离散分量驱动”的生成器，不直接内置 PM/JONSWAP 谱采样器。
- 若需要严格谱一致性，建议先离线按目标谱采样出离散分量，再写入 `~components`。
