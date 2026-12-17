# wave_reconstruction 节点算法说明

## 节点目标
- 订阅 Livox 原始点云 `/livox/lidar` (sensor_msgs/PointCloud2)，该话题保持 raw，不在这里直接旋转。
- 可选订阅转角话题（默认 `/wit/imu`，类型 `sensor_msgs/Imu`），与点云时间同步后做反补偿。
- 点云绕 Y 轴顺时针旋转（默认 15°）。
- 每帧过滤 x 范围 [10,200] m（可用 `~x_min`/`~x_max` 调整）内的点。
- 采用三段流水线：A 前处理、B 计算、C I/O，队列统一丢旧保新。
- 通过 2D FFT 低通滤波估计方向谱，计算浪向、波高、周期并发布。
- 输出旋转/过滤后的点云和波要素，供 PlotJuggler 可视化。

## 话题接口
- 订阅
  - `/livox/lidar` : sensor_msgs/PointCloud2 (输入点云)
- 发布
   - `/livox/lidar_rotated` : sensor_msgs/PointCloud2 (x 过滤后再固定旋转的点云，先于补偿发布)
   - `/livox/lidar_compensated` : sensor_msgs/PointCloud2 (基于 `/livox/lidar_rotated` 再做姿态反补偿的点云，用于 B 队列)
   - `/livox/lidar_stage_b_input` : sensor_msgs/PointCloud2，**B 段 FFT 路径**实际输入点云；内容为 `points_fft`（经 z 预过滤 + MAD 过滤，再可选去均值（`stage_b_demean_enable`，默认 true）后）。需 `~publish_stage_b_input=true`，launch 默认 true。
     - **SIG 路径 / ZC 路径**的实际输入为 `points_sigzc`（与 FFT 同源，同样经 z 预过滤 + MAD，但**不做**去均值/去趋势，以保留时域绝对波面高度）；SIG 和 ZC **共用该点云，当前无单独发布话题**。如需调试可视化，同帧数据可通过 `/wave/source_best_cloud` 或 PCD 落盘（`~save_pcd=true`）查看。
   - `/livox/lidar_record_1hz` : sensor_msgs/PointCloud2 (由 `/livox/lidar` 节流得到的录包中继话题，默认约 1Hz)
   - `/wave/params` : std_msgs/Float32MultiArray，顺序 `[dir_deg, height_m, period_s]`
   - `/wave/params_model` : std_msgs/Float32MultiArray，顺序 `[dir_deg, Hs_spec_m, period_s]`
   - `/wave/direction_spectrum` : std_msgs/Float32MultiArray，展平的 2D 频谱，layout.dim[0]=kx 方向，layout.dim[1]=ky 方向，尺寸均为 `grid_resolution`
   - `/wave/grid_stats` : std_msgs/Float32MultiArray，顺序 `[res, fill_ratio, mean_count, area_m2, total_points, used_points]`
   - `/wave/diagnostics` : std_msgs/Float32MultiArray，顺序 `[fill_ratio, mean_count, used_ratio]`（需 `~publish_diagnostics=true`）
   - `/wave/debug_stats` : std_msgs/Float32MultiArray，长度 11，顺序 `[skip_x_empty, skip_prefilter_empty, skip_mad_empty, skip_min_points, skip_publish_gate, soft_published, last_fill, last_mean, last_used, last_res, last_total]`（需 `~publish_debug_stats=true`）
   - `/wave/params_model` : std_msgs/Float32MultiArray，顺序 `[dir_deg, Hs_spec_m, period_s]`（需 `~publish_model_params=true`）
   - `/wave/params_zc` : std_msgs/Float32MultiArray，零上跨法输出 `[Hs_h13_m, Tp_spec_s, Hm0_spec_m, n_waves, valid_probes]`，其中 `Hs_h13` 为 top-1/3 波高，`Tp_spec` 为谱峰周期，`Hm0_spec` 为一侧谱积分 $4\sqrt{m_0}$
   - `/wave/params_sig` : std_msgs/Float32MultiArray，显著波高输出 `[Hs_sig, A_sig, tide, n_probe]`
   - `/wave/params_sig_local` : std_msgs/Float32MultiArray，分距离段显著波高输出 `[Hs_sig_local_m, A_sig_local_m, tide_m, valid_bands, n_points]`（需 `~sig_local_enable=true`）
   - `/wave/sig_local_band_diagnostics` : std_msgs/Float32MultiArray，逐频段诊断信息，含长窗/近窗幅值、覆盖率、期望权重等（需 `~sig_local_enable=true`）
   - `/wave/zc_probe_diagnostics` : std_msgs/Float32MultiArray，多探针 ZC 诊断 `[probe_x_m, probe_y_m, samples, probe_idx, valid_probes, n_waves, fused_h13_m, fused_hm0_spec_m]`
   - `/wave/reconstruction_error` : std_msgs/Float32MultiArray，顺序 `[rmse_m, mae_m, median_m, count]`（需 `~publish_error=true`）
   - `/wave/model_params` : std_msgs/Float32MultiArray，单一正弦模型参数 `[amp, kx_cpm, ky_cpm, omega_rad, phi]`（需 `~publish_wave_model=true`）
   - `/wave/model_cloud` : sensor_msgs/PointCloud2，单一正弦模型的可视化点云（需 `~publish_wave_model_cloud=true`）
   - `/wave/reconstruction_timing` : std_msgs/Float32MultiArray，各阶段耗时统计
   - `/wave/source_best_cloud` : sensor_msgs/PointCloud2，与重建同源的最佳帧点云（需 `~publish_source_best_cloud=true`）
   - `/wave/reconstructed_cloud` : sensor_msgs/PointCloud2，重构网格转点云（需 `~publish_reconstructed_cloud=true`）
   - `/wave/reconstructed_marker` : visualization_msgs/MarkerArray，重构网格可视化（需 `~publish_reconstructed_marker=true`）

## 参数配置

### 一、必调参数（现场首先修改，快速适配环境）

#### 点云与旋转
- `~rotation_deg` (float, 默认 60.0): 静态安装纵倾角（绕 Y 轴）。现场 Livox 安装纵倾 60°；动态纵摇/横摇由 IMU（`~rot_topic`，默认 `/livox/imu`）实时补偿。该固定倾角由 ROS `tf2_ros.StaticTransformBroadcaster` 发布为静态变换 `livox_tilted -> livox_frame`，旋转矩阵由 `tf.transformations.rotation_matrix` 生成。
- `~x_min`/`~x_max` (float, 默认 -inf/+inf = **不裁剪**): 原始点云 x 方向距离窗口，先过滤再做固定旋转。默认不裁剪即全视场；需要避开栏杆(近端)或稀疏区(远端)时再显式给出，如 `x_min:=2.0 x_max:=100.0`。
- `~reconstruction_method` (str, 默认 `fft`): 重构算法选择，可选 `fft`/`grid`/`mls`/`spec_ls`/`poisson`/`neural`。
- `~fft_filter` (str, 默认 `gaussian`): FFT 频域滤波类型，`ideal`（理想截止）或 `gaussian`（高斯渐变）。
- `~fit_only_mode` (bool, 默认 False): 仅执行拟合路径，跳过 SIG/ZC 估计及完整波参发布。

#### 录包与实时记录
- `~record_cloud_hz` (float, 默认 1.0): 中继点云发布频率（Hz），决定录包密度。调整此值改变磁盘增长速率。
- `~record_cloud_topic` (默认 `/livox/lidar_record_1hz`): 中继点云输出话题名。
- `~record_bag_topic` (默认 `~record_cloud_topic`): rosbag 实际录制的话题（通常与上者相同）。
- `~record_save_bag`/`~record_save_csv` (默认 True): 分别控制是否保存 bag/CSV 文件。
- `~csv_sync_enable` (bool, 默认 True): 启用 CSV 同步门控。若想所有帧都写入 CSV 则改 False，但可能数据不对齐。
- `~csv_sync_slop` (float, 默认 0.5): CSV 多源时间对齐容差（秒）。若日志频繁"CSV 同步等待中"，建议 0.5~2.0。
- `~csv_sync_require_image` (bool, 默认 True): 是否要求图片时间戳参与 CSV 对齐。若现场无图片流，改 False。
- `~csv_sync_require_model` (bool, 默认 False): 是否要求模型参数参与对齐。通常保持 False。

#### 算法开关（按需启用）
- `~zc_enable` (bool, 默认 True): 启用零上跨(ZC)法波高与周期估计。
- `~sig_enable` (bool, 默认 True): 启用显著波高(SIG)与潮位估计。
- `~sig_local_enable` (bool, 代码默认 True，launch 默认 False): 启用分距离段显著波高估计（sig_local）。若现场无分段需求建议保持 False。
- `~save_pcd` (bool, 默认 False): 是否保存 B 队列输入点云的 PCD 文件。
- `~pcd_path` (默认 `/tmp/livox_rotated.pcd`): PCD 保存路径（默认路径名沿用历史）。

### 二、进阶参数（算法微调，不经常改）

#### 网格与 FFT 配置
- `~grid_resolution` (int, 默认 128): FFT 初始栅格分辨率 (点/边)。点云稀疏时可改 64；精度要求高时改 256。
- `~cutoff` (float, 默认 0.2): 低通滤波器归一化截止频率 (0~0.5)。小值保留低频；大值保留更多细节。
- `~adaptive_grid_enable` (bool, 默认 True): 是否启用自适应分辨率（点数不足时自动减半）。

#### 三段流水线参数（A/B/C）
- `~fft_worker_enable` (bool, 默认 True): 是否启用 Stage B 计算线程。
- `~fft_worker_queue_size` (int, 默认 1): Stage B 队列长度，建议保持 1（实时优先，丢旧保新）。
- `~compute_worker_threads` (int, 默认 1): Stage B 线程数，建议 1，最多 2。
- `~io_queue_size` (int, 默认 2): Stage C 队列长度，满时覆盖最旧项。
- `~csv_batch_flush_sec` (float, 默认 0.2): Stage C 批写触发时间阈值。
- `~csv_batch_size` (int, 默认 20): Stage C 批写触发条数阈值。

#### 自适应边界与栅格
- `~adaptive_bbox_enable` (bool, 默认 True): 启用自适应包围盒选择。
- `~adaptive_bbox_min_coverage` (float, 默认 0.7): 自适应边界最小覆盖率(0~1)。
- `~min_bbox_area` (float, 默认 1.0): 最小包围盒面积(m²)。
- `~adaptive_min_fill` (float, 默认 0.25): 栅格填充率下限，不足则减半分辨率。
- `~adaptive_min_mean` (float, 默认 1.0): 栅格均值点数下限，不足则减半分辨率。
- `~adaptive_min_res` (int, 默认 8): 自适应栅格最小边长(点)。

#### 预过滤（稀疏点云可启用）
- `~prefilter_enable` (bool, 默认 False): 启用公共预过滤模块。启用后会先做判脏，再决定本帧是否执行高点裁剪/MAD。
- `~prefilter_z_low_pct`/`~prefilter_z_high_pct` (float, 默认 0/100): z 分位参数（当前策略仅使用 `prefilter_z_high_pct`，只裁掉高点，不裁低点）。
- `~prefilter_mad_enable` (bool, 默认 False): 允许公共预过滤模块在“重度脏帧”时启用 MAD。
- `~prefilter_mad_k` (float, 默认 3.0): MAD 异常值倍数阈值。
- `~prefilter_fallback_enable` (bool, 默认 True): 若过滤过严导致空帧，允许回退到更宽松策略（分位改为 `[0.5, 99.5]`，MAD 全空时保留分位结果）。
- `~prefilter_dirty_enable` (bool, 默认 True): 启用判脏逻辑。关闭后恢复“只要 prefilter_enable=true 就总是预过滤”的旧行为。
- `~prefilter_dirty_tail_mad_k` (float, 默认 3.5): 高尾候选阈值，按 `median + k * 1.4826 * MAD` 构造。
- `~prefilter_dirty_grid_size_m` (float, 默认 0.75): 计算高尾空间连通性时的 XY 栅格边长。
- `~prefilter_dirty_*_score_*` (float): dirty score 各分量的归一化阈值，分别用于高尾比例、空间连通比、跨帧持续率。
- `~prefilter_dirty_filter_score_threshold` (float, 默认 0.35): dirty score 超过该值才开启单侧高点裁剪。
- `~prefilter_dirty_mad_score_threshold` (float, 默认 0.65): dirty score 超过该值且 `prefilter_mad_enable=true` 时再叠加 MAD。
- `~prefilter_dirty_history_size` (int, 默认 2): 跨帧持续率使用的历史帧数。

#### 转角补偿同步（若有 IMU 转角输入）
- `~rot_compensate_enable` (bool, 默认 True): 启用转角反补偿。
- `~rot_sync_enable` (bool, 默认 True): 启用点云与转角时间同步（message_filters）。
- `~rot_sync_slop` (float, 默认 0.08): 点云-转角时间容差(秒)。
- `~rot_topic` (默认 `/livox/imu`): 转角输入话题。默认口径（`rot_compensate_frame=sensor`）使用完整姿态，不再丢弃 yaw。
- `~rot_compensate_frame` (str, 默认 `sensor`): 补偿矩阵口径。`sensor` = M = R_static · R_IMU，对任意安装倾角精确摆平（IMU 与雷达同体时必须用）；`tilt` = 历史口径，仅用 roll/pitch 欧拉角，要求 IMU 近似水平安装。
- `~imu_attitude_source` (str, 默认 `auto`): 姿态来源。`auto` 有四元数就用、否则用 `gyro + accel` 互补滤波；Livox 驱动 `/livox/imu` 不带 orientation（恒为全零），会自动走滤波。
- `~imu_attitude_kp` / `~imu_attitude_ki` (默认 0.2 / 0.0): 互补滤波重力校正增益；kp 越小重力越“慢”，波浪频段越由陀螺主导。
- `~rot_msg_type` (str, 默认 `auto`): 转角消息类型，`auto`（按话题名推断）/`imu`（sensor_msgs/Imu）/`float32multiarray`。话题为 `/wit/imu` 时自动识别为 Imu。
- `~rot_sync_allow_headerless` (bool, 默认 True): 允许无 Header 的转角消息参与同步。
- `~imu_zero_enable` (bool, 代码默认 True，launch 默认 **True**): 启用 IMU 启动零位标定。启动后先采样若干帧作为参考姿态，再使用相对角度补偿。
- `~imu_zero_init_samples` (int, 代码默认 30，launch 默认 100): 零位初始化采样帧数。值越大越稳，但补偿开始会更晚。
- `~imu_zero_from_imu_only` (bool, 默认 True): 仅在 IMU 消息路径执行零位标定。若设为 False，float32 角度输入也可参与零位采样。
- `~pose_tf_enable` (bool, 默认 True): 使用 ROS TF 发布固定倾角/动态位姿补偿。固定倾角发布为静态变换 `tilt_frame -> lidar_frame`，IMU 动态姿态发布为动态变换 `level_frame -> tilt_frame`；置 False 时仅保留内部矩阵计算，不额外发布 TF。
- `~pose_tf_lidar_frame` (str, 默认 `livox_frame`): 输入点云所在坐标系（固定倾角静态变换的子坐标系）。
- `~pose_tf_tilt_frame` (str, 默认 `livox_tilted`): 固定倾角旋转后的坐标系。
- `~pose_tf_level_frame` (str, 默认 `wave_level`): 动态姿态补偿后的水平坐标系。
- `~bow_heave_enable` (bool, 默认 **False**): 垂荡补偿总开关（当前默认关闭）。关闭时点云 z 不做任何垂荡平移、不创建积分器、不查询杠杆臂 TF，`heave_m` 恒为 0。需要时置 True 开启。
- `~imu_mount_position` (str, 默认 `bow`): IMU 安装位置。现场 IMU 已由船尾改到**船艏**，与 LiDAR 同处船艏，杠杆臂≈0，垂荡即 IMU 加速度积分结果；取 `stern` 为历史布置（IMU 在船尾驾驶室、LiDAR 在船艏）。
- `~bow_distance_m` (float, 默认 `nan`=按安装位置自动): 船尾安装时 IMU→LiDAR 的沿艏向距离；`bow` 时自动为 0，`stern` 时自动为 105.0（船长 210 m 的半长）。
- `~imu_heave_lever_from_tf` (bool, 默认 True): 杠杆臂垂向位移由 ROS tf2 查询（`wave_level -> livox_imu_lever` 的平移 z）计算；设 False 时退化为小角度解析式 `Lx·sin(pitch) - Ly·sin(roll)`。
- `~pose_tf_lever_frame` (str, 默认 `livox_imu_lever`): 承载 IMU→LiDAR 杠杆臂的静态坐标系（`tilt_frame -> lever_frame` 纯平移）。
- `~imu_heave_enable` (bool, 默认 False): 用 IMU 加速度频域两次积分估计垂荡（强度建议现场联调后开启）。关闭时垂荡补偿只剩杠杆臂项，IMU 在船艏时该值≈0。
- `~imu_heave_window_sec` (float, 默认 12.0): 积分滑窗长度，建议 ≥2 倍最大波周期。
- `~imu_heave_highpass_hz` (float, 默认 0.05): 高通截止频率，用于去除 IMU 零偏漂移与潮位长周期。
- `~imu_lever_arm_x_m` / `~imu_lever_arm_y_m` / `~imu_lever_arm_z_m` (float, 默认 `nan`=自动): IMU→LiDAR 在船体坐标系下的位移分量（x 艏向、y 左舷、z 向上）。船艏安装时自动为 0。
- `~image_sync_enable` (bool, 已废弃，兼容保留): **A 段不再使用此参数控制同步触发**；image_name 始终按异步订阅处理，仅用于 CSV 对齐。
- `~image_name_topic` (str, 默认 `/wave/image_name`): 图片名异步订阅话题。

#### A段到B段输入预处理（新增）
- `~stage_b_demean_enable` (bool, 默认 True): FFT 路径是否执行逐帧去均值（z 减去均值）。
- `~stage_b_detrend_enable` (bool, 默认 False): 兼容保留参数；当前 B 段不再使用逐帧去趋势。
- `~publish_stage_b_input` (bool, 默认 False): 发布 B 段 FFT 路径实际输入点云（`points_fft`）。
- `~stage_b_input_topic` (string, 默认 `/livox/lidar_stage_b_input`): B 段输入点云发布话题。

#### FFT 波高与周期估计
- `~peak_use_lp` (bool, 默认 True): 用低通谱求主峰，降低噪声干扰。
- `~peak_min_k_ratio`/`~peak_max_k_ratio` (float): 主峰波数搜索范围(相对 Nyquist)。
- `~peak_use_weighted` (bool, 默认 True): 主峰用能量质心估计，降低单点噪声偏差。
- `~peak_energy_ratio` (float, 默认 0.5): 用于质心计算的能量阈值（相对峰值）。
- `~wave_height_source` (默认 raw): 波高来源选择，`raw`/`lp`/`blend`。
- `~wave_height_blend` (float, 默认 0.4): `blend` 时的权重，越大越偏向 raw。
- `~wave_height_post_window` (int, 默认 1): 波高后处理平滑窗口(帧数)。
- `~wave_height_post_filter` (默认 mean): 平滑方式，`median`/`mean`。

#### 显著波高(SIG)配置
- 说明：SIG 现固定使用所有帧更新（`sig_use_all_frames` 已废弃，固定为 True）；探针机制用于 ZC 分支。
- `~sig_enable` (bool, 默认 True): 启用显著波高与潮位估计。
- `~sig_probe_step` (int, 默认 1): 探针采样步长(栅格点)。
- `~sig_probe_radius` (float, 默认 1.0): 探针邻域半径(m)。
- `~sig_window_sec` (float, 默认 300): 有义幅值统计时间窗(秒)。
- `~tide_window_sec` (float, 默认 600): 潮位滚动平均时间窗(秒)。
- `~sig_probe_mode` (默认 voxel): 探针构造模式，`grid`(网格中心)/`voxel`(体素，默认)。
- `~sig_probe_sigma` (float, 默认 0.5): 高斯权重尺度（米）。
- `~sig_probe_min_points` (int, 默认 6): 邻域最小点数。
- `~sig_probe_use_grid` (bool, 默认 False): 优先用低通重构面插值获取探针水位。
- `~sig_probe_use_gaussian` (bool, 默认 True): 若插值无效，回退到点云高斯权重估计。
- `~sig_fusion_mode` (默认 gaussian): 探针融合方式，`grid`/`gaussian`（默认）/`blend`。
- `~sig_fusion_weight` (float, 默认 0.5): 融合权重（blend 时生效，越大越偏向 gaussian）。
- `~sig_clip_low_pct`/`~sig_clip_high_pct` (float, 默认 0/100): 探针水位分位裁剪，抑制异常探针值。
- `~sig_frame_stat` (默认 mean): 帧内统计方式，`median`/`mean`（默认）/`trimmed`。
- `~sig_trim_ratio` (float, 默认 0.1): trimmed-mean 的裁剪比例。
- `~sig_outlier_method` (默认 std): 异常值剔除方式，`mad`/`std`（默认）。
- `~sig_outlier_k` (float, 默认 5.0): 异常值阈值倍数。
- `~sig_use_all_frames` (bool, 已废弃): SIG 现固定使用所有帧，此参数不再生效。
- `~sig_top_fraction` (float, 默认 0.333): 最高幅值占比（默认 1/3）。
- `~sig_voxel_size` (float, 默认 1.0): 体素边长（米）。
- `~sig_max_probes` (int, 默认 1200): 最多保留的探针数量（按体素点数排序）。
- `~sig_publish_period` (float, 默认 1.0): SIG 发布节流周期（秒）。

#### 零上跨(ZC)参数
- `~zc_enable` (bool, 默认 True): 启用零上跨法。
- `~zc_use_all_frames` (bool, 默认 True): ZC 使用所有帧更新（默认 True）。
- `~zc_window_sec` (float, 默认 600): 时间序列窗口大小(秒)。
- `~zc_probe_centers` (list, 默认 []): 多探针中心坐标 `[[x1,y1],[x2,y2],...]`；空表示自动单中心（中位 x/y）。
- `~zc_probe_radii` (list, 默认 [0.5, 1.0]): 多级探针半径列表(m)。
- `~zc_probe_min_points` (int, 默认 4): 探针邻域最少点数；同时作为稀疏帧判断基数（`sparse_thresh = max(10, zc_probe_min_points × 20)`，默认 80）。
- `~zc_use_peak_line` (bool, 默认 True): 是否用主峰行/列作为时间序列（**仅非稀疏帧**探针全失败时回退；稀疏帧已由全局中值直接替代，不再执行峰线兜底）。
- `~zc_line_axis` (str, 默认 `auto`): 峰值行/列选择方式，`auto`/`x`/`y`。
- `~zc_series_mode` (str, 默认 `median`): 同帧内探针水位融合方式；稀疏帧时对全域 z 同样按此模式取值（median 或 mean）。
- `~zc_min_period`/`~zc_max_period` (float, 默认 2.0/20.0): 有效零上跨周期范围(秒)。
- `~zc_smooth_window` (int, 默认 3): 序列平滑窗口。
- `~zc_tp_mean_coeff` (float, 默认 1.2): 谱峰周期放大系数，`Tp = 平均零上跨周期 × 系数`。
- `~zc_min_waves` (int, 默认 20): 发布前最小有效波数。
- `~zc_min_waves_adaptive` (bool, 默认 True): 是否按海况自适应最小波数。
- `~zc_fusion_mode` (str, 默认 `adaptive`): 多探针融合方式。
- `~zc_trim_ratio` (float, 默认 0.2): 截尾均值比例。
- `~zc_hs_median_window` (int, 默认 3): Hs 短窗中值滤波窗口。
- `~zc_h_upper_env_enable` (bool, 默认 True): 启用上包络约束，抑制 ZC 波高偏高的异常值。
- `~zc_publish_period` (float, 默认 1.0): ZC 发布节流周期（秒）。

> **稀疏帧全局中值模式（自动触发）**：当帧内有效点数 < `max(10, zc_probe_min_points × 20)`（典型值 80）时，**跳过逐探针半径循环**，直接将全域 z 中值/均值写入 probe_series[0]。这将每帧可用信息从探针区域的 1-3 个随机点提升到全域 28 个点，信噪比提高约 3 倍。稀疏帧不再执行峰线兜底，避免随机空间采样序列产生的零跨噪声。

#### 多帧点云积累参数（新增）
- `~cloud_accum_min_pts` (int, 默认 30): 稀疏帧阈值。有效点 < 此值时将帧压入积累缓冲区，待满足帧数后合并送 B 阶段。
- `~cloud_accum_max_frames` (int, 默认 3): 积累帧数上限。缓冲区达到此帧数时强制合并（vstack）并清空，送入 B 队列。典型效果：28 pts/帧 → 84 pts/帧，密度提升 3×。

#### SIG Hs 时序 rFFT 周期估算参数（新增）
- `~tp_sig_min_span_s` (float, 默认 60.0): Hs 时序 rFFT 估算 Tp 所需的最小时序跨度（秒）。缓冲数据不足此时长则返回 NaN。
- `~tp_sig_update_every` (int, 默认 15): rFFT 计算的帧节流，每 N 帧触发一次估算。减小可提高响应速度，增大可降低 CPU 占用。

#### 分距离段显著波高(sig_local)配置
- `~sig_local_enable` (bool, 代码默认 True，launch 默认 False): 启用分段 SIG 估计。
- `~sig_local_n_bands` (int, 默认 3): 距离段数量。
- `~sig_local_band_min_points` (int, 默认 6): 每段最少有效点数。
- `~sig_local_frame_min_points` (int, 默认 9): 每帧最少有效点数（低于则跳过 sig_local）。
- `~sig_local_series_min_frames` (int, 默认 12): 最少历史帧数（不足则不输出）。
- `~sig_local_band_x_min`/`~sig_local_band_x_max` (float, 默认同 `x_min`/`x_max`): 分段 x 范围。
- `~sig_local_front_band_correct_enable` (bool, 默认 True): 启用近端频段幅值修正。
- `~sig_local_front_band_count` (int, 默认 2): 执行近端修正的频段数量。
- `~sig_local_front_band_recent_amp_min` (float, 默认 0.35): 近端修正最小参考幅值(m)。
- `~sig_local_expected_band_weights` (list, 默认 []): 各频段期望权重，可手动指定或自动从采样模板估计。
- `~sig_local_expected_band_template_time_sec` (float, 默认 600.0): 采样模板时间窗(秒)，用于自动估计期望权重。
- `~sig_local_expected_band_online_window_sec` (float, 默认 600.0): 在线期望权重更新窗口(秒)。
- `~sig_local_expected_band_online_freeze_window_sec` (float, 默认 120.0): 在线权重冻结窗口(秒)。

#### UDP 波要素发送
- `~udp_enable` (bool, 默认 True): 启用重建结果 UDP 发送。
- `~udp_target_ip` (str, 代码默认 `192.168.10.100`，launch 默认 `192.168.30.152`): 目标接收端 IP。
- `~udp_target_port` (int, 默认 1234): 目标接收端端口。
- `~udp_send_period` (float, 代码默认 0.2，launch 默认 1.0): UDP 发送节流周期（秒）。

#### UDP 发送前处理流程（详细说明）

UDP 发送由 Stage C 独立 I/O 线程中的 `_try_send_udp_from_snapshot()` 负责，每次循环（约 10ms）触发一次节流检查。

**1. 波参来源选择**

三个字段分别来自不同估计方法，且固定取自"最新快照"（`latest_snapshot`）：

| UDP 字段 | 快照字段 | 来源算法 | 说明 |
|---------|---------|---------|------|
| `hs_m`（有义波高） | `snap.hs_sig` | **SIG 法**（时域统计） | 固定使用 SIG，不使用 ZC 融合值 |
| `tp_s`（谱峰周期） | 优先级链 | **ZC/SIG rFFT/空间 FFT** | 见下方"Tp 来源优先级"表格 |
| `dir_deg`（浪向） | `snap.dir_deg` | **空间 2D-FFT** | 由方向谱主峰角度得到 |

**2. 触发门限**

三个字段中**至少一个**为有限值（非 NaN/±Inf）时才执行发送，否则直接跳过本次。

**3. Tp 来源优先级**

`tp_s` 按以下优先级从快照字段选取（2.5–20 s 范围外视为无效）：

| 场景 | 优先顺序 |
|------|---------|
| ZC 可信（`valid_probes ≥ 2`） | `tp_zc`（ZC 探针时域 rFFT）→ `tp_sig`（SIG Hs 时序 rFFT）→ `tp_fft`（空间 2D-FFT） |
| ZC 不可信（`valid_probes < 2`） | `tp_fft`（空间 2D-FFT）→ `tp_sig`（SIG Hs 时序 rFFT）→ `tp_zc`（ZC 探针时域 rFFT） |

- `tp_zc`：由各探针时间序列做 rFFT 后取能量峰值频率，跨探针融合（`fused_tp_spec`）
- `tp_sig`：由 SIG Hs 时序缓冲区（~600 s @ 15Hz）均匀重采样 → 汉宁窗 → rFFT → [1/20, 1/2.5] Hz 波段取峰（`snap.tp_sig_s`）
- `tp_fft`：由空间 2D-FFT 方向谱积分得到的谱峰周期（`snap.tp_fft`）

**4. NaN 保持策略（hold-last）**

若当前快照中某字段为 NaN（对应算法尚未收敛或无数据），则用**上一次成功发送的值**填充，避免接收端收到无意义数值：

```
tp_send  = snap.tp_spec  if isfinite(snap.tp_spec)  else last_udp_tp_s
hs_send  = snap.hs_sig   if isfinite(snap.hs_sig)   else last_udp_hs_m
dir_send = snap.dir_deg  if isfinite(snap.dir_deg)  else last_udp_dir_deg
```

若保持值也为 NaN（节点刚启动、从未有有效值），则最终填 `0.0`。

**5. 报文格式**

固定格式 ASCII 字符串，由 `WaveUdpSender.build_payload()` 生成：

```
$WAVE,{tp_s:.3f},{hs_m:.3f},{dir_deg:03d}
```

- `tp_s`：谱峰周期（秒），保留 3 位小数
- `hs_m`：有义波高（米），保留 3 位小数
- `dir_deg`：浪向（°），四舍五入取整后模 360，3 位补零（如 `007`、`090`、`270`）
- 编码：ASCII，UDP，无换行符、无校验和

示例报文：`$WAVE,8.124,1.532,047`

**6. 节流与发送（1Hz 机制说明）**

- `~udp_send_period`（launch 默认 1.0s）控制实际发送频率。
- Stage C 循环每 **10ms** 执行一次，每次都调用 `_try_send_udp_from_snapshot()`，但函数内首先检查距上次发送是否已超过 `udp_send_period`，未到则直接返回，**不发送**。
- 在这 1s 的等待期内，Stage B（按激光帧率约 10Hz 更新）会持续覆盖 `latest_snapshot`。到达 1s 时，Stage C 取的是**此刻最新的一个快照**（最后更新值），既不排队、也不平均，仅保留最近结果。
- 发送成功后更新 `last_udp_tp_s`、`last_udp_hs_m`、`last_udp_dir_deg` 和 `last_udp_send_time`（用于下次保持）。
- 发送失败（网络异常）不更新保持值，下次仍尝试用相同值重发。

**7. 同步发布 ROS 话题**

无论 UDP 是否发送成功，都同步发布 `/wave/params_udp`（std_msgs/Float32MultiArray，顺序 `[tp_s, hs_m, dir_deg]`），内容与 UDP 报文**完全一致**，供 PlotJuggler 等工具订阅对比。

### 三、排障参数（调试与故障排查）

#### 日志与诊断
- `~publish_diagnostics` (bool, 默认 False): 发布 `/wave/diagnostics` 诊断消息。
- `~publish_debug_stats` (bool, 默认 False): 发布 `/wave/debug_stats` 调试统计消息。
- `~publish_error` (bool, 默认 False): 发布 `/wave/reconstruction_error` 重构误差。
- `~publish_model_params` (bool, 默认 False): 发布 `/wave/params_model` 谱能量估计参数。
- `~publish_source_best_cloud` (bool, 默认 False): 发布 `/wave/source_best_cloud` 与重建同源点云。
- `~publish_reconstructed_cloud` (bool, 默认 False): 发布 `/wave/reconstructed_cloud` 重构网格点云。
- `~publish_reconstructed_marker` (bool, 默认 False): 发布 `/wave/reconstructed_marker` 重构网格 Marker。
- `~publish_wave_model` (bool, 默认 False): 发布 `/wave/model_params` 正弦模型参数。
- `~publish_wave_model_cloud` (bool, 默认 False): 发布 `/wave/model_cloud` 正弦模型可视化点云。
- `~adaptive_bbox_debug` (bool, 默认 False): 启用自适应边界调试日志，输出每个候选框的评分。
- `~grid_warn_min_fill` (float, 默认 0.3): 栅格填充率告警阈值。低于此值打印 WARN 日志。

#### 发布门限（控制何时发布估计结果）
- `~publish_min_fill`/`~publish_min_mean`/`~publish_min_used` (float, 默认 0.5/3.0/30): 主门限，不满足则不发布任何估计。
- `~publish_soft_fill`/`~publish_soft_mean`/`~publish_soft_used` (float, 默认 0.25/1.0/10): 软门限，满足则发布但标记"soft 路径"。
- `~publish_soft_enable` (bool, 默认 True): 启用软发布(soft 路径)。

#### 点数过滤
- `~min_points` (int, 默认 30): 最小有效点数threshold。
- `~min_points_soft` (int): 软门限点数，默认 max(5, min_points/2)。

#### 预处理兜底
- `~prefilter_fallback_enable` (bool, 默认 True): 若预过滤结果为空，放宽分位条件重试。

#### 记录细节
- `~record_bag_external` (bool, 默认 True): 使用外部 rosbag record 进程(避免阻塞)。
- `~record_bag_split_enable` (bool, 默认 True): 启用 bag 文件切片。
- `~record_bag_split_duration` (int, 默认 600): bag 切片时长(秒)。
- `~record_csv_queue_size` (int, 默认 2048): CSV 异步写队列大小。
- `~record_csv_flush_interval` (float, 默认 0.2): CSV 刷盘周期(秒)。
- `~save_period` (float): 点云 PCD 最小保存间隔（秒）。


## 算法流程（A/B/C 三段流水线）

```mermaid
flowchart LR
   A0[/livox/lidar + IMU/] --> A1[Stage A 主入口]
   A1 --> A2[x窗口过滤]
   A2 --> A3[固定 Y 轴旋转<br/>tf2 静态变换]
   A3 --> A4[/立即发布 /livox/lidar_rotated/]
   A4 --> A5[姿态补偿 若开启<br/>tf2 动态变换]
   A5 --> A6[/可选发布 /livox/lidar_compensated/]
   A6 --> A7[Stage A 发布后路径 预过滤/MAD]
   A7 --> A8{有效点 < cloud_accum_min_pts?}
   A8 --是--> A9[多帧积累缓冲\n满足 max_frames 后 vstack 合并]
   A9 --> A10[[B 队列 maxlen=1]]
   A8 --否--> A10

    A10 --> B1[Stage B 计算线程: FFT/波参/SIG/ZC]
    B1 --> B2[/发布 params/spectrum/marker/error/]
    B1 --> B3[[C 队列 maxlen=2 快照]]

    B3 --> C1[Stage C I/O 线程: CSV 批写 + UDP 节流发送]
    C1 --> C2[/CSV 文件 + UDP 输出/]
```

1) Stage A（实时前处理，绝不等待 B）：
   - 主链路顺序：解码点云 → x 窗口过滤 → 固定旋转 → 发布 `/livox/lidar_rotated`。
   - 若开启补偿且结果有效，再基于 `/livox/lidar_rotated` 发布 `/livox/lidar_compensated`。
   - 补偿分支以 `rotated` 结果为基础生成；随后对 `compensated` 分支执行预过滤/MAD，若补偿不可用则回退到 `rotated` 分支。
   - **多帧积累**：预过滤后如有效点 < `cloud_accum_min_pts`（默认 30），当前帧压入缓冲区；累积到 `cloud_accum_max_frames`（默认 3）帧后 vstack 合并送入 B 队列，否则清空缓冲区直接送入。典型效果：28 pts/帧 × 3 帧 → 84 pts/帧，密度提升 3×，引入延迟 ≈ 1/3 s << Tp = 7 s。
   - 队列满时覆盖旧帧（丢旧保新）。

2) Stage B（计算线程，建议 1 线程）：
   - 从 B 队列取最新帧（即 Stage A 预过滤后的 `compensated` 分支；补偿不可用时回退到 `rotated`），执行 FFT/方向谱/波参/SIG/ZC。
   - 发布重建与诊断话题。
   - 生成最新快照（非原始大对象）推入 C 队列。

3) Stage C（独立 I/O 线程）：
   - CSV 采用批量写盘（默认 0.2s 或 20 条触发 flush）。
   - UDP 按 `udp_send_period` 节流，从“最新快照”发送，不阻塞 A/B。
   - 写盘失败或短时阻塞不反向拖慢 B/A。

4) 全流程内存与拷贝策略：
   - 队列均设置 maxlen（B 默认 1，C 默认 2）。
   - 计算链路内部尽量使用 numpy 引用，仅在 ROS 发布边界序列化。

### 点云处理流程（逐步细化）

以下流程描述单帧从输入到发布和计算的完整路径：

1) 输入订阅与同步：
   - 输入主话题为 `/livox/lidar`。
   - 当 `rot_sync_enable=true` 时，点云与转角话题按 `rot_sync_slop` 进行近似时间同步。
   - `image_name` 不再参与 A 段同步触发，改为异步订阅（主要用于 C 段 CSV 对齐/记录）。

2) A 段主链路：
   - 将 PointCloud2 解码为 `N x 3` 点阵（x, y, z）。
   - 先做 x 方向窗口过滤（`x_min <= x <= x_max`）。
   - 再做固定 Y 轴旋转（`rotation_deg`，静态 TF `livox_tilted -> livox_frame`）。
   - 若开启补偿，再以 `/livox/lidar_rotated` 为基础做姿态补偿（动态 TF `wave_level -> livox_tilted`）。
   - 若过滤后为空，直接丢弃该帧并记录跳过计数。

3) A 段即时发布：
   - 过滤后非空即发布 `/livox/lidar_rotated`。
   - 若补偿有效，再基于 `/livox/lidar_rotated` 发布 `/livox/lidar_compensated`。
   - 该发布不等待 FFT、SIG、ZC 等后续计算，保证下游可尽快收到可视化点云。

4) A 段发布后处理：
    - 对已发布路径中的 `compensated` 先做判脏：根据高尾比例、空间连通性、跨帧持续率计算 dirty score。
    - 若补偿不可用，则回退到 `rotated` 分支做同样的判脏与预过滤。
    - dirty score 低时直接放行原始点云；中等时仅做高点单侧裁剪；较高时再叠加 MAD。
   - 进入 B 队列前按算法分三路输入，各路处理差异见下表：

     | 路径 | 内部变量 | 来源 | 额外处理 | 是否发布话题 |
     |------|---------|------|---------|------------|
     | FFT  | `points_fft`   | z预过滤 + MAD 后的 `b_points` | 可选去均值（`stage_b_demean_enable`，默认 true） | `/livox/lidar_stage_b_input`（需 `publish_stage_b_input=true`）|
     | SIG  | `points_sigzc` | 同上的 `b_points`，**直接使用** | 不去均值、不去趋势 | **无**，可通过 `/wave/source_best_cloud` 查看同帧数据 |
     | ZC   | `points_sigzc` | 同上（**SIG 与 ZC 共用同一点云**） | 同 SIG | **无** |

   - SIG/ZC 不去均值的原因：SIG 统计时域上 1/3 最大波高、ZC 提取过零波形，两者均依赖绝对波面高度；去均值会破坏零点参考，导致统计偏差。
   - 若开启 `publish_stage_b_input`，发布 `/livox/lidar_stage_b_input`（FFT 路径输入，即 `points_fft`）。
   - 若预过滤或 MAD 后为空，停止该帧后续计算。

5) B 段计算：
   - 从 B 队列取最新帧后，按上述三路分别执行：
     - **FFT**（`points_fft`）：做 2D 空间 FFT → 低通滤波重构波面 → 估计浪向、谱峰周期 Tp、谱积分波高 Hm0；
     - **SIG**（`points_sigzc`）：在多探针位置提取时域高度序列 → 滑动窗口积累 → 统计上 1/3 均值得 Hs_sig 与 A_sig；
     - **ZC**（`points_sigzc`，同 SIG）：在多探针位置提取时域高度序列 → 零上跨法 → 统计 H_1/3、Hm0、谱峰周期 Tp。
   - 三路计算互相独立，共享同一帧点云，但 FFT 额外做了去均值预处理，SIG/ZC 不做。
   - 发布参数与诊断话题（按各开关控制）。

6) C 段 I/O：
   - 将快照批量写入 CSV。
   - 按节流周期发送 UDP，不反向阻塞 A/B。

7) IMU 零位标定（可选，默认开启）：
   - 启动后先累计 `imu_zero_init_samples` 帧 IMU 欧拉角均值，作为零位参考。
   - 零位未完成前，补偿角不可用（`rot_angles_ok=False`），用于避免 IMU 初值偏置导致点云整体歪斜。
   - 零位完成后，补偿角使用“当前角 - 零位角”的逐轴差值，并归一到 `[-180, 180)`。

### ROS TF 位姿与垂荡补偿（tf2_ros + tf.transformations）

固定倾角、动态位姿与杠杆臂不再在节点内手写三角函数，统一交给 ROS 自带模块：

| 补偿 | ROS 模块 | 变换 | 数据用途 |
|------|----------|------|----------|
| 固定倾角 | `tf2_ros.StaticTransformBroadcaster` + `tf.transformations.rotation_matrix` | `livox_tilted -> livox_frame` | `/livox/lidar_rotated` 及后续链路 |
| 动态位姿 | `tf2_ros.TransformBroadcaster` + `tf.transformations.euler_matrix` / `euler_from_quaternion` | `wave_level -> livox_tilted`（姿态逆变换） | `/livox/lidar_compensated` 及 B 段输入 |
| 杠杆臂 | `tf2_ros.StaticTransformBroadcaster` + `tf2_ros.Buffer.lookup_transform` | `livox_tilted -> livox_imu_lever`（纯平移） | 垂荡补偿中的杠杆臂 z 位移 |

- IMU 四元数转 roll/pitch/yaw 使用 `tf.transformations.euler_from_quaternion`。
- 固定倾角静态变换在节点启动时发布一次；动态姿态在每帧 IMU/角度输入时发布。
- 动态变换发布的是姿态的逆（共轭四元数），因此 `wave_level` 是摆平后的水平坐标系，下游可直接用 `tf2` 把点云变换到该坐标系。
- 若现场坐标系已被其他节点占用（例如 `livox_frame` 已有父坐标系），可改 `~pose_tf_*_frame`，或置 `~pose_tf_enable=false` 只保留内部矩阵计算。

### 垂荡（heave）补偿

**ROS 没有自带垂荡补偿模块。** Noetic 中与船舶运动相关的自带包只有姿态类
（`imu_filter_madgwick`、`imu_complementary_filter`）和坐标变换类（`tf`/`tf2`），
均不提供"加速度两次积分求垂荡"。因此：

- **杠杆臂刚体项**改为 ROS `tf2` 计算：发布 `tilt_frame -> lever_frame` 静态平移，
  运行时查询 `level_frame -> lever_frame` 的平移 z，即为杠杆臂引起的垂向位移。
  这替代了原先的小角度近似 `Lx·sin(pitch) - Ly·sin(roll)`（近似式保留为 TF 不可用时的回退）。
- **加速度积分项**仍由 `wave_reconstruction_imu_heave.py` 自研实现（滚动 FFT 窗 + 主频跟踪 +
  多正弦最小二乘 + `η = -a/ω²`），因为 ROS 无对应模块。
- **IMU 已从船尾改到船艏**：`~imu_mount_position` 默认 `bow`，杠杆臂自动为 0，
  LiDAR 垂荡即 IMU 积分结果；同时消除了 105 m 杠杆对 pitch 噪声的百倍放大。
  历史布置可用 `~imu_mount_position:=stern`（杠杆臂默认 105 m）复现。

| 模式 | `bow_heave_enable` | `imu_heave_enable` | 补偿量 |
|------|--------------------|--------------------|--------|
| **关闭（当前默认）** | false | 任意 | 0，点云 z 不平移 |
| 仅杠杆臂（IMU 在船艏） | true | false | `tf2` 杠杆臂 z（≈0） |
| IMU 积分（推荐现场联调后开启） | true | true | 积分垂荡 + `tf2` 杠杆臂 z |

- 关闭时 `heave_m` 恒为 0，不创建积分器、不查询杠杆臂 TF，对下游（点云、CSV、HDF/UDP）无副作用。
- 重新启用：`roslaunch ... bow_heave_enable:=true imu_heave_enable:=true`。

### z 分位预过滤与 MAD 异常点剔除（详细说明）

这两个步骤都发生在 A 段发布之后、B 段计算之前，作用对象是 B 队列输入点云：

1. 优先使用 `compensated` 分支；若补偿不可用则回退到 `rotated` 分支。
2. 先判脏，再按 dirty score 决定是否做 z 分位预过滤与 MAD 稳健剔除。
3. 过滤后为空时按 `prefilter_fallback_enable` 决定回退或丢帧。

#### 0) 判脏逻辑（公共模块）

启用条件：`prefilter_enable=true` 且 `prefilter_dirty_enable=true`。

流程：

1. 计算当前帧 z 的 `median` 与 `MAD`。
2. 构造高尾候选阈值：

$$
z_{high} = median(z) + k \times 1.4826 \times MAD
$$

3. 统计高尾比例、XY 栅格最大连通块占比、与前若干帧高尾栅格的重叠率。
4. 将三项归一化后组成 dirty score：

$$
score = 0.45\,s_{tail} + 0.35\,s_{iso} + 0.20\,s_{temp}
$$

策略：

1. `score < prefilter_dirty_filter_score_threshold`：直接放行，不做预过滤。
2. `filter_score_threshold <= score < mad_score_threshold`：仅做高点单侧裁剪。
3. `score >= mad_score_threshold`：高点单侧裁剪后，若 `prefilter_mad_enable=true` 再叠加 MAD。

#### 1) z 分位预过滤

启用条件：判脏后需要执行单侧高点裁剪。

流程：

1. 取当前帧所有点的 z 序列 `z_vals`。
2. 计算分位阈值：
   - `low = percentile(z_vals, prefilter_z_low_pct)`
   - `high = percentile(z_vals, prefilter_z_high_pct)`
3. 当前策略仅保留 `z <= high` 的点（只去高点，不去低点）。

作用：

- 快速裁掉离群高点/低点（如飞点、反射异常、局部遮挡引发的尖峰）。
- 给后续 FFT/SIG/ZC 输入更稳定的高度分布。

空帧回退：

- 若该步骤后没有剩余点：
   - 当 `prefilter_fallback_enable=true`，自动放宽高分位到 `99.5` 再试一次；
  - 仍为空则标记 `prefilter_empty` 并丢弃该帧。
  - 当 `prefilter_fallback_enable=false`，直接丢弃该帧。

#### 2) MAD 稳健异常点剔除

启用条件：判脏后 dirty score 达到 MAD 档，且 `prefilter_mad_enable=true`，并且分位预过滤后仍有点。

流程：

1. 取分位过滤后的 z 序列 `zv`。
2. 计算中位数：`med = median(zv)`。
3. 计算中位绝对偏差：`mad = median(|zv - med|) + 1e-9`。
4. 计算阈值：

$$
th = prefilter\_mad\_k \times 1.4826 \times mad
$$

5. 保留满足 `|z - med| <= th` 的点。

说明：

- `1.4826` 是把 MAD 近似映射到高斯分布标准差尺度的常用系数。
- `prefilter_mad_k` 越小越严格，越大越宽松。

全空回退：

- 如果 MAD 过滤后一个点都不剩：
  - 当 `prefilter_fallback_enable=true`，回退到“仅分位过滤结果”（不再执行 MAD）；
  - 当 `prefilter_fallback_enable=false`，标记 `mad_empty` 并丢弃该帧。

#### 3) 与诊断计数的对应关系

在 `/wave/debug_stats` 中：

- `skip_prefilter_empty`：分位预过滤（含回退后）仍为空导致跳帧的累计次数。
- `skip_mad_empty`：MAD 过滤全空且未回退导致跳帧的累计次数。

若这两个计数持续快速增长，通常意味着：

1. 当前高度分布非常尖锐或噪声重；
2. `prefilter_z_low_pct/high_pct` 过窄；
3. `prefilter_mad_k` 过小；
4. 补偿/旋转后点云质量下降，导致可用点本来就少。

#### 4) 建议调参顺序

1. 先只开分位过滤：
   - `prefilter_enable=true`
   - `prefilter_z_low_pct=1~2`
   - `prefilter_z_high_pct=98~99`

2. 再开 MAD：
   - `prefilter_mad_enable=true`
   - `prefilter_mad_k=3.0` 起步。

3. 若误删严重（`skip_mad_empty` 上升）：
   - 把 `prefilter_mad_k` 调大到 `3.5~4.5`。

4. 若极端噪声仍多：
   - 适当收窄分位区间（例如 `2~98`）。

5. 建议保留：
   - `prefilter_fallback_enable=true`，可显著降低“整帧丢失”的概率。

## 实时记录与同步门控（详解）

### 1) 录包链路（推荐）
- 设计目标：让录包频率稳定、文件增长可控，并避免直接录高频原始点云造成磁盘压力。
- 默认链路：`/livox/lidar` →（节点内节流）→ `/livox/lidar_record_1hz` → `rosbag record`。
- 建议保持：
   - `~record_cloud_hz=1.0`
   - `~record_bag_topic=/livox/lidar_record_1hz`

### 2) CSV 同步门控链路
- 当 `~csv_sync_enable=true` 时，写 CSV 前会校验以下时间戳是否都接近当前帧：
   - FFT 参数时间；
   - SIG 参数时间；
   - ZC 参数时间；
   - IMU/姿态时间；
   - （可选）模型参数时间；
   - （可选）图片名时间。
- 任一源超出 `~csv_sync_slop`，本帧不写 CSV，并打印节流告警：
   - `CSV 同步等待中: 需要四类波参数 + IMU + 图片名在 Xs 内对齐`
- CSV 列字段说明（完整版，共 20 列）：

| 列名 | 说明 |
|---|---|
| `timestamp_sec` | 帧时间戳（秒） |
| `tide_m` | 潮位估计（m） |
| `tp_spec_s` | ZC 谱峰周期（s） |
| `hs_udp_m` | UDP 有义波高（SIG 法，m） |
| `dir_deg` | FFT 浪向（°） |
| `roll_deg` | 横摇角（°） |
| `pitch_deg` | 纵摇角（°） |
| `yaw_deg` | 艏摇角（°） |
| `image_name` | 图片名 |
| `hs_sig_m` | SIG 有义波高（m） |
| `a_sig_m` | SIG 有义幅值（m） |
| `n_probe` | SIG 探针数 |
| `hs_h13_m` | ZC top-1/3 波高（m） |
| `hm0_spec_m` | ZC 谱积分 Hm0（m） |
| `n_waves` | ZC 有效波数 |
| `valid_probes` | ZC 有效探针数 |
| `fft_height_m` | FFT 波高（m） |
| `fft_period_s` | FFT 周期（s） |
| `fill_ratio` | 栅格填充率 |
| `heave_m` | 叠加到点云 z 的垂荡补偿量（m）：IMU 积分项 + tf2 杠杆臂项；IMU 在船艏时杠杆臂≈0 |

> **`hs_h13_m` 写保护**：当 `n_waves == 0` 时，`hs_h13_m` 强制写为 `NaN`，防止零波数时上包络校正无依据写入异常值（根因修复详见数据质量分析节）。

### 3) 为什么会看到 `tp_spec_s` 或 `hs_udp_m` 为 NaN
- `tp_spec_s` 主要依赖 ZC 频段结果；若 ZC 尚未形成稳定周期估计，可能为 NaN。
- `hs_udp_m` 固定采用 SIG 法（时域统计），即 `snap.hs_sig`；只有 SIG 尚未输出时才会 NaN。

### 4) 现场调参建议（按保守到激进排序）
1. 仅放宽同步容差：把 `~csv_sync_slop` 从 `0.5` 调到 `1.0~2.0`。
2. 暂不要求模型参数参与同步：`~csv_sync_require_model=false`。
3. 若现场图片可能丢包但仍需落盘：将 `~csv_sync_require_image=false`。
4. 若需更高时效而非严格对齐：`~csv_sync_enable=false`。

## 单一正弦模型可视化
- 当 `~publish_wave_model` 或 `~publish_wave_model_cloud` 启用时，会根据 FFT 主峰波数与波高构造单一正弦波模型。
- `/wave/model_params` 提供模型参数；`/wave/model_cloud` 发布该模型在当前网格域内生成的点云，便于与重构面/原始点云在 RViz 中对比。

## 波函数（理论简述）
- 单一正弦波模型：
   $$
   z(x,y,t)=A\sin\big(2\pi(k_x x+k_y y)-\omega t+\phi\big)
   $$
   其中 $A$ 为振幅（本节点默认取波高的一半），$k_x,k_y$ 为平面波数（cycles/m），$\\omega$ 为角频率，$\phi$ 为相位。
- 深水色散关系（由主峰波数估计周期）：
   $$
   \omega=\sqrt{gk},\quad k=2\pi\sqrt{k_x^2+k_y^2},\quad T=\frac{2\pi}{\omega}
   $$
   其中 $g=9.81\,\mathrm{m/s^2}$。

## 零上跨 (ZC) 方法原理
- 代表性水位构造：从当前帧点云中取场景中位点附近小范围点（多级半径探针），求均值作为瞬时水位；若探针不足，可沿主峰方向选取峰值行/列的高度序列，避免整幅平均抵消行进波相位。
- 时间序列更新：将 `(t, z_rep)` 写入滑动窗口（默认 `~zc_window_sec=600s`），不足 8 个样本则不输出。
- 可选平滑：`~zc_smooth_window` (默认 3) 用滑动中值稳定过零点。
- `~zc_use_all_frames` (默认 True)：ZC 使用所有帧更新（默认开启）。
- `~zc_publish_period` (默认 1.0)：ZC 发布节流周期（秒）。
- 去均值：对窗口内 `z(t)` 去均值以稳定零上跨判别。
- 零上跨检测：在离散序列上找从负到正的过零点，用线性插值精确 crossing 时间；获得 crossing 时间序列 `t_c`。
- 周期计算：相邻 crossing 间隔 `T_i = t_{c,i+1} - t_{c,i}`；过滤异常间隔（由 `~zc_min_period`/`~zc_max_period`）。
- 波高计算：在每个相邻 crossing 段内取 `max(z) - min(z)` 得到单个波高列表 `H_i`，显著波高 `Hs_sig` 取最高 1/3 平均。
- 输出：
   - `/wave/params_zc` : `[Hs_h13_m, Tp_spec_s, Hm0_spec_m, n_waves, valid_probes]`，其中 `Hs_h13` 为 top-1/3 波高，`Tp_spec` 为谱峰周期，`Hm0_spec` 为一侧谱积分 $4\sqrt{m_0}$。
   - 与 FFT 输出相比，ZC 更贴近时间域表现，对混频和探针选取敏感；常见现象是 Tz 略大、Hs 略低于频域估计。

## 有义波高（显著波高）新算法说明
- 目标：在点云分布随机且不均匀的情况下，用固定探针与长窗口统计得到稳定的显著波高 $H_s$。
- 探针构造：
   - `sig_probe_mode=voxel`（默认）：对点云做 $x$/$y$ 体素划分，使用体素内点的均值坐标作为探针中心，优先保留点数更多的体素（密度驱动）。
   - `sig_probe_mode=grid`：在重构网格中心点上按 `sig_probe_step` 采样形成探针集。

- 水位估计（每帧、每探针）：
   - 优先对低通重构面 `grid_lp` 做双线性插值，得到探针水位（再加上网格均值恢复绝对水位）。
   - 若插值无效，使用原始点云在半径 `sig_probe_radius` 内的高斯权重均值估计水位：
      $$z_p = \frac{\sum_i w_i z_i}{\sum_i w_i},\quad w_i=\exp\left(-\frac{d_i^2}{2\sigma^2}\right)$$
      其中 $\sigma$ 为 `sig_probe_sigma`。
- 潮位：对“每帧探针水位中位数”组成序列，使用 `tide_window_sec` 的滚动中位数作为潮位 $\eta$。
- 幅值：每帧取探针幅值 $A_p=|z_p-\eta|$，并对所有探针幅值取中位数形成单帧幅值 $A$。
- 有义幅值：在 `sig_window_sec` 内取最高 `sig_top_fraction` 的幅值均值：
   $$A_{1/3} = \frac{1}{N_{top}}\sum_{k=1}^{N_{top}} A_{(k)}$$
- 显著波高：
   $$H_s = 2 A_{1/3}$$
- 输出：`/wave/params_sig` = `[Hs, A_sig, tide, n_probe]`。

## 稀疏/低质帧兜底
- 若 x 窗口或 z 分位/MAD 过滤后无点，开启 `~prefilter_fallback_enable` 时会放宽高分位到 `99.5` 或跳过 MAD。
- 若点数 < `~min_points` 但 ≥ `~min_points_soft`，或 fill/mean/used 未达主门限但达软门限 `~publish_soft_fill/mean/used`，会走 soft 发布：发布指标但在日志中打印 “soft 路径”，并计入 `/wave/debug_stats` 的 `soft_published` 计数。

## 波要素计算细节（公式）
   - 方向谱峰值：在 2D 频谱幅值 $|F(k_x,k_y)|$（已去 DC）上找到峰点 $(k_x^*,k_y^*)$。

   - 浪向 $\theta$（度，0–360，参考 $+x$ 顺时针）：
      $$
      	\theta = \big(\operatorname{atan2}(k_y^*,\,k_x^*) \cdot \frac{180}{\pi} + 360\big) \bmod 360
      $$

   - 主峰波数模长 $k$：
      $$
      k = \sqrt{(k_x^*)^2 + (k_y^*)^2}
      $$

   - 波高（显著波高近似）：用点云高度标准差 $\sigma_z$ 估计
      $$
      H_s \approx 4\,\sigma_z
      $$
      本节点发布的波高 $H = 4\,\sigma_z$。

   - 周期（深水色散，若 $k>10^{-6}$）：
      $$
      \omega = \sqrt{g k},\quad T = \frac{2\pi}{\omega},\quad g=9.81\,\mathrm{m/s^2}
      $$
      若 $k \le 10^{-6}$ 则置为 NaN 以避免数值不稳定。

## 栅格统计定义（用于发布门限）
   - `fill_ratio`：有点的格子数 / 总格子数。
   - `mean_count`：仅在有点的格子上取平均点数，避免空格子拉低均值。
   - `used_points`：`counts` 求和，表示当前包围盒内被计入的点总数。

## 运行
```bash
cd ~/catkin_ws
catkin_make
source ~/catkin_ws/devel/setup.bash
rosrun chapter10_tutorials wave_reconstruction.py
```

或使用 launch：
```bash
roslaunch chapter10_tutorials wave_reconstruction.launch
```

### 运行后最小验证清单

1. 检查录包中继话题是否存在：
```bash
rostopic list | grep /livox/lidar_record_1hz
```

2. 检查中继频率是否接近配置值（默认 1Hz）：
```bash
rostopic hz /livox/lidar_record_1hz
```

3. 检查 rosbag 是否录制了中继话题：
```bash
pgrep -af "rosbag record"
```

4. 检查 CSV 同步门控是否生效：
```bash
rostopic echo -n 5 /wave/params_sig
rostopic echo -n 5 /wave/params_zc
tail -f /tmp/wave_reconstruction_metrics.csv
```

5. 若日志反复出现 “CSV 同步等待中”：
- 放宽 `~csv_sync_slop`（例如 1.0 -> 1.5）；
- 或临时关闭 `~csv_sync_require_image` / `~csv_sync_require_model`。

## 故障排查：/livox/lidar_rotated 无法发布

健康症状：`/livox/lidar_rotated` 话题存在且频率 > 0。异常症状：话题不存在、无数据、频率为 0。

## 资源占用但可关闭的话题

以下话题默认关闭（launch参数默认 false），按需开启：

- `/wave/reconstructed_cloud`、`/wave/reconstructed_marker`、`/wave/model_cloud`（可视化相关，`publish_reconstructed_cloud`/`publish_reconstructed_marker`/`publish_wave_model_cloud`）
- `/wave/params_model`、`/wave/model_params`（正弦模型参数，`publish_model_params`/`publish_wave_model`）
- `/wave/debug_stats`（调试统计，`publish_debug_stats`）
- `/wave/diagnostics`（诊断，`publish_diagnostics`）
- `/wave/source_best_cloud`（严格对比才需，`publish_source_best_cloud`）
- `/wave/reconstruction_error`（误差分析才需，`publish_error`）
- `/wave/params_sig_local`、`/wave/sig_local_band_diagnostics`（分段 SIG，`sig_local_enable`）
- `/wave/zc_probe_diagnostics`（ZC 探针诊断，`publish_diagnostics` 同源控制）
- `/wave/reconstruction_timing`（耗时统计，`publish_debug_stats` 同源控制）

如需极致节省算力，建议 launch 中保持上述参数默认关闭。

### 快速定位（分步执行）

```bash
# 1️⃣ 检查输入点云是否正常
rostopic hz /livox/lidar
rostopic echo -n 1 /livox/lidar | head -20

# 2️⃣ 检查目标话题是否存在和有数据
rostopic hz /livox/lidar_rotated
rostopic echo -n 1 /livox/lidar_rotated | head -20

# 3️⃣ 查看节点是否卡在过滤或同步
rostopic echo -n 10 /wave/debug_stats
# 检查 skip_x_empty / skip_prefilter_empty / skip_mad_empty 是否激增
```

### 根因判断与修复

| 症状                                       | 根因                                   | 快速修复                                                                                |
|------------------------------------------|--------------------------------------|----------------------------------------------------------------------------------------|
| `/livox/lidar` 正常，但 `/livox/lidar_rotated` 无数据 | 过滤参数过严（x_min/x_max/rotation_deg） | 用宽松参数首次测试：`roslaunch ... x_min:=2.0 x_max:=250.0 rotation_deg:=0.0`         |
| debug_stats 中 skip_x_empty/prefilter_empty 激增 | 点云经旋转后大量落在 x 窗口外，或 z 预过滤无点 | 关闭预过滤：`prefilter_enable:=false`；或放宽 x /rotation 范围              |
| 启用了转角补偿同步，但节点无日志输出         | 同步死锁：rot_topic 消息源掉队或格式不匹配  | 禁用同步回到简单模式：`rot_sync_enable:=false rot_compensate_enable:=false`         |
| 转角消息格式与实际不符（imu vs float32multiarray） | rot_msg_type 配置错误                 | 检查转角实际话题和格式，当前生成端默认是 imu；旧数据回放再切到 float32multiarray      |
| 同步容差太紧导致消息频繁漏同步            | rot_sync_slop=0.05s 过小              | 放宽同步窗口：`rot_sync_slop:=0.2`；或改用非同步秒级补偿                              |

### 完整自救流程

```bash
# 📋 第一步：确认输入正常且禁用复杂功能
roslaunch chapter10_tutorials wave_reconstruction.launch \
  rot_compensate_enable:=false \
  rot_sync_enable:=false \
  rotation_deg:=0.0 \
  x_min:=2.0 \
  x_max:=250.0 \
  prefilter_enable:=false

# 检查是否恢复
sleep 3
rostopic hz /livox/lidar_rotated
# 若此时频率正常（> 0），则根因是过滤参数或同步配置，继续步骤 2；
# 如仍无数据，则输入点云本身可能有问题，检查 /livox/lidar。

# 📋 第二步：逐步启用功能，定位具体问题
# 2a. 测试旋转是否有效
roslaunch chapter10_tutorials wave_reconstruction.launch \
  rotation_deg:=0.0 \
  x_min:=2.0 \
  x_max:=250.0

# 观察点云，若仍正常，说明旋转本身没问题。

# 2b. 如果需要补偿，改为非同步秒级模式
roslaunch chapter10_tutorials wave_reconstruction.launch \
  rot_compensate_enable:=true \
  rot_sync_enable:=false \
  rotation_deg:=0.0 \
  x_min:=2.0 \
  x_max:=250.0

# 若转角话题实时到达，秒级补偿仍能工作。查看日志中是否有转角解析错误。

# 2c. 若需要严格时间同步，确保转角话题与格式配对
roslaunch chapter10_tutorials wave_reconstruction.launch \
   rot_topic:=/wit/imu \
   rot_msg_type:=imu \
  rot_sync_enable:=true \
  rot_sync_slop:=0.2
```


## 2TB SSD 滚动保存落地方案

适用目标：不停机、不卡主线程、不写满盘、关键数据尽量保留更久。

### 1) 录制参数（推荐默认）

在 `wave_reconstruction.py` 启动参数中建议设置：

- `~record_enable=true`
- `~record_save_bag=true`
- `~record_save_csv=true`
- `~record_cloud_topic=/livox/lidar_record_1hz`
- `~record_cloud_hz=1.0`
- `~record_bag_topic=/livox/lidar_record_1hz`
- `~record_bag_external=true`（外部 `rosbag record` 进程，避免阻塞重建）
- `~record_bag_lz4=true`
- `~record_bag_split_enable=true`
- `~record_bag_split_duration=600`（10 分钟切片）
- `~record_csv_queue_size=2048`
- `~record_csv_flush_interval=1.0`
- `~csv_sync_enable=true`
- `~csv_sync_slop=1.0`
- `~csv_sync_require_image=true`
- `~csv_sync_require_model=false`

### 2) 目录分仓建议

示例根目录：`/home/ouc/data/wave`

- `raw/`：原始大文件（bag/点云）
- `result/`：指标与结果（csv/索引）
- `logs/`：运行与审计日志

原始数据可按重要性分到：

- `raw/A`：异常窗口（长保留）
- `raw/B`：常规抽样
- `raw/C`：全量短保留

### 3) 滚动清理脚本

仓库内已提供：`src/chapter10_tutorials/scripts/storage_rollover_manager.py`

默认策略（匹配 2TB）：

- 高/低水位：`80% / 70%`
- 预留空闲：`15%`
- 原始/结果/日志配额：`1200GB / 300GB / 50GB`
- A/B/C 保留：`90天 / 30天 / 3天`
- 保底窗口：最近 `6h` 永不删除
- CSV 压缩：超过 `24h` 自动压缩为 `.gz`

先演练（不实际删除）：

```bash
bash -lc 'python3 /home/ouc/catkin_ws/src/chapter10_tutorials/scripts/storage_rollover_manager.py --dry-run'
```

正式执行：

```bash
bash -lc 'python3 /home/ouc/catkin_ws/src/chapter10_tutorials/scripts/storage_rollover_manager.py'
```

### 4) 异常窗口提级保留（C -> A）

当发现异常时间窗，可把 `raw/C` 中对应时间戳文件提级到 `raw/A`：

```bash
bash -lc 'python3 /home/ouc/catkin_ws/src/chapter10_tutorials/scripts/storage_rollover_manager.py \
   --promote-start-ms 1774060100000 --promote-end-ms 1774060400000'
```

### 5) 定时任务建议

建议每 5 分钟执行一次清理脚本，避免突发写满：

```bash
*/5 * * * * /usr/bin/python3 /home/ouc/catkin_ws/src/chapter10_tutorials/scripts/storage_rollover_manager.py >> /home/ouc/data/wave/logs/cleanup_cron.log 2>&1
```

所有删除/压缩/提级动作都会记录在：

- `/home/ouc/data/wave/logs/cleanup_audit.jsonl`

## PlotJuggler 可视化提示
- 使用 ROS Topic Subscriber 订阅 `/wave/params_udp`，拖出 `data[0]` tp_s、`data[1]` hs_m、`data[2]` dir_deg 为曲线。
- 同时订阅 `/wave/params_sig`、`/wave/params_zc` 可做三路波高对比。
- `/wave/direction_spectrum` 可选择"Interpret as Matrix/Heatmap"，行列均为 `grid_resolution`，可查看方向谱能量分布。

## Foxglove Studio 远程监控（推荐船载场景）

当设备部署在船上（机房）、开发人员在岸上时，使用 **Foxglove Studio** 通过 WebSocket 实时查看所有话题。

### 1) 安装 foxglove_bridge（船上执行一次）

```bash
bash src/chapter10_tutorials/scripts/install_foxglove_bridge.sh
# 或直接：
sudo apt-get install -y ros-noetic-foxglove-bridge
```

### 2) 船上启动（wave_reconstruction + bridge 一体）

```bash
roslaunch chapter10_tutorials wave_reconstruction_foxglove.launch
```

若 wave_reconstruction 节点已在运行，仅启动 bridge：

```bash
roslaunch chapter10_tutorials wave_reconstruction_foxglove.launch run_wave_node:=false
```

默认监听 `0.0.0.0:8765`，允许任意 IP 连入。如需限制 IP，修改 launch 参数 `foxglove_address`。

### 3) 岸上连接

**方式 A — 桌面客户端（推荐，功能最全）**

1. 下载：<https://foxglove.dev/download>
2. 打开后点击 **Open connection** → **Rosbridge (ROS 1/2)**（或 **Foxglove WebSocket**）
3. 填入 `ws://<船IP>:8765`，点击 **Open**

**方式 B — 浏览器在线版（免安装）**

直接在岸上机器浏览器打开：<https://studio.foxglove.dev>，同上步骤连接。

> ⚠️ 若船机与岸机不在同一局域网，需先建立 VPN 或 SSH 隧道：
> ```bash
> # 岸上执行，将船IP:8765 映射到本地8765
> ssh -L 8765:localhost:8765 user@船IP
> # 然后 Foxglove 连接 ws://localhost:8765
> ```

### 4) 加载预置仪表盘布局

仓库内提供了预置布局文件：`foxglove/wave_dashboard.json`

在 Foxglove Studio 中：

1. 点击左上角菜单 **View** → **Import layout**
2. 选择 `src/chapter10_tutorials/foxglove/wave_dashboard.json`

布局包含以下面板：

| 面板 | 话题 | 说明 |
|---|---|---|
| 有义波高三路对比 | `/wave/params_udp[1]`、`/wave/params_sig[0]`、`/wave/params_zc[0]`、`/wave/params_zc[2]` | Hs_fused、Hs_SIG、Hs_ZC H1/3、Hm0_spec |
| 波峰周期对比 | `/wave/params_udp[0]`、`/wave/params[2]` | Tp_spec、T_FFT |
| 浪向 | `/wave/params_udp[2]`、`/wave/params[0]` | 两路浪向对比 |
| 潮位估计 | `/wave/params_sig[2]` | 滚动中位潮位 |
| 栅格健康度 | `/wave/grid_stats[1]`、`[2]` | fill_ratio、mean_count |
| 跳帧统计 | `/wave/debug_stats[0~5]` | 各类跳帧累计计数 |
| Raw Messages | `/wave/params_udp`、`/wave/params_zc` | 实时报文查看 |

### 5) 带宽建议

| 场景 | 推荐设置 |
|---|---|
| 局域网（< 1ms） | 默认配置 |
| 卫星/4G（高延迟） | `max_update_ms:=500`，关闭点云话题白名单中的 `/livox/lidar_rotated` |
| 极低带宽 | `topic_whitelist` 只保留 `/wave/params_udp`，`send_buffer_limit:=1000000` |

### 6) 安全注意事项
- `foxglove_address=0.0.0.0` 会对局域网所有设备开放，**生产环境建议加 VPN**，或将 `foxglove_address` 改为船机内网 IP。
- `client_topic_whitelist` 默认为空（不允许远端 publish），不要随意开放。

## 依赖
- ROS1 (测试于 noetic)
- numpy
- python-pcl (可选，仅保存 PCD 时需要)

## 代码位置
- 主节点实现： `src/chapter10_tutorials/src/wave_reconstruction.py`
- 网格工具： `src/chapter10_tutorials/src/wave_reconstruction_grid.py`
- 八种算法模块：
   - FFT： `src/chapter10_tutorials/src/wave_reconstruction_method_fft.py`
   - Grid： `src/chapter10_tutorials/src/wave_reconstruction_method_grid.py`
   - MLS： `src/chapter10_tutorials/src/wave_reconstruction_method_mls.py`
   - Spec-LS（点云最小二乘谱估计）： `src/chapter10_tutorials/src/wave_reconstruction_method_spec_ls.py`
   - Poisson： `src/chapter10_tutorials/src/wave_reconstruction_method_poisson.py`
   - Neural： `src/chapter10_tutorials/src/wave_reconstruction_method_neural.py`
   - SIG（时间域统计）： `src/chapter10_tutorials/src/wave_reconstruction_method_sig.py`
   - ZC（零上跨）： `src/chapter10_tutorials/src/wave_reconstruction_method_zc.py`
   - SIG-Local（分距离段显著波高）： `src/chapter10_tutorials/src/wave_reconstruction_method_sig_local.py`
- 九种算法 README：
   - `README_wave_reconstruction_method_fft.md`
   - `README_wave_reconstruction_method_grid.md`
   - `README_wave_reconstruction_method_mls.md`
   - `README_wave_reconstruction_method_spec_ls.md`
   - `README_wave_reconstruction_method_poisson.md`
   - `README_wave_reconstruction_method_neural.md`
   - `README_wave_reconstruction_method_sig.md`
   - `README_wave_reconstruction_method_zc.md`
   - `README_wave_reconstruction_method_comparison.md`（七算法横向对比表）
- launch 参数速查：`README_wave_reconstruction_launch_quickref.md`
- 可视化/模型发布： `src/chapter10_tutorials/src/wave_reconstruction_visual.py`（`Visualizer`）
- 消息构建与发布： `src/chapter10_tutorials/src/wave_reconstruction_publish.py`（`MessagePublisher`）
- 预处理/最佳帧： `src/chapter10_tutorials/src/wave_reconstruction_preprocess.py`

---

## 数据质量分析与改进建议

> 以下分析基于实测 CSV 数据（主 CSV 108308 行，detail CSV 2217 行）。

### 一、主要问题

#### 1. `tide_m` 含义存疑——并非绝对潮位

**现象**：`tide_m` 均值 −15.3 m，范围 [−20.9, −1.3] m，全为负值且量级远超正常潮差（0~10 m）。

**根因**：`_estimate_tide_level()` 返回的是 **SIG 探针时间序列 z 值的中位数**，即激光雷达坐标系下水面的绝对 z 均值。由于激光雷达安装在 20 m 高的船艏，水面点云自然落在负 z 区，与海图潮位无关。

**影响**：接收端若将此值直接当作潮位使用，会产生严重误解。

**建议**：
- 将 UDP/CSV 字段重命名为 `z_ref_m`（水面参考高度）或补充 `lidar_height_m` 偏置参数，通过 `tide_m = z_ref_m + lidar_height_m` 转为近似绝对潮位。
- 或在 README 和 UDP 接口文档中明确标注"激光雷达坐标系，非绝对潮位"。

---

#### 2. ZC 算法几乎从不工作（根因已定位并修复）

**现象**（修复前）：
- `valid_probes` 全为 0（93.8%）或 1（6.2%），代码要求 ≥ 2 才认为可信。
- `n_waves` 全为 0——从未完成一次有效的零上跨计数。
- ZC 有效的 141 行中，`hs_h13_m` 均值 **14.6 m**，是同行 `hs_sig_m`（2.83 m）的 **3.63 倍**，量级严重偏高。

**根因分析（已复现并确认）**：
1. **稀疏帧问题**：Livox 非重复扫描 ~28 有效水面点/帧（0.06% 利用率），探针邻域（0.5–1.0 m 半径）每帧仅命中 1-3 个随机分布的点，导致探针时序 = 空间随机噪声，零跨全被周期过滤器拦截。
2. **n_waves key 错误**：Snapshot 创建时误用 `"n_waves"` key（该 key 从未写入 zc_series），实际应为 `"active_probe_waves"`，导致 `n_waves` 恒为 0。
3. **hs_h13 写保护缺失**：`n_waves == 0` 时上包络校正无依据，仍写入非物理异常值（均值 14.6 m）。
4. **点云密度不足**：单帧 28 pts 远低于 FFT/SIG 的有效处理门限，探针区域期望点数 λ ≈ 1.64 pts（Poisson 估算）。

**已实施的修复**：

| 修复项 | 内容 | 影响 |
|--------|------|------|
| 稀疏帧全局中值 | 有效点 < `sparse_thresh = max(10, min_probe×20)` 时跳过逐探针循环，全域 z 中值直接写入 probe_series[0] | 每帧可用信息量从 1-3 pts 提升到 28 pts，信噪比提高 ~3× |
| 多帧点云积累 | Stage A 有效点 < `cloud_accum_min_pts`（默认 30）时积累最多 `cloud_accum_max_frames`（默认 3）帧后 vstack 合并 | 典型：28 pts/帧 → 84 pts/帧，密度提升 3×，延迟 ≈ 0.2 s << Tp |
| n_waves key 修复 | Snapshot 创建时将 `"n_waves"` → `"active_probe_waves"` | `n_waves` 字段现在正确反映有效波数 |
| hs_h13 写保护 | `n_waves == 0` 时 `hs_h13_m` 强制为 NaN | 防止无依据上包络校正写入异常高值 |
| SIG rFFT Tp | Hs 时序缓冲区（~600 s）每 15 帧 rFFT 估算 Tp，作为 ZC Tp 不可信时的备选 | UDP `tp_s` 在 ZC 收敛前仍可从 SIG Hs 历史推断周期 |

**当前状态**：以上修复均已提交代码并通过语法验证（`ast.parse`）。节点重启后预期 ZC 探针样本数会持续增长，`n_waves` 不再恒为 0，`hs_h13_m` 仅在有效计算时写入。如需监控可用：
```bash
rostopic echo /wave/zc_probe_diagnostics | grep -E "samples|n_waves|valid"
```

---

#### 3. `hs_udp_m` 与 `fft_height_m` 差距极大

**现象**：`fft_height_m`（FFT 重构半振幅）均值 **0.34 m**，仅为 `hs_sig_m`（2.83 m）的 **12%**。

**根因**：FFT 路径做了去均值和低通滤波，会压制高频小波和局部尖峰；SIG 路径保留原始高度，更敏感于局部极值。两者估计的物理量不同——FFT 给出"主波能量"，SIG 给出"探针局部振幅统计"。

**影响**：`hs_udp_m` 固定采用 SIG，而非 FFT，数值偏大但更接近直接观测；FFT 波高目前仅落盘供参考，未参与 UDP。

**建议**：
- 在 Foxglove dashboard 中并列显示 `fft_height_m` 与 `hs_sig_m`，观察两者相关性。
- 若 FFT 波高长期 < SIG 的 20%，考虑检查低通滤波截止频率（`fft_low_pass_cutoff`）是否过低。

---

#### 4. `dir_deg` NaN 率 57.9%——浪向频繁失效

**现象**：超过一半的帧无法估计浪向。

**根因**：方向谱主峰检测需要 fill_ratio 和 mean_count 足够高；实测 fill_ratio 均值仅 0.27，频繁低于方向谱运算所需的能量聚焦条件。

**建议**：
- 检查 `fft_min_snr`（主峰信噪比门限）是否设置过高。
- 降低 `grid_resolution` 或扩大 `x_max` 可提升 fill_ratio。

---

#### 5. `heave_m` 补偿幅度偏大

**现象**：`heave_m` 范围 [−6.4, +7.7] m，518 行超过 ±3 m（占 23%），37 行超过 ±6 m。

**根因**：`heave_m = bow_distance_m × sin(pitch_rad) = 105 × sin(pitch)`，pitch_deg 最大 7.1°，理论最大 `105 × sin(7.1°) ≈ 13 m`，在横摇/纵摇较大时补偿量极大。

**风险**：pitch 角本身含有噪声，将其直接转换为 z 补偿会放大 IMU 噪声（105 倍的杠杆效应）。

**建议**：
- 对 pitch 角做**低通滤波**后再计算 heave（截止频率约 0.1 Hz，去除短周期 IMU 噪声）。
- 或设置 `heave_m` 上限（如 ±5 m），超出则限幅并告警。
- 考虑改用 IMU 提供的直接加速度积分 heave（若有），精度更高。

---

#### 6. 主 CSV `image_name` 100% 为空

**现象**：108308 行 `image_name` 全空。

**根因**：图像话题未发布，或图像与激光雷达时间戳差异超过 `csv_sync_slop`，导致 `near_image=False` 且写入空字符串。

**建议**：
- 若现场无相机，将 `csv_sync_require_image=false`（已有此参数）且 `image_name` 直接写固定占位符 `"N/A"` 而非空串，便于后续数据处理区分"无相机"和"同步失败"。

---

#### 7. 主 CSV 时间戳大跳变 1362 次

**现象**：主 CSV 中有 1362 次时间跳变 > 10 s（最大 2338 s ≈ 39 分钟），说明数据集包含多次节点重启或录包中断。

**影响**：每次重启后 `skip_x_empty` 等累计计数清零，但 CSV 时间轴不连续，滑动窗口统计（SIG/ZC）中的历史数据在重启后重新积累，前期输出不可信。

**建议**：
- 在 CSV 中增加 `session_id`（节点启动序号）或 `reboot_flag` 列，便于后续按会话切分数据。
- 重启后的前 N 行（SIG/ZC 积累期内）标记为"预热期"，分析时排除。

---

### 二、改进建议汇总

| 优先级 | 问题 | 建议操作 | 状态 |
|--------|------|---------|------|
| **高** | ZC 几乎不工作，n_waves 恒为 0 | 稀疏帧全局中值 + 多帧积累 + n_waves key 修复 | ✅ 已修复 |
| **高** | hs_h13 异常偏高（n_waves=0 时无依据校正） | n_waves==0 时强制写 NaN | ✅ 已修复 |
| **高** | ZC Tp 不可信时无备选 | SIG Hs 时序 rFFT 推断 Tp，作为 UDP tp_s 备选 | ✅ 已实施 |
| **高** | tide_m 非绝对潮位易误读 | 重命名字段或增加 lidar_height_m 偏置参数 | ⬜ 待处理 |
| **中** | heave_m 噪声放大（105× 杠杆） | 对 pitch 角低通滤波后再计算 heave，或限幅 ±5 m | ⬜ 待处理 |
| **中** | dir_deg NaN 率 57.9% | 检查 fft_min_snr 门限，提升 fill_ratio | ⬜ 待处理 |
| **中** | FFT 波高仅为 SIG 的 12% | 核查低通滤波截止频率，建议并列可视化对比 | ⬜ 待处理 |
| **低** | image_name 全空 | 设 `csv_sync_require_image=false`，空值改写 "N/A" | ⬜ 待处理 |
| **低** | 主 CSV 时间跳变 1362 次 | 增加 session_id 列区分会话 | ⬜ 待处理 |
