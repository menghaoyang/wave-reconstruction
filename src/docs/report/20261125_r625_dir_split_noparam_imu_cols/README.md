# R6.25 目录分离 / 脚本去参数化 / CSV 增加两路 IMU 转角

日期：2026-11-25
改动文件：
- `start_wave_livox.sh`
- `src/chapter10_tutorials/launch/wave_reconstruction.launch`
- `src/chapter10_tutorials/src/wave_estimators_csv.py`
- 新增 `tools/migrate_wave_data_dirs.sh`、`tools/test_csv_imu_columns.py`

---

## 一、RViz 为什么"看不到"

### 结论：launch 默认开着，是**启动脚本在无 DISPLAY 时主动关掉**

`livox_lidar_rviz.launch` 第 10 行确实是 `<arg name="rviz_enable" default="true"/>`，
rviz 节点在 `<group if="$(arg rviz_enable)">` 内。但 `start_wave_livox.sh` 有：

```bash
livox_args=()
if [[ -z "${DISPLAY:-}" ]]; then
    livox_args+=("rviz_enable:=false")
fi
```

而 systemd 服务的环境为：

```
Environment=HOME=/home/ouc ROS_HOME=/home/ouc/.ros     ← 没有 DISPLAY
```

实测当前进程：

```
roslaunch .../livox_lidar_rviz.launch rviz_enable:=false
```

**所以在开机自启（systemd）路径下 RViz 是刻意关闭的**（否则无 X 环境下 rviz 会
被 `respawn="true"` 反复重启）。手动 `./start_wave_livox.sh` 时继承桌面的
`DISPLAY=:0`，RViz 会正常打开。

若要在开机自启时也显示 RViz，有两条路（未实施，等确认）：
1. 改走**桌面自启**（`deploy/wave_autostart.desktop`），它天然带 DISPLAY/XAUTHORITY；
2. 在 systemd unit 里补 `Environment="DISPLAY=:0"` + `Environment="XAUTHORITY=/home/ouc/.Xauthority"`，
   但 systemd 起服务时桌面可能还没就绪，可靠性差，不推荐。

---

## 二、IMU 分工：设计只实现了一半

| 项 | 现状 |
|---|---|
| 动态补偿来源 | `rot_topic` 默认 **`/livox/imu`**（launch 第 67 行）✓ 符合设计 |
| `/wit/imu` 用于校验 | **此前完全未实现**：代码里只有一处 `if self.rot_topic == "/wit/imu"` 的日志判断，**从未订阅该话题** |

实测两路 IMU 的原始输出差异很大：

| 话题 | `orientation` | 说明 |
|---|---|---|
| `/livox/imu` | `(0,0,0,0)` **全零** | 无姿态输出，必须靠节点内 Mahony 互补滤波 |
| `/wit/imu` | 有效四元数 | 自带姿态解算 |

⇒ 本次新增 CSV 记录时，**两路统一用同一个 `ImuAttitudeEstimator`（kp=0.2, ki=0）
从 `angular_velocity + linear_acceleration` 估姿态**，保证算法/参数一致、可比。

---

## 三、CSV 增加两路 IMU 三个转角

### 新增 6 列（总列数 51 → **57**）

```
imu_livox_roll_deg, imu_livox_pitch_deg, imu_livox_yaw_deg
imu_wit_roll_deg,   imu_wit_pitch_deg,   imu_wit_yaw_deg
```

实现要点（`wave_estimators_csv.py`）：
- 新增订阅 `/livox/imu`、`/wit/imu`（`sensor_msgs/Imu`），话题名可由
  `imu_livox_topic` / `imu_wit_topic` 参数覆盖；
- 每路一个独立 `ImuAttitudeEstimator`；四元数 → 欧拉角用新增的
  `_quat_to_euler_deg()`（ZYX，与 ROS 惯例一致）；
- 全零帧（传感器未就绪）直接跳过，避免污染姿态；
- 超过 `fresh_timeout_sec` 未更新则写 NaN（与其他列一致）。

### ⚠ 关键发现：两路 IMU 安装姿态完全不同

现场实测（session `2026-11-25_180901`，83 行）：

| 列 | 中位 | p10 ~ p90 |
|---|---|---|
| `imu_livox_roll_deg` | **−2.225°** | −2.74 ~ −1.80 |
| `imu_livox_pitch_deg` | **55.604°** | 55.54 ~ 55.70 |
| `imu_livox_yaw_deg` | −1.571° | −3.37 ~ −0.10 |
| `imu_wit_roll_deg` | **1.286°** | 1.25 ~ 1.36 |
| `imu_wit_pitch_deg` | **0.555°** | 0.54 ~ 0.57 |
| `imu_wit_yaw_deg` | −0.277° | −0.48 ~ −0.05 |

- `livox` 的 pitch ≈ **55.6°**，正是静态安装倾角 56°；
- `wit` 的 roll/pitch 都 ≈ 0.5~1.3°，说明 **Wit IMU 是独立水平安装**的；
- 两路 pitch 差 **55.05°**（p10/p90 = 54.99/55.12，非常稳定）。

**⇒ 两路不能直接比绝对角。** 用来互相校验时，必须比**去均值后的波动**
（例如滚动标准差、或同一个波浪事件引起的 roll 起伏），或者把 livox 的姿态旋转到
wit 参考系后再比。这一点已写进 CSV 列注释，避免后续误用。

---

## 四、bag 与 CSV 分目录

### 新结构

```
~/wave_data/
├── bag/<YYYY-MM-DD_HHMMSS>/wave_reconstruction_lidar_N.bag
└── csv/<YYYY-MM-DD_HHMMSS>/wave_estimators_part000.csv
                             wave_reconstruction_metrics.csv
                             wave_reconstruction_metrics_detail.csv
```

实现方式：只改 launch 三个默认值（代码本身已支持"父目录/session/文件名"规则）：

| 参数 | 旧 | 新 |
|---|---|---|
| `record_bag_path` | `~/wave_data/wave_reconstruction_lidar.bag` | `~/wave_data/bag/wave_reconstruction_lidar.bag` |
| `record_csv_path` | `~/wave_data/wave_reconstruction_metrics.csv` | `~/wave_data/csv/wave_reconstruction_metrics.csv` |
| `estimators_csv_output_dir` | `~/wave_data` | `~/wave_data/csv` |

### 历史数据迁移

脚本 `tools/migrate_wave_data_dirs.sh`（幂等、同分区 rename）：

```
session 处理数 : 129
迁移 bag 文件  : 487
迁移 csv 文件  : 244
新结构：bag 会话数 66，csv 会话数 129（bag 少的会话本来就没录 bag）
根目录残留：无（只剩 bag/ 与 csv/）
总量：575G（bag）+ 1.1G（csv）= 576G，与迁移前一致，无丢失
```

注：`*.bag.active` 是历史进程异常退出留下的不完整文件，按 bag 归类迁移，
未删除（可人工确认后清理）。

### 实测验证（重启后新会话 `2026-11-25_180901`）

```
bag/2026-11-25_180901/wave_reconstruction_lidar_0.bag.active      121M
csv/2026-11-25_180901/wave_estimators_part000.csv                  38K
csv/2026-11-25_180901/wave_reconstruction_metrics.csv             7.8K
csv/2026-11-25_180901/wave_reconstruction_metrics_detail.csv      8.1K
```

---

## 五、启动脚本不负责传参

### 移除的 7 个环境变量与全部注入逻辑

`ROTATION_DEG`、`LSE_WIN_SEC`、`GRAD_MIN_INTERVAL`、`ZC_UPDATE_PERIOD`、
`ANALYSIS_MAX_HZ`、`PERF_STACK_DUMP`、`DIR_LSE_ENABLE`，以及 `wave_args` 数组。

现在测波端启动只剩：

```bash
roslaunch --wait chapter10_tutorials wave_reconstruction.launch > "$LOG_DIR/wave.log" 2>&1 &
```

脚本保留的变量只影响**脚本自身行为**：`WIT_PORT` / `LIVOX_IP`（硬件预检）、
`LOG_DIR`、`HEALTH_CHECK`、`RVIZ_ENABLE`（是否额外开测波 RViz）。

### 必须同步的 launch 默认值（关键）

原先 `start_wave_livox.sh` 用 `lse_spec_window_sec:=300.0` 覆盖 launch 默认的
**120.0**。去参数化后若不改 launch，LSE 会退回 120 s 窗（实测 Tp 变异 66.8%）。

已把 launch 默认值改为 **300.0**，并在注释里说明原因。实测确认：

```
lse_spec_window_sec = 300.0     ← 来自 launch 默认值，无脚本注入
lse_spec_period     = 20.0
rotation_deg        = 56.0
```

其他被移除的变量在 launch 里默认值本就一致
（`grad_dir_min_interval_sec=0.5`、`zc_update_period=1.0`、`analysis_max_hz=1.0`、
`dir_lse_enable=false`），无行为变化。

---

## 六、UDP 发送的三个口径（回答）

代码位置：`wave_reconstruction.py::_try_send_udp_from_snapshot`

| 字段 | 变量 | 来源 | 对应 CSV 列 |
|---|---|---|---|
| **Hs** | `snap.hs_sig` | **时域 SIG**（top-1/3 均值，`last_sig_hs_m`） | `hs_tdsig_m` |
| **Tp** | `snap.tp_spec` 优先，其次 `tp_sig_s`、`fft_period_s` | `tp_spec` = **ZC 探针融合 rFFT**（`zc_series["fused_tp_spec"]`） | `zc_tp_spec_s` |
| **dir** | `snap.dir_deg` = `last_fft_direction_deg` | **FFT 网格重构主方向** | 无（该路径已停用） |

载荷格式：`$WAVE,{Tp:.3f},{Hs:.3f},{dir:03d}` @ `udp_send_period=1.0 s`
→ `192.168.30.151:1234`

### ⚠ `dir` 恒为 000 的根因

`analyze_grid_enable` 代码默认 **False**（launch 未显式设置），FFT 网格重构路径
不执行 ⇒ `last_fft_direction_deg` 永不更新 ⇒ `dir_raw = NaN`
⇒ `_udp_dir_buf` 始终为空 ⇒ `dir_send` 保持 hold 初值 **0.0**。

也就是说 **UDP 的方向绑在一条已经停用的估计路径上**。
CSV 里可用的方向有 `lse_dir_deg`(≈101°) / `probe_dir_deg`(≈30°) /
`grad_dir_deg`(≈172°)，但它们都没进 UDP。

修复方向（待确认，未实施）：把 `dir_raw` 改为从 `lse_dir_deg`（或三口径融合）取，
并加一致性检查；同时决定"波向"物理语义（`%180` 二义性 + 180° 迎/随浪约定）。

---

## 七、验证汇总

| 项 | 结果 |
|---|---|
| `bash -n start_wave_livox.sh` | OK，7 个传参变量已全部清除 |
| `py_compile wave_estimators_csv.py` | OK |
| `ET.parse` launch XML | OK |
| `tools/test_csv_imu_columns.py` | 5 项全通过（四元数→欧拉角 3 例 + 列定义 2 例） |
| 历史迁移 | 129 会话 / 487 bag / 244 csv，总量 576G 无丢失 |
| 重启后 `Traceback` | **0** |
| `/livox/lidar_compensated` | ✓ |
| `/wave/params_udp` | ✓ |
| UDP 外发 | `$WAVE,2.854,0.236,000` @ 1 Hz |
| CSV 列数 | **57**（含 6 个 IMU 列，全部有值） |
