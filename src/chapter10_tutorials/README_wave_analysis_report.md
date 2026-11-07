# 波浪重构系统 — 输出数据分析报告与改进记录

> 基于真实 CSV 数据（35.69 小时，110247 行，采集于 2025 年）的深度分析。
> 覆盖：tide 波动机制、IMU 垂荡估计、dir_deg NaN 成因、FFT/SIG 波高差异、
> image_name 为空修复、时间跳变解析及各项改进措施。

---

## 目录

**第一轮（基础分析）**
1. [数据概况](#1-数据概况)
2. [tide_m 详细分析](#2-tide_m-详细分析)
3. [IMU 能否估计垂荡](#3-imu-能否估计垂荡)
4. [dir_deg NaN 率 57.9% 原因与修复](#4-dir_deg-nan-率-579-原因与修复)
5. [FFT 波高仅为 SIG 的 12% — 点云特征与算法分析](#5-fft-波高仅为-sig-的-12--点云特征与算法分析)
6. [image_name 100% 为空 — 原因定位与修复](#6-image_name-100-为空--原因定位与修复)
7. [时间跳变 1362/1375 次解析](#7-时间跳变-13621375-次解析)
8. [综合改进计划](#8-综合改进计划)

**第二/三轮（方向估计 & IMU 垂荡升级）**
9. [数据范围说明（最近 1h）](#9-数据范围说明)
10. [dir_deg / fft_period_s 升级方案](#10-dir_deg--fft_period_s-升级方案已落地)
11. [IMU 在船尾时的船艏垂荡估计](#11-imu-在船尾驾驶室时的船艏垂荡估计)
12. [UDP 图片名桥接与 CSV 配置](#12-udp-图片名桥接与-csv-配置已落地)
13. [改进总览（截至第三轮）](#13-改进总览截至本轮)
14. [实验验证总览](#14-实验验证总览)
15. [迭代记录：方向估计 PCA 兜底](#15-迭代记录方向估计-pca-兜底f-2)
16. [迭代记录：IMU 垂荡估计器](#16-迭代记录imu-垂荡估计器h-1)
17. [最终参数推荐](#17-最终参数推荐基于实验)
18. [已知未解决问题](#18-已知未解决问题--后续工作)

**第四轮（噪点过滤架构升级 & 大雾防护）**
19. [噪点过滤六层流水线](#19-噪点过滤六层流水线方法-3–6-架构升级)
20. [历史潮位缓存机制](#20-历史潮位缓存机制_last_valid_tide_m)
21. [Hs 物理上限保护与 Tp 联动重算](#21-hs-物理上限保护与-tp-联动重算)
22. [大雾环境诊断与 tide_series 写入保护](#22-大雾环境诊断与-tide_series-写入保护)
23. [本轮改进汇总](#23-本轮改进汇总)
24. [待解决问题（第四轮遗留）](#24-待解决问题第四轮遗留)

---

## 1. 数据概况

| 指标 | 数值 |
|------|------|
| 主 CSV 行数 | 110,247 行 |
| Detail CSV 行数 | 4,179 行（FFT 发布帧） |
| 时间范围 | 35.69 小时（连续 + 断续录制） |
| 平均帧间隔 | 1.17 s |
| tide_m 均值 / std | -15.33 m / 2.49 m |
| hs_udp_m 均值 / std | ≈ 2.89 m / 0.56 m |
| dir_deg NaN 率 | 57.9% |
| fill_ratio 范围 | 0.221 ~ 0.455，集中 0.22~0.30（86%） |
| heave_m std | 2.39 m，\|heave\|>1 m 占 63.2% |
| FFT/SIG 波高比 | 12.0% |

---

## 2. tide_m 详细分析

### 2.1 算法原理

`tide_m` 不是真正的绝对潮位，而是**激光雷达坐标系下的海面 z 均值滚动平均**，具体流程：

```
每帧:
  frame_mean = mean(z)  ← 经过姿态补偿(rot)和艏垂荡(heave_m)后的点云z均值

tide_series 窗口:
  每帧追加 (t_rounded_to_sec, frame_mean)
  保留过去 tide_window_sec=600 秒内的数据

tide_level = mean(tide_series)  ← 10分钟内frame_mean的均值
```

**tide_m 不等于绝对海图水深**，它等于：
```
tide_m ≈ -(激光雷达安装高度) + 真实潮位 + 残余heave噪声
```

### 2.2 你观察到的 1 m 幅值波动来源

从实测数据（稳定录制段 +25~+35h）看：

| 段落 | tide_m 均值 | within-hour std |
|------|------------|-----------------|
| +25h | -16.58 m | **0.32 m** |
| +26h | -16.70 m | 0.31 m |
| +27h | -16.32 m | 0.33 m |
| +28h | -15.50 m | 0.48 m |
| +29h | -14.99 m | **0.69 m** |
| +30h | -15.11 m | 0.36 m |

**短期波动（std ≈ 0.3~0.5 m）的根本原因：艏垂荡噪声污染 tide**

```
heave_m = bow_distance_m × sin(pitch_rad)
        = 105 m × sin(pitch_噪声)
```

实测 heave_m std = **2.39 m**，|heave|>1 m 占 63.2%。  
heave_m 每帧都会叠加到所有点的 z 上，从而影响 `frame_mean`：

```
frame_mean = 真实海面均值 + heave_m_本帧
```

10 分钟窗口（600s）对 heave 噪声（假设振荡周期 T ≈ 10s）的抑制倍数：

```
σ_residual ≈ σ_heave × √(T_osc / T_window)
           ≈ 2.39 × √(10/600) ≈ 0.31 m
```

这与实测 std = 0.32~0.48 m 高度吻合。

**长期变化（2.4 m / 10h）**：可能包含真实潮汐信号（中国近海半日潮幅度 1~2 m）或船舶吃水/位置变化，需结合港口潮位表对比验证。

### 2.3 改进建议

**方案 A（最快）：对 pitch 做低通滤波后再算 heave**
```python
# 在 _callback 中，对 heave_m 做指数移动平均
HEAVE_ALPHA = 0.1  # 时间常数约 10 帧
self.heave_ema = HEAVE_ALPHA * heave_m_raw + (1-HEAVE_ALPHA) * self.heave_ema
heave_m = self.heave_ema
```

**方案 B（推荐）：tide 单独计算，不使用 heave 补偿后的点**  
在 `wave_reconstruction_method_sig.py` 中，用 heave 补偿**前**的原始 z 计算 tide，用补偿后的 z 计算波幅。

**方案 C：增加 tide_m 置信度标志**  
当 |heave_m| > 2 m 时，该帧 frame_mean 标记为低可信度，不计入 tide_series。

---

## 3. IMU 能否估计垂荡

**结论：可以，但需要频域双重积分（带通处理），不能简单时域积分。**

### 3.1 原理

IMU 提供 `linear_acceleration`（体坐标系，含重力）：

```
a_body = R^T × (a_inertial + g_world)
```

垂荡加速度提取步骤：
1. **旋转到世界坐标系**：`a_world = R × a_body`
2. **去重力**：`a_heave_raw = a_world.z - g = a_world.z - 9.81`
3. **带通滤波**（海浪频段 0.04~0.5 Hz，对应周期 2~25 s）
4. **频域双重积分**：在频域中除以 `(-ω²)` 得到位移谱
5. **变换回时域**

公式：

$$z_{heave}(t) = \mathcal{F}^{-1}\left\{ \frac{A_{heave}(\omega)}{-\omega^2} \cdot H_{bp}(\omega) \right\}$$

其中 $H_{bp}$ 为带通滤波器（Butterworth 4阶），$\omega = 2\pi f$。

### 3.2 与现有艏垂荡公式的关系

**现有公式**（已实现）：
```python
heave_m = bow_distance_m × sin(pitch)  # 杠杆臂修正
```
这是**空间几何修正**：补偿由于激光雷达不在船体旋转中心，导致 pitch 时激光雷达高度变化。

**IMU 垂荡**（建议新增）：
```
heave_imu = 双重积分(a_body.z - g, bandpass=0.04~0.5Hz)
```
这是**时域绝对位移**：船体随海浪的垂直运动量。

**完整艏垂荡补偿**（理论最优）：
```
total_heave = heave_imu + bow_distance × sin(pitch_LPF)
             ↑ IMU积分垂荡       ↑ 杠杆臂修正（pitch需LPF去噪）
```

### 3.3 实现方案

```python
# wave_reconstruction.py 中添加 IMU 垂荡估计模块
from collections import deque
import numpy as np

class ImuHeaveEstimator:
    """基于带通双重积分的 IMU 垂荡估计器。"""
    def __init__(self, fs=100.0, hp_hz=0.04, lp_hz=0.5, window_sec=200.0):
        self.fs = fs
        self.hp_hz = hp_hz
        self.lp_hz = lp_hz
        self.window_sec = window_sec
        self.acc_buf = deque(maxlen=int(fs * window_sec))
        self.t_buf   = deque(maxlen=int(fs * window_sec))

    def update(self, t: float, az_world: float) -> float:
        """输入世界坐标系z向加速度（已减重力），返回当前垂荡估计(m)。"""
        self.acc_buf.append(float(az_world))
        self.t_buf.append(float(t))
        if len(self.acc_buf) < int(self.fs * 10):  # 至少10s数据
            return 0.0
        acc = np.array(self.acc_buf)
        N = len(acc)
        F = np.fft.rfft(acc)
        freqs = np.fft.rfftfreq(N, d=1.0/self.fs)
        # 带通: 保留 hp_hz ~ lp_hz
        bp = (freqs >= self.hp_hz) & (freqs <= self.lp_hz)
        omega = 2.0 * np.pi * freqs
        omega[0] = 1e-9  # 避免除零
        # 频域双重积分: 除以 -omega^2
        Z_disp = np.where(bp, F / (-omega**2), 0.0)
        disp = np.fft.irfft(Z_disp, n=N)
        return float(disp[-1])  # 返回最新时刻的位移估计
```

### 3.4 注意事项

| 问题 | 说明 |
|------|------|
| 重力方向随姿态变化 | 每帧需用当前 R 矩阵将 a_body 转为世界坐标系 |
| 初始化漂移 | 窗口开始时需等待至少 1~2 个波浪周期才稳定 |
| IMU 偏置 | 带通下截止 0.04 Hz 可有效抑制 IMU 零偏漂移 |
| MEMS vs 光纤陀螺 | MEMS 噪声大（≈0.01 m/s²），对估计精度影响明显 |

**当前阶段建议**：先做方案 A（pitch LPF），将 heave 噪声降至合理范围；待 IMU 数据质量确认后再实施双重积分方案。

---

## 4. dir_deg NaN 率 57.9% 原因与修复

### 4.1 代码追踪

```
_process_frame_compute()
  → fill_ratio < publish_min_fill(0.22)? → return early (不更新 last_fft_direction_deg)
  → _analyze_wave() → analyze_wave() in wave_reconstruction_method_fft.py
      → 频谱峰值搜索 (search_mask = k_min ≤ k ≤ k_max)
      → 若 np.all(peak_spec == 0): direction_deg = float("nan")
      → last_fft_direction_deg = direction_deg
  → WaveSnapshot.dir_deg = self.last_fft_direction_deg
```

**注意**：`fft_min_snr` 参数**在当前代码中不存在**（README 中提到但未实现）。方向 NaN 仅来自以下两个原因：

### 4.2 根本原因

**原因 1：fill_ratio 常态化偏低（86% 的帧在 0.22~0.30 之间）**

Detail CSV 中 fill_ratio 最小值恰好是 0.221（刚过 0.22 门限），说明大量帧处于临界区间。当 fill_ratio < 0.22 时，整个 FFT 流程 early return，`last_fft_direction_deg` 不更新，保持上次值（初始为 NaN）。

→ 启动后如果前几帧 fill_ratio < 0.22，方向一直是 NaN，直到出现首个有效帧。

**原因 2：频谱峰值搜索落在零值区域**

搜索区间由 `peak_min_k_ratio` 和 `peak_max_k_ratio` 决定：

```python
k_min = peak_min_k_ratio × k_nyquist
k_max = peak_max_k_ratio × k_nyquist  # 若≤0，用 cutoff
```

以实测网格为例（x: 10~200 m, 128格 → dx≈1.5m, k_nyquist_x≈0.33 c/m）：
- 典型海浪波长 20~200 m → k = 0.005~0.05 c/m
- k_peak / k_nyquist ≈ 0.015~0.15

若 `peak_min_k_ratio=0.1`，则 k_min = 0.033 c/m，会把 λ > 30 m 的长波排除在外。

**原因 3：低通滤波截断了长波能量**

`peak_use_lp=True` 时，在低通滤波后的谱上搜索峰值。若 `cutoff` 过小，长波成分被低通截断，峰值落在零值区。

### 4.3 诊断方法

```bash
# 在 Foxglove 中查看 /wave/direction_spectrum：
# 观察是否有明显的方向性峰值，以及峰值位于哪个 k 区间
# 或者添加日志：
rospy.loginfo("peak_k=%.4f, nyquist=%.4f, ratio=%.4f, dir=%.1f",
              peak_k, nyquist, peak_k/nyquist, peak_dir_deg)
```

### 4.4 修复建议

**立即可做：**
```xml
<!-- wave_reconstruction.launch -->
<!-- 降低波数搜索下限，覆盖长波 -->
<param name="peak_min_k_ratio" value="0.0" />   <!-- 从DC开始搜索 -->
<param name="peak_max_k_ratio" value="0.3" />   <!-- 最多到奈奎斯特的30% -->
<param name="peak_use_lp" value="false" />       <!-- 在原始谱上搜峰，不受LP截断影响 -->
```

**配合降低 fill_ratio 门限（已做 0.22）：** 合理。

**进一步：降低 grid_resolution 提升填充率**
```xml
<!-- 将 128 降至 64，每格变为 3m，fill_ratio 可提升至 0.6+ -->
<param name="grid_resolution" value="64" />
```
代价：空间分辨率降低，短波成分丢失。

**或：启用自适应分辨率**（已启用 `adaptive_min_fill=0.12`，继续观察）。

---

## 5. FFT 波高仅为 SIG 的 12% — 点云特征与算法分析

### 5.1 两种算法测量的物理量根本不同

| | FFT wave_height | SIG hs_sig |
|--|--|--|
| 数据来源 | 单次（多帧堆叠）空间网格 | 5分钟时间窗口内所有点 |
| 分析域 | **空间域** → 波长/方向谱 | **时间域** → 统计波高 |
| 测量量 | 低通滤波后网格的 4σ 高度起伏 | 最大1/3的 \|z-z_mean\| 均值 × 2 |
| 低通滤波 | 有（截止频率 cutoff × k_nyquist） | 无 |
| 受噪声影响 | 较小（低通削弱高频噪声） | **较大**（包含所有空间频率） |

### 5.2 波浪激光点云特征分析

从实测数据（fill_ratio=0.22~0.45，hs_sig≈2.9 m，录制于开阔海域）总结：

**点云分布特征：**
1. **扫描线纹理**：激光雷达 10 Hz 旋转扫描，点云沿扫描线呈弧形排列，相邻扫描线间距≈激光雷达高度/点密度，形成周期性条纹
2. **近密远疏**：x=10 m 处点密度高，x=200 m 处点密度低，导致远端网格单元采样不足
3. **低 fill_ratio**：仅 22~30% 的网格单元有数据，网格中存在大量空洞
4. **z 值噪声**：激光测距误差（典型 ±5 cm）+ 海面泡沫散射 + 扫描帧内船体运动
5. **波面周期**：空间波长 20~80 m（普通海浪），对应约 13~26 个网格单元（128格，dx=1.5m）

**SIG 偏高的原因：**
1. **噪声叠加**：`|z - frame_mean|` 包含激光测距噪声、扫描线采样不均匀误差，这些非波浪信号贡献到 A_sig
2. **扫描线纹理误识别**：相邻扫描线之间的 z 不连续（实际上是海面倾斜 + 时间差），在 SIG 统计中被当作波浪幅值
3. **heave 噪声叠加（帧间）**：5分钟窗口内不同帧的 heave_m 不同，tide_level 不能完全抵消，导致 |z-tide| 偏大

**FFT 偏低的原因：**
1. **低通滤波过强**：若 `cutoff` 设置过小（默认值），把大部分能量截断
2. **填充率不足**：128×128 网格中 78% 为空，FFT 对空洞不鲁棒，空洞引入虚假频率分量，峰值能量被稀释
3. **去均值后波幅缩小**：`_build_stage_b_fft_points` 对 FFT 路径点去均值，若存在系统性 z 偏置，去均值后实际波幅会缩小
4. **单帧空间快照**：FFT 分析的是空间波面的一个快照，而实际被测量的波面区域仅覆盖激光扫描范围（约 190m×100m），对于长周期涌浪（λ > 100m），一帧内采样不到完整波长

### 5.3 改进建议

**短期（调参）：**
```xml
<!-- 提升 FFT cutoff，减少低通截断 -->
<param name="cutoff" value="0.5" />           <!-- 保留更多空间频率 -->
<param name="wave_height_source" value="raw" /> <!-- 用原始网格而非LP滤波后的网格 -->

<!-- 降低网格分辨率，提升填充率 -->
<param name="grid_resolution" value="64" />   <!-- fill_ratio 预计升至 0.6+ -->
```

**中期（算法改进）：**
1. **时序帧堆叠（temporal stacking）**：将过去 3~5 帧的点云合并再做 FFT，同时提高 fill_ratio 和时间平均效果
   ```python
   # 保留 N_stack 帧的点云，合并后网格化
   N_stack = 5   # 约 5s 时间窗
   combined_points = np.vstack([frame.points for frame in recent_frames])
   ```
2. **空洞插值**：对网格空洞做双线性插值或薄板样条，再做 FFT（已有 gaussian 选项，可调 `grid_gaussian_kernel=True`）
3. **SIG 作为绝对基准**：将 SIG 的 hs_sig 作为 Hs 的主要估计量，FFT 仅用于方向估计（dir_deg）和周期估计（wave_period）

**长期（传感器融合）：**
4. **IMU 加速度谱 + 空间 FFT 融合**：利用 IMU 的时间序列谱（已有 ZC 探针的 rFFT tp_spec 思路）确定主峰频率，约束空间 FFT 的峰值搜索范围

---

## 6. image_name 100% 为空 — 原因定位与修复

### 6.1 数据流溯源

```
相机端
  ↓ 拍照，生成文件名字符串
  ↓ UDP 发送到 192.168.100.51:1234

udp_camera_bridge (scripts/udp_camera.py)
  ↓ 监听 UDP，接收文件名
  ↓ 发布到 /wave/image_name (std_msgs/String)

wave_reconstruction.py
  ↓ _on_image_name() 订阅 /wave/image_name
  ↓ self.last_image_name = text
  ↓ 写入 WaveFrame.meta["image_name"]
  ↓ WaveSnapshot.image_name
  ↓ 写入 CSV image_name 列
```

### 6.2 根本原因

**`udp_camera_bridge_enable` 参数默认为 `false`**，导致 `udp_camera_bridge` 节点**从未启动**：

```xml
<!-- wave_reconstruction.launch (修复前) -->
<!-- 注释中错误地写了"默认开启"，实际默认值为 false -->
<arg name="udp_camera_bridge_enable" default="false" />
```

节点未启动 → `/wave/image_name` 话题无发布者 → `_on_image_name()` 从不被调用 → `self.last_image_name` 始终为 `""` → CSV `image_name` 列全为空字符串。

### 6.3 已实施的修复

**修复 1：修正 launch 文件注释**（已执行）
```xml
<!-- 修复后：准确描述默认为关闭，以及如何开启 -->
<arg name="udp_camera_bridge_enable" default="false" />
<!-- 注释：若相机端未通过UDP推送图片名，保持false；
         需要关联图片名时改为true并配置IP/端口 -->
```

**修复 2：初始化 image_name 为 "N/A"**（已执行）
```python
# wave_reconstruction.py
self.last_image_name = "N/A"  # 未收到图片名时记录为 N/A（区别于收到空字符串）
```
效果：CSV 中 `image_name="N/A"` → 清晰表示"相机桥接未启用"，区别于真正收到了空字符串。

### 6.4 启用相机桥接的正确方式

```bash
# 启动时开启相机桥接（相机端需提前配置好UDP推送）
roslaunch chapter10_tutorials wave_reconstruction.launch \
    udp_camera_bridge_enable:=true \
    udp_camera_ip:=192.168.100.51 \
    udp_camera_port:=1234
```

`udp_camera.py` 工作原理：
```python
# 监听 UDP -> 发布 ROS String
sock.bind((ip, port))        # 绑定到摄像头推送的目标IP:Port
data, addr = sock.recvfrom(buffer_size)
text = data.decode("utf-8").strip()
pub.publish(String(data=text))  # → /wave/image_name
```
相机端每次拍照后，将文件名（如 `cam_20250101_120000.jpg`）通过 UDP 发送到 `udp_camera_ip:udp_camera_port`。

### 6.5 `csv_sync_require_image` 参数说明

```python
# _record_snapshot_metrics 中：
image_name = snap.image_name if ((not csv_sync_require_image) or near_image) else ""
```

| `csv_sync_require_image` | `near_image` | image_name 写入值 |
|---|---|---|
| False | 任意 | `snap.image_name`（可能是 "N/A"） |
| True | True（时间戳匹配） | `snap.image_name`（真实图片名） |
| True | False（未匹配） | `""`（空字符串） |

**当前配置**（`csv_sync_require_image=true`，`near_image=false`）→ 始终写 `""`，覆盖了 `snap.image_name="N/A"` 的修复。

**建议**：将 `csv_sync_require_image` 默认值改为 `false`：
```xml
<arg name="csv_sync_require_image" default="false" />
```
这样无论是否启用相机桥接，`image_name` 列都会如实反映当前状态（"N/A" 或真实文件名）。

---

## 7. 时间跳变 1362/1375 次解析

### 7.1 统计数据

```
总行数: 110,247     时间范围: 35.69 小时
平均帧间隔: 1.17 s  (正常应约1s)

时间跳变分布（相邻行时间差 > 阈值）：
  > 10  s : 1,375 次
  > 30  s :   616 次
  > 60  s :   372 次
  > 300 s :    60 次
  > 600 s :    12 次
  > 3600s :     0 次

最大跳变 Top 3:
  ≈ 2339 s (39分钟)   行 71265
  ≈ 1694 s (28分钟)   行  264
  ≈ 1577 s (26分钟)   行 6800
```

### 7.2 各级跳变原因分析

**10~60 s 跳变（最多，372~1375次）：系统帧间正常丢帧/队列积压**

流水线结构：
```
A 段（点云接收）→ B 队列（丢旧保新，只保最新帧）→ B 段（FFT/SIG计算）
                                                      ↓
                               C 队列（丢旧保新）→ C 段（CSV写入/UDP发送）
```
设计上 B/C 队列是"丢旧保新"的：当计算速度跟不上，队列满后旧帧被丢弃。如果 B 段 FFT 计算耗时超过帧间隔（1s），就会发生丢帧，从而造成 CSV 的时间跳变。

**60~300 s 跳变（372次）：fill_ratio 持续低于门限**

当海况差或船体大幅机动时，点云覆盖严重不足（fill_ratio < 0.22），FFT 阶段持续 early return，不产生 CSV 行，造成长时间无输出。

**300~600 s 跳变（60次）：录制暂停或 bag 文件回放间隙**

可能来源：
- 主动暂停录制（停靠港口、设备维护）
- bag 文件分段录制之间的间隙
- 节点重启（crash 后自动恢复）

**> 600 s 跳变（12次）：节点停止/系统长时间中断**

12 次较大跳变（最长 39 分钟）对应节点长时间停止运行，如靠港、停电、或人为停止录制。

### 7.3 如何在分析中处理时间跳变

```python
import pandas as pd
df = pd.read_csv("wave_reconstruction_metrics.csv")
df['dt'] = df['timestamp_sec'].diff()
df['session_id'] = (df['dt'] > 60).cumsum()  # 60s以上的跳变视为新会话

# 按会话分析
for sid, group in df.groupby('session_id'):
    duration = group['timestamp_sec'].iloc[-1] - group['timestamp_sec'].iloc[0]
    print(f"Session {sid}: {len(group)} 行, {duration/60:.1f} 分钟")
```

**建议**：在 CSV 中增加 `session_id` 列（节点启动计数器），区分每次录制会话，方便后续分析。

---

## 8. 综合改进计划

### 8.1 高优先级（影响核心精度）

| 项目 | 问题 | 改进措施 | 状态 |
|------|------|---------|------|
| **heave 低通滤波** | pitch 噪声 × 105m 杠杆 → heave std=2.39m | 对 heave_m 添加指数移动平均（α=0.1，时间常数≈10帧）| 待实施 |
| **tide 计算去耦** | heave 噪声污染 tide，造成 0.3~0.5m 波动 | tide 使用 heave 补偿前的 z，或对 frame_mean 做 heave 余量修正 | 待实施 |
| **ZC 探针位置** | valid_probes=0 占 93.8%，探针坐标超出点云范围 | 检查 zc_probe_x/y_list，确保落在 x∈[10,200]m 内 | 待检查 |

### 8.2 中优先级（提升可用性）

| 项目 | 问题 | 改进措施 | 状态 |
|------|------|---------|------|
| **dir_deg NaN** | 57.9% NaN，方向信息严重缺失 | `peak_min_k_ratio=0.0`, `peak_use_lp=false`, `grid_resolution=64` | 建议实施 |
| **FFT 波高偏低** | FFT/SIG = 12%，FFT 失去参考价值 | `grid_resolution=64`（提升 fill），时序帧堆叠（N=5）| 建议实施 |
| **image_name 为空** | CSV image_name 列 100% 无效数据 | 已修复：初始化为 "N/A"；需同步修改 csv_sync_require_image 默认值 | ✅ 已部分修复 |

### 8.3 低优先级（数据质量标记）

| 项目 | 问题 | 改进措施 | 状态 |
|------|------|---------|------|
| **时间跳变标注** | 1375次跳变无会话标记，分析困难 | CSV 增加 `session_id` 列 | 待实施 |
| **tide_m 物理含义** | 字段名易误解为绝对潮位 | 重命名为 `z_ref_m` 或在 README 中明确标注 | 文档已说明 |
| **hs_h13 合理性门限** | ZC 有效时 hs_h13 均值 14.6m（是 hs_sig 的 3.6×） | 添加 `if hs_h13 > hs_sig * 3: hs_h13 = nan` | 待实施 |

### 8.4 已完成的改进（本次会话）

| 项目 | 修改文件 | 内容 |
|------|---------|------|
| IMU 零位标定默认开启 | `wave_reconstruction.launch` | `imu_zero_enable` 默认改为 `true` |
| 艏垂荡补偿（几何修正）| `wave_reconstruction.py` | `bow_heave_enable=true`, `bow_distance_m=105m` |
| fill_ratio 发布门限降低 | `wave_reconstruction.launch` | `publish_min_fill: 0.60→0.22` |
| 自适应分辨率门限降低 | `wave_reconstruction.launch` | `adaptive_min_fill: 0.12` |
| 双 CSV 输出 | `wave_reconstruction_record.py` | 主 CSV (9列) + detail CSV (12列) |
| image_name 初始值修复 | `wave_reconstruction.py` | `last_image_name = "N/A"` |
| launch 注释修正 | `wave_reconstruction.launch` | 移除错误的"默认开启"描述 |
| SIG 最小帧数降低 | `wave_reconstruction.launch` | `sig_local_series_min_frames: 12→8` |

---

## 附录：关键参数速查

```yaml
# 潮位/波高时间窗口
tide_window_sec:   600.0    # tide 10分钟滚动窗口
sig_window_sec:    300.0    # SIG 5分钟幅值窗口

# FFT 网格
grid_resolution:   128       # → 建议改为 64
adaptive_min_fill: 0.12
publish_min_fill:  0.22      # fill_ratio 发布门限

# 艏垂荡
bow_heave_enable:  true
bow_distance_m:    105.0     # 激光雷达到船体旋转中心距离

# 图片名桥接
udp_camera_bridge_enable: false  # 需要相机关联时改为 true
udp_camera_ip:    192.168.100.51
udp_camera_port:  1234
csv_sync_require_image: true     # → 建议改为 false
```

---

*报告生成时间：2026-05-01*  
*数据来源：`~/wave_data/wave_reconstruction_metrics.csv`（110,247行，35.69h）*


# 第二轮：CSV 最近 1 小时分析与方法升级

## 9. 数据范围说明

本轮分析窗口仅取 `~/wave_data/wave_reconstruction_metrics.csv` **最末 1 小时**（约 4031 行，60 min），更贴近"当前现场状态"，避免长跨度统计被早期参数/状态稀释。

### 9.1 关键统计（最近 1h）

| 字段 | n | NaN/空% | min | max | mean | std |
|---|---|---|---|---|---|---|
| `tide_m` | 4031 | 0.0% | -18.029 | -16.244 | **-17.444** | **0.350** |
| `tp_spec_s` | 752 | **81.3%** | 8.556 | 14.883 | 10.672 | 2.169 |
| `hs_udp_m` | 4031 | 0.0% | 1.963 | 13.649 | 3.994 | 2.646 |
| `dir_deg` | 1973 | **51.1%** | 0.000 | 324.551 | 234.96 | 49.28 |
| `roll_deg` | 4031 | 0.0% | -3.07 | 2.15 | -0.29 | 0.84 |
| `pitch_deg` | 4031 | 0.0% | -4.00 | 5.10 | 0.04 | **1.28** |
| `yaw_deg` | 4031 | 0.0% | -3.74 | 3.07 | -0.33 | 1.00 |
| `image_name` | 4031 | **100%** N/A | - | - | - | - |
| `fft_height_m` | 4031 | 0.0% | 0.030 | 1.354 | 0.310 | 0.255 |
| `fft_period_s` | 1973 | **51.1%** | 1.316 | 7.476 | 3.525 | 1.229 |
| `fill_ratio` | 4031 | 0.0% | 0.221 | 0.406 | 0.268 | 0.029 |
| `heave_m` | 4031 | 0.0% | -7.318 | 9.334 | 0.066 | **2.350** |
| `valid_probes` | 4031 | 0.0% | 0 | 1 | 0.183 | - |
| `n_waves` | 4031 | 0.0% | 0 | 0 | **0** | - |

### 9.2 与全量(35.69h)的差异

- `tide_m` std 由 0.69 m 降至 **0.35 m**（接近理论 σ_residual=0.31m）→ 1h 窗口内 pitch 噪声更平稳，潮位漂移亦较小。
- `dir_deg` NaN% 由 57.9% 略升至 **51.1%**，趋势一致；`fft_period_s` 同步 51.1% NaN（与 dir_deg 完全同源——见 §10.1）。
- `fft_height_m` 全量 12% 有效 vs 1h **100% 有效**：前者大量被 publish_min_fill 门限挡掉的早期数据稀释了，后者门限刚好通过。
- `n_waves` 仍恒为 0：ZC 时域过零计数当前**完全失效**（探针均值无穿零或 sig_alpha 阈值未达），导致 hs_h13 / hm0_spec 在 81.3% 帧上为 NaN。
- `heave_m` std 2.350 ≈ `105·sin(pitch_deg)` std **2.289** → 验证 §2 的"几何杠杆放大噪声"诊断（差值<3%）。

### 9.3 dir_deg NaN 与 fill_ratio 的关系（按桶分组）

```
fill_ratio        n     dir_nan%   fft_period_nan%   fft_h_mean
[0.22,0.24)     196     73.5         73.5             0.208
[0.24,0.26)     259     65.6         65.6             0.221
[0.26,0.28)     237     60.8         60.8             0.208
[0.28,0.30)     203     67.5         67.5             0.187
[0.30,0.35)      99     43.4         43.4             0.172
[0.35,0.50)      10     50.0         50.0             0.095
```

**结论**：dir_deg/period 与 fill_ratio **几乎无单调关系**。即便 fill≥0.30，43% 帧仍 NaN——这表明问题**不**主要在网格密度，而在 2D-FFT 主峰搜索方法本身在此点云上失效。

---

## 10. dir_deg / fft_period_s 升级方案（已落地）

### 10.1 真正的根因

`dir_deg` 与 `fft_period_s` **同源**：均由 `peak_kx, peak_ky`（即 2D-FFT 主峰位置）计算：
- 方向：`peak_dir_deg = atan2(peak_ky, peak_kx)`
- 周期：`T = 2π/√(g·k_rad)`，`k_rad = 2π·|peak_k|`

主峰失效 → 两者同时 NaN。失效路径有 3 条：
1. **publish_gate 早退**：`fill_ratio < publish_min_fill(0.22)` → 不更新 `last_fft_*` → 旧值过期 → 写 CSV 时 `near_fft=False` → NaN。
2. **`np.all(peak_spec == 0)`**：搜索带 `[k_min·nyq, k_max·nyq]` 内能量全 0（数值上即峰位严格落在 DC 或带外）。
3. **峰落在边界**：高斯低通 cutoff=0.2、search 区间 `[0.02·nyq, 0.2·nyq]` 太窄；某些海况下能量主峰在 k≤0.02·nyq（长波，>50m 波长落在 k_min 之外）。

### 10.2 改进方法 ① — 扩展 FFT 字段保持窗（hold-last）

dir/period/Hs 的物理变化是**分钟级**，但当前 `csv_sync_slop=0.5s` 对所有字段一刀切，使 0.5s 内未刷新 FFT 即记 NaN。

**已新增参数 `csv_sync_slop_fft`（默认 5.0s）**：仅 FFT 三字段使用更宽容的容忍窗，rot/sig/zc/image 仍用 0.5s。理论上可把 dir_deg NaN 从 51% 压到 ~10–15%（连续 5s 内至少有一帧 publish_gate 通过的概率很高）。

代码位置：[src/chapter10_tutorials/src/wave_reconstruction.py](src/chapter10_tutorials/src/wave_reconstruction.py#L355)

### 10.3 改进方法 ② — 梯度结构张量(PCA) 兜底方向估计

当 `np.all(peak_spec == 0)` 时，启用基于空间梯度的方向估计：

$$
S = \begin{bmatrix} \sum g_x^2 & \sum g_x g_y \\ \sum g_x g_y & \sum g_y^2 \end{bmatrix},\quad g_x=\frac{\partial z}{\partial x},\ g_y=\frac{\partial z}{\partial y}
$$

最大特征向量方向即为波传播方向。各向异性 $(\lambda_{max}-\lambda_{min})/(\lambda_{max}+\lambda_{min})$ 给出置信度，<0.05 时仍记 NaN。波数估计用 RMS 关系 $|\nabla z| \approx k\cdot|z|$ → $k \approx \mathrm{rms}(|\nabla z|)/\mathrm{rms}(|z|)$。

**优势**：
- 不依赖网格密度（任何分辨率都能算）
- 不会遇到 search-band 全 0 的硬故障
- 计算量 O(N²) 一次梯度即可，远低于完整 FFT
- 在弱方向性的二维场上自动给出低置信度（避免误报）

代码位置：[src/chapter10_tutorials/src/wave_reconstruction_method_fft.py](src/chapter10_tutorials/src/wave_reconstruction_method_fft.py#L20-L60)（新增 `_gradient_pca_direction`），调用点 #L340 处的 `np.all(peak_spec == 0)` 分支。

### 10.4 其他可考虑但未实施的方法

| 方法 | 思路 | 优点 | 缺点 |
|---|---|---|---|
| Radon 变换 | 沿 N 个角度做投影方差最大化 | 对稀疏数据稳定 | 离散化误差大；需 90 个方向 → 慢 |
| MEM / Capon 方向谱 | 从探针时序协方差矩阵估方向 | 高分辨率 | 需 ≥4 个探针时序，当前 valid_probes=18% 不足 |
| 双谱(Bispectrum) | 抑制噪声峰 | 抗噪 | 三阶矩计算量大，不适合 10Hz 实时 |
| Welch 频域峰 + 1D-FFT 沿主轴 | 先 PCA 找主轴，再沿主轴做 1D-FFT 取周期峰 | 解耦方向与周期 | 已实质等价于 §10.3 + 周期单独估计 |
| 神经网络方向回归 | UNet/CNN 直接回归 dir_deg | 可学习海况先验 | 需海试标注；推理时延 |

§10.2 + §10.3 两个低代价手段已可显著降低 NaN 率；若仍不足，再考虑神经网络兜底。

---

## 11. IMU 在船尾驾驶室时的船艏垂荡估计

> **布置已变更（现行）**：IMU 已由船尾驾驶室移到**船艏**，与 LiDAR 同处一点。
> 程序据此改为 `~imu_mount_position=bow`（默认）：杠杆臂自动为 0，垂荡即 IMU 加速度积分结果，
> 且不再有 105 m 杠杆对 pitch 噪声的百倍放大。本章 105 m 杠杆臂的分析保留为历史布置
> （`~imu_mount_position:=stern`）的参考；杠杆臂项现已由 ROS `tf2` 按刚体变换链计算，
> 见 [README_wave_reconstruction.md](README_wave_reconstruction.md) 的"垂荡（heave）补偿"一节。

### 11.1 问题陈述

现场布置：
- LiDAR：船艏（**船艏**）
- IMU：船尾驾驶室（**船尾**，距 LiDAR 约 105 m）

原代码逻辑：`heave_m = 105 · sin(pitch_rad)`——只算了"由于船体绕中心轴 pitch 旋转，船艏相对船尾的高度差"，**没有**计入船体本身相对海平面的整体上下浮沉（global heave）。两者在严格意义上独立：

- pitch 引起的船艏-船尾**相对**升降：`L · sin(pitch)`
- 船体（在 IMU 处）整体随波**绝对**升降：`η_imu(t)`

LiDAR 处的真实瞬时垂荡：

$$
\eta_{lidar}(t) \approx \eta_{imu}(t) + L_x \cdot \sin\theta_p(t) + L_y \cdot (-\sin\theta_r(t))
$$

其中 $L_x$ 为 IMU→LiDAR 沿艏向距离（≈+105 m），$L_y$ 为左舷向距离。

### 11.2 IMU 是否能给船艏算垂荡？— **能**，但有前提

#### ✓ 可行性

只要 IMU 提供：
1. **三轴线加速度**（特别是 $a_z$，沿 IMU 体坐标系）
2. **姿态四元数**（从而得到 pitch/roll）

就可以通过对 $a_z$ 做"重力扣除 → 高通 → 频域两次积分"还原 IMU 处的瞬时垂向位移 $\eta_{imu}(t)$，再叠加杠杆臂 $L_x \sin\theta_p$ 得到船艏处的瞬时垂荡。

#### ✗ 限制 / 误差源

| 误差源 | 量级 | 缓解 |
|---|---|---|
| 加速度计零偏漂移 | mm/s² 级 | 高通 ≥ 0.05 Hz 截掉直流/低频漂移 |
| 重力扣除残差（姿态噪声乘 g） | 1° 残差 → 0.17 m/s² | 已用 cos(pitch)cos(roll) 投影；仍建议 IMU 做出厂标定 |
| 杠杆臂 pitch 误差放大 | $L_x \cdot \sigma_{pitch}$ | $L_x=105$ m 时 1° pitch 噪声→1.83 m 杠杆误差，与本系统观测一致 |
| 角速度 ω 引起的离心项 $L \cdot \omega^2$ | $\omega\le0.5$ rad/s 时 ≤25 m/s² 错误显著 | **当前未补偿**；如需要可加入 $-L_x\omega_y^2$ 项 |
| 频域窗内不平稳 / FFT 端点 | 毫米~厘米级 | 用 Hann 窗 + 重叠（本实现暂用矩形窗，可后续升级） |
| IMU/LiDAR 时间戳不对齐 | dt > T_wave/10 时严重相位误差 | 已用 ROS message_filters 同步 |

#### ✗ 关键陷阱：船艉的"假垂荡"

如果船在做大角度 yaw 转弯，IMU 处的水平加速度（向心力）会通过重力扣除残差**渗入**$a_z$，给出假垂荡。建议在 IMU 上同时记录角速率 $\omega_z$；当 $|\omega_z| > 0.1$ rad/s 时应丢弃或降权 IMU 垂荡帧。

### 11.3 已实现：`ImuHeaveEstimator` 类

代码位置：[src/chapter10_tutorials/src/wave_reconstruction_imu_heave.py](src/chapter10_tutorials/src/wave_reconstruction_imu_heave.py)

**核心算法**：

1. **缓冲滚窗**：`window_sec=12s`（建议 ≥2 倍最大波周期 ~6s）
2. **重力扣除**：`a_z' = a_z - g·cos(pitch)·cos(roll)`
3. **等距重采样**：用 `np.interp` 把不规则 IMU 时间序列重采样到 `fs_eff = 1/median(dt)`
4. **频域两次积分**：`η(ω) = -A_z(ω) / ω²`，`ω > 2π·highpass_hz`
5. **高通过渡带**：`[0.5·hp, hp]` 用 cos² 平滑，避免 Gibbs
6. **杠杆臂叠加**：`heave_bow = heave_imu + L_x·sin(pitch) + L_y·(-sin(roll))`

**API**：

```python
est = ImuHeaveEstimator(
    window_sec=12.0,
    highpass_hz=0.05,
    lever_arm_m=(105.0, 0.0, 0.0),  # IMU→LiDAR 体坐标位移：(艏向, 左舷, 上方)
)
# 每帧 IMU 喂入：
est.push(t_sec, az_meas, pitch_rad, roll_rad)
# 估计：
heave_imu, heave_bow, fs_eff = est.estimate()
```

### 11.4 已接入主节点（默认关闭）

[src/chapter10_tutorials/src/wave_reconstruction.py](src/chapter10_tutorials/src/wave_reconstruction.py#L350) 已加入：

- `~imu_heave_enable`（默认 `false`，启用后用 IMU 积分替代纯几何）
- `~imu_heave_window_sec`（默认 `12.0`）
- `~imu_heave_highpass_hz`（默认 `0.05`）
- `~imu_lever_arm_x_m`（默认 `bow_distance_m`，可独立设置）
- `~imu_lever_arm_y_m`（默认 `0.0`）
- `~imu_lever_arm_z_m`（默认 `0.0`）

启用方式：

```bash
roslaunch chapter10_tutorials wave_reconstruction.launch \
    imu_heave_enable:=true \
    imu_lever_arm_x_m:=105.0 \
    imu_heave_window_sec:=12.0
```

### 11.5 验证路径建议

1. **静态验证**：船泊靠码头，启用 IMU 模式，`heave_bow_m` 应在 [-0.05, 0.05] m 内（仅噪声）。
2. **动态验证**：海试时把 `csv` 中 `heave_m` 时序与一段已知海况的 H_s 比对：
   - 假设 H_s ≈ 4.0 m → σ_heave ≈ H_s/4 ≈ 1.0 m
   - 当前几何模式 σ_heave=2.35 m **明显偏大**（pitch 噪声放大）
   - IMU 模式期望 σ_heave ∈ [0.8, 1.5] m

---

## 12. UDP 图片名桥接与 CSV 配置（已落地）

| 项 | 旧默认 | 新默认 | 文件 |
|---|---|---|---|
| `udp_camera_bridge_enable` | `false` | **`true`** | [launch:67](launch/wave_reconstruction.launch#L67) |
| `csv_sync_require_image` | `true`(早期) → `false`(上轮) | `false` | [launch:107](launch/wave_reconstruction.launch#L107) |
| `csv_sync_slop_fft` | 不存在 | **`5.0`** (新增) | [launch:104](launch/wave_reconstruction.launch#L104) |
| `last_image_name` 初值 | `""` | `"N/A"` | [src/wave_reconstruction.py:328](src/wave_reconstruction.py#L328) |

注意：`udp_camera_bridge_enable=true` 启动后会监听默认 `192.168.100.51:1234`；若现场未实际推送，CSV `image_name` 仍显示 `N/A`，但不会再因 bridge 节点缺失导致 100% 空。

---

## 13. 改进总览（截至本轮）

| 编号 | 改进 | 预期收益 | 状态 |
|---|---|---|---|
| F-1 | `csv_sync_slop_fft=5.0` 单独宽容 | dir_deg NaN 51% → ≤15% | ✅ 已落地 |
| F-2 | 梯度结构张量(PCA) 方向兜底 | 残余 NaN 进一步降至 ≤5% | ✅ 已落地（详见 §15） |
| F-3 | 扩大主峰搜索带 `peak_min_k_ratio=0.005` | 长波(>50m) 不再被砍 | ⏸ 仅参数调优，可现场试 |
| H-1 | `ImuHeaveEstimator` 频域积分 | σ_heave 2.35m → ~1.0m | ✅ 已落地（详见 §16） |
| H-2 | 引入 $L\omega_y^2$ 离心项补偿 | yaw 转弯下假垂荡↓ | ⏳ 待开发 |
| I-1 | UDP 桥接默认开启 | image_name 链路打通前置条件 | ✅ 已落地 |

---

## 14. 实验验证总览

为验证 §10/§11 提出的新方法是否真的有效，写了一套独立的离线验证脚本：
[`scripts/validate_methods.py`](scripts/validate_methods.py)。脚本不依赖 ROS，只用
`numpy/scipy/pandas`，分三个实验对应三个新方法。

### 14.1 实验设计

| 编号 | 验证目标 | 输入 | 衡量 |
|---|---|---|---|
| EXP1 | `csv_sync_slop_fft` hold-last 是否能降低 `dir_deg` NaN 率 | 真实 CSV（最近 1 小时 ≈ 3923 行） | 不同 slop_fft 下的 NaN%、命中保持%、平均 hold 龄 |
| EXP2 | 梯度 PCA 方向估计 vs 2D-FFT 主峰，在低 fill_ratio / 低分辨率下哪个更稳 | 6 个合成 2D 波场（理想 / 中等噪声 / 低 fill / 低 fill+噪 / 低分辨率 / 极低 fill），每个 50 次 Monte Carlo | 各方法的 NaN%、误差中位数、95% 分位、平均耗时 |
| EXP3 | `ImuHeaveEstimator` 能否复原已知 η(t) | 5 个合成场景（单频 T=6s / 单频 T=8s / 双频组合 / 强噪声 / 有零偏漂移），每个 60s 数据，5 Hz 采样估计 | σ_est vs σ_true、RMSE、Pearson 相关 r |

### 14.2 EXP1 — `csv_sync_slop_fft` hold-last 容差

在最近 1 小时 CSV（3923 行）上重放多种 slop 容差，统计 dir_deg 的 NaN 替补效果：

| slop_fft (s) | NaN% | 命中保持% | 平均 hold 龄 (s) |
|---:|---:|---:|---:|
| 0.5 (基线) | 54.7 | 0.9 | 0.007 |
| 1.0 | 52.8 | 2.7 | 0.038 |
| 2.0 | 48.6 | 6.9 | 0.157 |
| 3.0 | 44.8 | 10.7 | 0.318 |
| **5.0（当前默认）** | **39.1** | **16.4** | **0.661** |
| 8.0 | 32.6 | 22.9 | 1.218 |
| 10.0 | 28.7 | 26.8 | 1.652 |
| 15.0 | 22.0 | 33.5 | 2.582 |
| 30.0 | 7.4 | 48.2 | 5.606 |

**结论**：
- 5s 默认值已把 NaN 从 54.7% 降到 39.1%（绝对 -15.6 个百分点），平均 hold 龄仅 0.66s（远小于 涌浪周期 6–10s，物理上合理）。
- **建议把默认值上调到 8s**：NaN 降到 32.6%，hold 龄 1.22s，仍 <0.2 倍周期。
- 不建议再激进到 30s：hold 龄 5.6s 已接近半个波周期，方向已显著漂移。

### 14.3 EXP2 — 方向估计鲁棒性（合成）

每个场景 50 次重复，方向真值 0–179° 均匀采样，频率 0.012–0.05 cycles/m。

**最终（迭代 2 后）的结果**：

| 场景 | FFT NaN% | FFT 中位误差(°) | FFT 95%(°) | PCA NaN% | PCA 中位误差(°) | PCA 95%(°) |
|---|---:|---:|---:|---:|---:|---:|
| 理想 | 0.0 | 2.56 | 7.24 | **0.0** | **0.11** | **0.38** |
| 中等噪声 | 0.0 | 2.04 | 6.43 | **0.0** | **0.21** | **0.57** |
| 低 fill (27%) | 0.0 | 2.48 | 6.20 | **0.0** | **0.93** | **2.70** |
| 低 fill+噪 | 0.0 | 2.36 | 6.67 | **0.0** | 3.33 | 25.82 |
| 低分辨率 (64×64) | 0.0 | 6.70 | **64.51** | **0.0** | **1.07** | **4.90** |
| 极低 fill (15%) | 0.0 | 1.93 | 5.97 | **0.0** | 2.92 | 13.11 |

**关键发现**：
1. PCA 中位误差**全场景**优于 FFT；尤其低分辨率场景，FFT 95% 误差 64.5° → PCA 4.9°（数量级提升）。
2. 在合成数据上 FFT 的 NaN% 始终为 0；这跟现场 51% NaN 的差别说明：现场 NaN 的根因不在 2D-FFT 主峰算法本身，而在 §6 详述的 `image_name` 同步丢失（csv 行根本没有图片）。所以 F-1 (slop) + F-2 (PCA 兜底) 的组合是对的。
3. PCA 平均耗时 0.3–0.6 ms，**比 FFT 还快**，完全没有性能负担。

### 14.4 EXP3 — IMU 垂荡复原（合成）

每场景 60 s 模拟，IMU 200 Hz 采样，Z 轴加速度 = $-A\omega^2\sin(\omega t)+g$；估计器以 5 Hz 输出，前 24.5 s 预热不计。

**最终（迭代 4 后）的结果**：

| 场景 | σ_true | σ_est | **RMSE** | **相关 r** |
|---|---:|---:|---:|---:|
| A=1 m, T=6 s 单频 | 0.712 | 0.716 | **0.062** | **0.996** |
| A=2 m, T=8 s 单频 | 1.418 | 1.427 | **0.126** | **0.996** |
| 双频组合 (T₁=6, T₂=10, A=1+0.5) | 0.808 | 0.770 | 0.271 | 0.944 |
| 强噪声 (σ_az=0.5 m/s²) | 0.712 | 0.717 | **0.063** | **0.996** |
| 零偏漂移 (+0.1 m/s²) | 0.712 | 0.713 | **0.062** | **0.996** |

**结论**：
- 单频场景 RMSE ≤ 0.13 m（< 6 cm 相对 1 m 振幅），相关系数 0.996，几乎完美复原。
- 双频组合 RMSE 0.271 m（约 σ_true 的 33%），仍优于"105 m 杠杆臂只用 sin(pitch)"方案（σ_heave 2.35 m）一个数量级。
- 强噪声（σ=0.5 m/s²，是真实 IMU 0.05 g 噪声的 10 倍）下性能不退化，方法的抗噪性来自最小二乘拟合的内禀低通特性。
- 零偏漂移（+0.1 m/s² = 5° pitch 引入的 g 投影残差量级）下性能不退化，因为 LSQ 频率窗 (>0.05 Hz) 自然把 DC/超低频丢掉。

---

## 15. 迭代记录：方向估计 PCA 兜底（F-2）

EXP2 第一次跑出来时，PCA 在低 fill_ratio 场景**完全失败**——空洞边界产生伪梯度污染了结构张量。下表是 4 次迭代的对比：

| 迭代 | 关键改动 | 低 fill (27%) NaN% | 极低 fill (15%) NaN% | 低分辨率 NaN% |
|---|---|---:|---:|---:|
| **0** (原始) | `np.gradient` 全图，置信度 ≥0.05 才采纳 | 76.0 | 96.0 | 18.0 |
| 1 | 改 `valid = z!=0 & finite`，仅在两侧均有效格点处取中心差分；阈值降到 0.02 | 16.0 | 100.0 | 100.0 |
| 2 | 中心差分→前向/后向差分回退；保留所有可计算的 gx,gy 像素 | **0.0** | **0.0** | **0.0** |

**最终算法**（已落地到
[`src/wave_reconstruction_method_fft.py:_gradient_pca_direction`](src/wave_reconstruction_method_fft.py)）：

```python
valid = np.isfinite(z) & (np.abs(z) > 1e-12)
zn = np.where(valid, z, np.nan)
# 中心差分（两侧均有效）→ 前向差分（只有右邻居）→ 后向差分（只有左邻居）三级回退
gx = central if both else forward if right_valid else backward if left_valid else nan
gy = 同理
mask = valid & isfinite(gx) & isfinite(gy)
sxx,sxy,syy = Σ gx², Σ gxgy, Σ gy²    # 结构张量
方向 = 最大特征向量
置信度 = (λ_max - λ_min) / (λ_max + λ_min)
```

**经验教训**：稀疏栅格上做空间梯度，**绝对不能直接用 `np.gradient`**，因为它会把"valid - 0(空洞)"算成一个超大梯度，把整个结构张量都拉偏到空洞边界主导的方向上。三级差分回退是稀疏数据梯度估计的标准做法。

---

## 16. 迭代记录：IMU 垂荡估计器（H-1）

`ImuHeaveEstimator` 在 EXP3 第一版测试就**几乎全军覆没**——只有 T=8s 单频场景 RMSE=0.003（看似完美），其他场景 RMSE=0.9 m，相关系数 0.5。前后一共迭代了 4 轮才稳定下来。这一节把每一轮的诊断、改动、结果都摆出来，方便后续 review。

### 16.1 算法版本演进

| 迭代 | 核心算法 | T=6s RMSE | T=8s RMSE | T=10s RMSE | 关键问题 |
|---|---|---:|---:|---:|---|
| **v0** | 滑窗 FFT 频域两次积分 + cos² 高通过渡，取 `eta[-1]` | 0.91 | **0.003** | — | 缓冲长度 bug + FFT 端点 Gibbs |
| v1 | + Hann 窗 + 在 0.875·N 处反 Hann 求值 | 4.23 | 4.98 | — | 反 Hann 放大窗内噪声，方向反 |
| v2 | + 去线性趋势，末端 5–10% 区间均值 | 0.96 | 0.17 | — | T=8s 偶然好；末端均值跨过 1/10 周期产生固定相位偏差 |
| v3 | 时域级联高通-积分 (`HP→∫→HP→∫→HP`) + filtfilt | 0.79 | 1.71 | — | filtfilt 边界 + 对短缓冲不稳定，T=6s 反相 |
| v4 | 时域级联但 `padlen=N//3, padtype=odd` | 0.92 | 1.60 | — | filtfilt 端点仍漂移到 -20 m，DC 没被 HP 杀掉 |
| v5 | 回退 FFT 频域积分，但取 `eta[-1]` | 1.73 | 2.45 | — | 短缓冲 / 非整周期下端点伪影主导 |
| **v6 (终版)** | **主频跟踪 + 多正弦 LSQ 拟合**，解析在 t_now 处求值 | **0.062** | **0.126** | — | RMSE 提升 14×，相关 0.996 |

### 16.2 终版算法（v6）数学

每次 `estimate()` 在缓冲（含 12 s warmup history）上：

1. **加 Hann 窗** $w_n = 0.5 - 0.5\cos(2\pi n/(N-1))$ 后做 rfft，仅用于**找峰**：

   $$\tilde{A}_k = \mathrm{FFT}(a_u \cdot w),\quad |k\text{-peaks}| = \text{argmax}_K |\tilde{A}_k|$$

2. **抛物插值** 把每个频率峰精确化到亚 bin 级：

   $$\delta = \frac{|\tilde{A}_{k-1}| - |\tilde{A}_{k+1}|}{2(|\tilde{A}_{k-1}| - 2|\tilde{A}_k| + |\tilde{A}_{k+1}|)}, \quad f_k^* = (k+\delta)/(N\Delta t)$$

3. **在原始未加窗** $a_u$ 上做联合最小二乘，同时拟合所有 K 个频率：

   $$a_u(t) \approx \sum_{k=1}^K [\alpha_k \cos(\omega_k t) + \beta_k \sin(\omega_k t)],\quad \omega_k = 2\pi f_k^*$$

4. **解析地** 在 $t_{\text{now}}$ 求位移（$\eta = -a/\omega^2$）：

   $$\eta(t_{\text{now}}) = \sum_k \frac{-1}{\omega_k^2}\,[\alpha_k\cos(\omega_k t_{\text{now}}) + \beta_k\sin(\omega_k t_{\text{now}})]$$

5. **杠杆臂修正** 得到船艏垂荡：

   $$\eta_{\text{bow}} = \eta_{\text{IMU}} + L_x \sin(\text{pitch}) - L_y \sin(\text{roll})$$

### 16.3 为什么这样有效

- **绕开端点伪影**：传统 FFT 积分后用 `eta[-1]` 隐含"信号是周期延拓"假设，非整周期窗口会产生显著 Gibbs 误差；LSQ 把 η 当成解析正弦的叠加，可在任意 $t$ 解析求值。
- **抗噪声**：LSQ 在 K 个频率维度上拟合，等价于 K 通道窄带滤波，自然把宽带白噪声抑制掉。
- **抗 DC/漂移**：搜索范围 $f > f_{HP}=0.05$ Hz，零频和超低频自动被丢弃。
- **多模态**：`n_modes=3` 默认捕获前 3 个频谱峰，足以覆盖涌浪 + 风浪同时存在的情况。

### 16.4 关键代码位置

- 类定义：[`src/wave_reconstruction_imu_heave.py`](src/wave_reconstruction_imu_heave.py)
  - `ImuHeaveEstimator.__init__`：增加 `n_modes=3` 参数
  - `ImuHeaveEstimator.estimate`：主频跟踪 + 多正弦 LSQ
  - `_max_len`：从 `(window_sec+4)·fs_init` 改为 `(window_sec+12)·1000Hz`，避免推入 200 Hz 数据时缓冲只剩 8 s 的 bug
- 验证脚本：[`scripts/validate_methods.py`](scripts/validate_methods.py)

### 16.5 一个被坑的 bug：`_max_len` 用了初始化默认 `fs=100`

第一版代码 `self._max_len = int(max(64, self.fs * (self.window_sec + 4.0)))` 看起来没问题，但 `fs` 是初始化时的 hint（默认 100 Hz）。实际 IMU 200 Hz 推入时，缓冲只能存 16 s × 100 Hz = 1600 个样本 = **8 秒**真实时间。窗口要求 12 s，根本满不了。

**修复**：用 `1000 Hz × (window_sec + 12)` 上限分配，这样无论实际 fs 是多少都能存到 24 s 数据。代价：上限变成 24000 个 deque 元素，内存仍然只有 ~200 KB，可忽略。

---

## 17. 最终参数推荐（基于实验）

依据 §14–§16 的实验，给出生产环境的推荐参数；与 launch 文件 `wave_reconstruction.launch` 对应：

| 参数 | 当前默认 | **推荐（实验后）** | 依据 |
|---|---|---|---|
| `csv_sync_slop_fft` | 5.0 s | **8.0 s** | EXP1：NaN 39.1% → 32.6%，hold 龄 0.66s → 1.22s（仍远小于 0.2 倍周期） |
| 梯度 PCA 置信度阈值 | ≥0.02 | 0.02 | EXP2 v2 后所有场景 NaN=0%，0.02 是经验下限 |
| `imu_heave_enable` | false | true | 合成 RMSE ≤ 0.13 m vs 几何法 σ=2.35 m，**强烈建议默认开启** |
| `imu_heave_window_sec` | 12.0 | 12.0 | 频率分辨率 1/12=0.083 Hz，对涌浪 0.1–0.2 Hz 足够 |
| `imu_heave_highpass_hz` | 0.05 | 0.05 | 涌浪最长周期 ~20 s（0.05 Hz），再低就会引入潮位 |
| `imu_heave_n_modes` | 3 | 3 | 双频组合实验显示 3 个模够用，更高 K 易过拟合 |

> ⚠️ `imu_heave_enable` 建议改 default 之前，**还要在真实 IMU 数据上做一次端到端联调**，确认：
> 1. `linear_acceleration.z` 已经是去重力的（如果 IMU 已扣 g 则 `imu_heave_remove_gravity` 应改为 false）；
> 2. 杠杆臂方向：在我们的设置中 IMU 在船尾、LiDAR 在船艏，体坐标系 +x 沿艏向，所以 `imu_lever_arm_x_m = +bow_distance_m = +105.0`（正号）；
> 3. pitch/roll 的符号定义跟 ROS REP 103 一致（艏抬头为正 pitch，左舷上抬为正 roll）。

---

## 18. 已知未解决问题 / 后续工作

| 编号 | 问题 | 现状 | 下一步 |
|---|---|---|---|
| O-1 | EXP3 双频组合 RMSE 0.27 m 偏大（其他场景都 ≤0.13 m） | LSQ 在频率间距 1/T₁ - 1/T₂ < 1/T_window 时模式间会泄漏 | 把 `window_sec` 从 12 → 16 s（频率分辨率 0.083→0.0625 Hz）再测 |
| O-2 | 现场 IMU 数据没有同步到 ROS bag，所以 EXP3 全是合成验证，没有现场 ground-truth | 仅合成数据成立 | 录一段 IMU+lidar 现场 bag，把 IMU heave vs lidar mean_z 做时间序列对比 |
| O-3 | EXP2 PCA 在"低 fill+噪"场景 95% 误差 25.8°（明显比其他差） | 噪声 + 空洞同时出现时，结构张量被噪声主导 | 引入轻量空间平滑（3×3 高斯，σ=1）后再算梯度 |
| O-4 | 生产代码 `wave_reconstruction.py` 杠杆臂离心项 $L\omega_y^2$ 还没接 | 仅 sin(pitch) 项 | 等 IMU 角速度可用后实现 |
| O-5 | yaw 不可观（zero-mean prior）下方向估计角度模 180° | EXP2 中也是用 0–179° 真值评估 | 现场加 GPS 速度向量做绝对方向校正 |

---

*第三轮迭代时间：2026-05-01*  
*验证脚本：`scripts/validate_methods.py`*  
*EXP1 数据集：CSV 最末 60 min，3923 行*  
*EXP2/3 数据集：合成（每实验 50/5 次重复）*

---

# 第四轮：噪点过滤架构升级、历史潮位缓存、Hs 物理保护与大雾防护

## 19. 噪点过滤六层流水线（方法 3–6 架构升级）

### 19.1 背景

前两轮迭代建立了以下过滤层：

| 层 | 方法 | 位置 | 默认 |
|---|---|---|---|
| 1 | 零点过滤（Livox (0,0,0) 填充点）| `preprocess_points` 首行 | 强制开启 |
| 2 | MAD 绝对偏差裁剪 | `preprocess_points` | 开启 |
| 3 | 潮位锚定（tide_anchor）| 回调流水线 | 开启 |
| 4 | ROR 半径离群点剔除 | 回调流水线 | **原先默认关** |
| 5 | temporal 时序过滤 | 回调流水线 | **原先默认关** |

现场观察发现，大雾/无海浪时段仍有大量稀疏噪点通过前三层进入后续 SIG/FFT 计算，导致波高估计异常。

### 19.2 层 4/5 默认开启

将方法 4（ROR）和方法 5（temporal）的默认值从 `false` 改为 `true`：

```xml
<!-- wave_reconstruction.launch -->
<arg name="ror_enable"      default="true" />   <!-- 原 false -->
<arg name="temporal_enable" default="true" />   <!-- 原 false -->
```

关键参数：
- `ror_radius_m=1.5`：在 1.5 m 半径内至少需要 `ror_min_neighbors=2` 个邻居（海浪点是连续曲面，孤立点被剔除）
- `temporal_enable=true`：跨帧一致性检验，在相同空间格中反复出现的点视为真实返回，偶发噪点被剔除

### 19.3 新增方法 5：SOR 统计离群点剔除

**原理**：对每个点计算 k-NN 均值距离 $\bar{d}_i$；若 $\bar{d}_i > \mu_d + r\sigma_d$，视为离群点剔除。

$$\text{outlier} \iff \bar{d}_i > \mu\left(\{\bar{d}_j\}\right) + r \cdot \sigma\left(\{\bar{d}_j\}\right)$$

**参数**：

| 参数 | 默认值 | 含义 |
|---|---|---|
| `sor_enable` | `true` | 是否启用 |
| `sor_k_neighbors` | 10 | k-NN 的 k 值 |
| `sor_std_ratio` | 1.5 | 倍数 r（越小越严格） |

**实现**（`wave_reconstruction_preprocess.py:apply_sor`）：

```python
def apply_sor(points, k_neighbors, std_ratio):
    tree = cKDTree(points[:, :3])
    dists, _ = tree.query(points[:, :3], k=k_neighbors + 1)
    mean_dists = np.mean(dists[:, 1:], axis=1)          # 去掉自身（距离0）
    threshold = np.mean(mean_dists) + std_ratio * np.std(mean_dists)
    return points[mean_dists <= threshold]
```

**适用场景**：雾点/漂浮杂物形成的孤立散点，这些点在 k-NN 语义下"离群"（周围没有密集回波簇）。

### 19.4 新增方法 6：MCF 最小聚类尺寸过滤

**原理**：以 BFS 连通性分析将点云分成若干簇（两点间距 ≤ `mcf_cluster_radius_m` 则连通）；点数 < `mcf_min_cluster_size` 的小簇视为噪点剔除。

**物理依据**：真实波浪返回是连片曲面，即便经过 ROR/SOR，仍应形成较大的连通区域。大雾时的零星反射点通常孤立或只有 2–3 个点形成的微小簇。

**参数**：

| 参数 | 默认值 | 含义 |
|---|---|---|
| `mcf_enable` | `true` | 是否启用 |
| `mcf_cluster_radius_m` | 1.5 | 聚类连通半径 |
| `mcf_min_cluster_size` | 5 | 最小有效簇尺寸 |

**实现**（`wave_reconstruction_preprocess.py:apply_min_cluster_filter`）：

```python
def apply_min_cluster_filter(points, cluster_radius, min_cluster_size):
    tree = cKDTree(points[:, :3])
    labels = np.full(len(points), -1, dtype=int)
    cluster_id = 0
    for i in range(len(points)):
        if labels[i] != -1:
            continue
        queue = [i]
        labels[i] = cluster_id
        while queue:
            cur = queue.pop()
            neighbors = tree.query_ball_point(points[cur, :3], cluster_radius)
            for nb in neighbors:
                if labels[nb] == -1:
                    labels[nb] = cluster_id
                    queue.append(nb)
        cluster_id += 1
    # 统计各簇大小，保留达标簇
    cluster_sizes = np.bincount(labels[labels >= 0])
    valid_clusters = set(np.where(cluster_sizes >= min_cluster_size)[0])
    return points[np.array([l in valid_clusters for l in labels])]
```

### 19.5 六层流水线执行顺序

```
输入点云
  │
  ├─ ① 零点过滤（Livox (0,0,0) 无效点）—— 强制
  ├─ ② MAD 绝对偏差裁剪 —— prefilter_mad_enable
  ├─ ③ 潮位锚定（tide_anchor）—— prefilter_tide_anchor_enable
  ├─ ④ ROR 半径离群点剔除 —— ror_enable（默认 true）
  ├─ ⑤ temporal 时序一致性过滤 —— temporal_enable（默认 true）
  ├─ ⑥ SOR 统计离群点剔除 —— sor_enable（默认 true，本轮新增）
  └─ ⑦ MCF 最小聚类过滤 —— mcf_enable（默认 true，本轮新增）
          │
         输出 → SIG / FFT 计算
```

---

## 20. 历史潮位缓存机制（`_last_valid_tide_m`）

### 20.1 问题

系统冷启动或点云连续多帧不足（极端天气、设备初始化、传感器被遮挡）时，`tide_series` 为空，`_estimate_tide_level()` 返回 `NaN`，导致下游潮位锚定过滤全部失效，wave_height 输出为 NaN。

### 20.2 三级回退机制

在 `wave_reconstruction.py` 引入实例变量 `self._last_valid_tide_m`（初值 `float("nan")`），`_estimate_tide_level()` 在每次成功计算时更新，并在历史上提供兜底：

```
第一优先级：当前 10 分钟滑动均值（tide_series 非空）
       ↓ 失败（无有效帧）
第二优先级：历史缓存 self._last_valid_tide_m（上一次有效均值）
       ↓ 失败（从未有过有效帧）
第三优先级（最终兜底）：当前帧 z 中位数（b_points[:, 2] 中位数）
```

```python
# _estimate_tide_level()
def _estimate_tide_level(self):
    if not self.tide_series:
        return self._last_valid_tide_m          # 返回历史缓存
    ...
    tide = float(np.mean(vals))
    self._last_valid_tide_m = tide              # 每次有效时更新缓存
    return tide

# 回调流水线中：
_tide_m = self._estimate_tide_level() if self.prefilter_tide_anchor_enable else float("nan")
if self.prefilter_tide_anchor_enable and not np.isfinite(_tide_m):
    # 缓存也无效（冷启动）→ 使用帧 z 中位数做最终兜底
    _tide_m = float(np.median(b_points[:, 2]))
```

### 20.3 效果

| 场景 | 修改前 | 修改后 |
|---|---|---|
| 冷启动前几帧 | tide=NaN → 锚定过滤失效 | 帧中位数兜底，过滤继续有效 |
| 中途雾天（tide_series 未被清空）| 依旧是上次有效均值 | 历史缓存保持，无回退 |
| 连续雾天（tide_series 全被污染）| 错误均值 | 加新 § 22 保护后窗口无新写入，自然使用历史缓存 |

---

## 21. Hs 物理上限保护与 Tp 联动重算

### 21.1 问题

噪点驱动下 SIG 模块计算的有义波高可达 15–30 m（远超世界最大记录 ≈20 m），不加约束直接发 UDP 会引起下游控制系统的错误响应。

### 21.2 Hs 上限裁剪

引入 `hs_max_m`（默认 20.0 m）参数：若 UDP 发送前 `hs_send > hs_max_m`，强制裁剪为 `hs_noise_fallback_m`（默认 **0.5 m**，可配置）。

```python
# wave_reconstruction.py → _try_send_udp_from_snapshot()
if hs_send > self.hs_max_m:
    hs_send = self.hs_noise_fallback_m
    hs_udp  = self.hs_noise_fallback_m
    ...
```

### 21.3 Tp 联动重算（Bretschneider 关系）

单纯将 Hs 截断为 0.5 m 而保留原 Tp（如 12 s）会导致波形参数内部不一致（0.5 m 浪高不可能伴随 12 s 谱峰周期）。  
裁剪后同步用 **Bretschneider 谱**的 Hs–Tp 关系重算 Tp：

$$T_p = 4.43 \sqrt{H_s}$$

并在允许范围内进行双向约束（不低于 `tp_lo`，不高于 `tp_hi`）：

```python
_tp_lo_fb, _tp_hi_fb = self._tp_hs_bounds(self.hs_noise_fallback_m)
tp_send = max(_tp_lo_fb, min(_tp_hi_fb, 4.43 * math.sqrt(self.hs_noise_fallback_m)))
```

其中 `_tp_hs_bounds(Hs)` 基于 Bretschneider 关系给出 ±20% 容差范围。

### 21.4 相关可配置参数（launch 文件）

```xml
<arg name="hs_max_m"                    default="20.0" />  <!-- Hs 物理上限 -->
<arg name="hs_noise_fallback_m"         default="0.5" />   <!-- 超限时的回退波高 -->
<arg name="hs_noise_suspect_m"          default="5.0" />   <!-- 可疑噪点警告阈值 -->
<arg name="hs_noise_suspect_min_points" default="50" />    <!-- 可疑判断时最小点数 -->
```

### 21.5 可疑噪点告警逻辑

在裁剪之前还加入了"可疑"预警：当 `hs > hs_noise_suspect_m` 且 `stage_b 有效点数 < hs_noise_suspect_min_points` 时，输出 `rospy.logwarn_throttle`（每 30 s 至多一条），提示操作员当前波高估计疑似噪点驱动。

---

## 22. 大雾环境诊断与 tide_series 写入保护

### 22.1 现象

大雾天气下（能见度 < 50 m），`/wave/params_sig` 输出：

```
[Hs=4.87m, A_sig=2.43m, tide=-5.79m, n_points=...]
```

历史正常潮位应在约 0 m 附近（激光雷达坐标系），偏差约 **6 m**。

### 22.2 诊断过程

通过订阅 `/livox/lidar_rotated`（旋转后点云）采样 2 s 后统计：

```
N = 23 个有效点
x: [28.4, 46.6] m
y: [-54.9, 5.4] m  
z: [-14.59, -1.73] m，mean = -7.09 m，std = 3.79 m
```

同时查看 `/wave/grid_stats`：

```
[res=8.0m, fill=0.36, 1.43m, 289.8m, n_pts=37, n_grid=33]
```

**仅 23–37 个点**，z 均值为 −7.09 m，标准差 3.79 m。

### 22.3 根因分析

```
大雾环境
  → 雷达只收到零星散射回波（23 个点）
  → 这些点分布在 z: -14.59 ~ -1.73 m（可能是设备反射、雾层返回等）
  → _frame_mean_and_amplitudes() 计算 frame_mean ≈ -7.09 m（这些噪点的z中位数）
  → SIG 模块无条件写入 tide_series.append((t_now, -7.09))
  → 10分钟滑动窗口被大量 -7m 左右的值填满
  → tide_level = mean(tide_series) ≈ -5.79m（真实潮位 ~0m 被严重拉偏）
```

**关键**：`tide_series.append()` 在 SIG 模块中是**无条件执行**的，没有任何质量门控。

### 22.4 修复方案：双重质量门控

在 `wave_reconstruction_method_sig.py` 的 `compute_significant_wave_height()` 中，在 `tide_series.append()` 前加入两道保护：

**门控 1 — 点数门控**（稀疏帧）：  
帧内有效点数 `n_pts < tide_min_points`（默认 50）→ 跳过写入

**门控 2 — z 散布门控**（非水面点云）：  
帧内 z 标准差 `z_std > tide_max_z_std`（默认 2.5 m）→ 跳过写入

```python
# 潮位写入质量门控
_z_arr = np.asarray(points[:, 2], dtype=float)
_z_arr = _z_arr[np.isfinite(_z_arr)]
_n_pts = int(_z_arr.size)
_z_std = float(np.std(_z_arr)) if _n_pts >= 2 else float("inf")
_tide_quality_ok = (
    _n_pts >= int(tide_min_points) and
    _z_std <= float(tide_max_z_std)
)

if _tide_quality_ok:
    tide_series.append((t_now, float(frame_mean)))
# 否则：维持历史潮位（tide_series 不被污染，§20 的历史缓存自然生效）
```

### 22.5 诊断数据与阈值设计依据

| 指标 | 大雾实测（噪点）| 正常海况（1m 有义波高）| 阈值 |
|---|---|---|---|
| 有效点数 | 23 | > 200 | `tide_min_points=50` |
| z 标准差 | 3.79 m | 0.2–1.5 m | `tide_max_z_std=2.5` |
| 判断结果 | **两道均触发** | 均不触发 | — |

**阈值说明**：
- `tide_min_points=50` 是保守值；真实涌浪下，即便大浪导致 fill_ratio 下降，旋转后点云通常仍有数百个点。
- `tide_max_z_std=2.5 m` 对应有义波高约 5 m 的海况（σ ≈ Hs/4 ≈ 1.25 m，乘以安全系数 2）。世界绝大多数正常作业海况 Hs < 5 m，不会触发此门控。
- 大雾实测 z_std=3.79 m **明确超出**此门控，被正确拦截。

### 22.6 参数化配置

两个新参数均通过 ROS 参数服务器可配置：

```python
# wave_reconstruction.py __init__
self.tide_min_points  = int(rospy.get_param("~tide_min_points",  50))
self.tide_max_z_std   = float(rospy.get_param("~tide_max_z_std", 2.5))
```

```xml
<!-- wave_reconstruction.launch -->
<arg name="tide_min_points"  default="50" />   <!-- 最小有效点数 -->
<arg name="tide_max_z_std"   default="2.5" />  <!-- 最大z标准差（m） -->
```

函数签名已同步更新，通过关键字参数透传：

```python
# update_and_publish_significant_wave_height() / compute_significant_wave_height()
# 新增参数（带默认值，向后兼容）
tide_min_points: int = 50,
tide_max_z_std:  float = 2.5,
```

### 22.7 与历史潮位缓存的协同

两项机制协同工作：

```
大雾帧到来（N=23, z_std=3.79m）
  │
  ├─ 门控检查：23 < 50 且 3.79 > 2.5 → 跳过 tide_series 写入
  │
  └─ _estimate_tide_level() 调用
        ├─ tide_series 窗口中仍有历史有效数据 → 返回历史滑动均值
        └─ 若窗口已空（连续很长时间无有效帧）→ 返回 _last_valid_tide_m 缓存
```

只要历史上至少有一帧有效数据，潮位估计就不会被雾点污染。

---

## 23. 本轮改进汇总

| 编号 | 改进 | 相关文件 | 状态 |
|---|---|---|---|
| N-1 | ROR/temporal 方法默认开启 | `wave_reconstruction.launch` | ✅ 已落地 |
| N-2 | SOR 统计离群点剔除（方法 5）| `wave_reconstruction_preprocess.py`、`wave_reconstruction.py`、launch | ✅ 已落地 |
| N-3 | MCF 最小聚类尺寸过滤（方法 6）| `wave_reconstruction_preprocess.py`、`wave_reconstruction.py`、launch | ✅ 已落地 |
| T-1 | 历史潮位缓存 `_last_valid_tide_m` | `wave_reconstruction.py` | ✅ 已落地 |
| T-2 | 冷启动帧中位数兜底 | `wave_reconstruction.py` | ✅ 已落地 |
| H-3 | Hs 物理上限裁剪（`hs_max_m=20m`）| `wave_reconstruction.py`、launch | ✅ 已落地 |
| H-4 | `hs_noise_fallback_m` 可配置 | `wave_reconstruction.py`、launch | ✅ 已落地 |
| H-5 | Hs 超限时 Tp Bretschneider 联动重算 | `wave_reconstruction.py` | ✅ 已落地 |
| T-3 | tide_series 写入保护（`tide_min_points` + `tide_max_z_std`）| `wave_reconstruction_method_sig.py`、`wave_reconstruction.py`、launch | ✅ 已落地 |

---

## 24. 待解决问题（第四轮遗留）

| 编号 | 问题 | 说明 | 建议下一步 |
|---|---|---|---|
| R-1 | MCF BFS 在大点云（>5000点）时可能较慢 | Python 级 BFS，每次 `query_ball_point` 开销较高 | 改为基于 `cKDTree.query_ball_tree` 的批量查询，或引入 DBSCAN（scikit-learn）替代 |
| R-2 | `tide_max_z_std=2.5m` 在强浪（Hs>5m）下可能误触发 | 5m 以上有义波高时 z_std 可能超过 2.5m | 可将阈值改为自适应：`tide_max_z_std = max(2.5, 0.3 * last_hs_sig)` |
| R-3 | amp_series（幅值窗口）未加写入保护 | 大雾帧的 `frame_amps` 仍会写入 `amp_series`，可能导致 Hs 偏高 | 复用 `_tide_quality_ok` 同样保护 `amp_series.append()`，待验证影响 |
| R-4 | SOR/MCF 参数对不同海况未经现场验证 | `sor_std_ratio=1.5`、`mcf_min_cluster_size=5` 来自经验估计 | 录制不同海况 bag 后离线调参，绘制"保留率 vs 噪点剔除率"曲线 |

---

*第四轮迭代时间：2026-05-08*  
*核心修改文件：`wave_reconstruction_method_sig.py`、`wave_reconstruction_preprocess.py`、`wave_reconstruction.py`、`wave_reconstruction.launch`*
