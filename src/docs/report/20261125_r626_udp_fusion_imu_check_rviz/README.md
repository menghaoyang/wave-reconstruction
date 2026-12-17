# R6.26 RViz 开机自启 / UDP 多口径融合 / IMU 交叉校验

日期：2026-11-25

---

## 一、三个 Tp 算法分别是什么（回答）

`_try_send_udp_from_snapshot` 里 Tp 有三个候选来源，**算法完全不同**：

### 1. `snap.tp_spec` —— 探针谱（ZC 探针融合 rFFT）★优先级最高

链路：探针阵每条 `η(t)` → 分段（`probe_grid_seg_sec`）加 Hann 窗 → rFFT →
**跨探针 × 跨段平均功率谱** → 取峰 → 抛物线插值。

```python
# wave_reconstruction_method_zc.py
t_p_spec_fused = float(_tp_ens)     # 集合谱峰（全部探针×全部段平均）
zc_series["fused_tp_spec"] = ...
```

物理：真·波浪谱峰周期。频带受 ZC 模块的 2.5–20 s 约束。
CSV 列 = `zc_tp_spec_s`。

### 2. `snap.tp_sig_s` —— SIG 波高时间序列的 rFFT

```python
def _estimate_tp_from_sig_hs(self):
    """对 SIG Hs 时间序列做 rFFT，返回主周期"""
    v_uni -= np.mean(v_uni)
    fft_amp = np.abs(np.fft.rfft(v_uni * np.hanning(len(v_uni))))
    f_lo, f_hi = 1/20.0, 1/2.5      # 只取 [1/20, 1/2.5] Hz
    band = (freqs >= f_lo) & (freqs <= f_hi)
```

物理：**波高包络的起伏周期**，不是波面周期。群波周期（group period）
通常是谱峰周期的 1.2~2 倍，所以它**天然偏长**。用途是「波群"节拍"」。

### 3. `snap.fft_period_s` —— 空间 2D-FFT 谱峰

链路：`_analyze_wave()` 把点云栅格化成 `(x,y)` 网格 → 2D FFT → `(kx,ky)` 谱 →
取峰 → `k=ω²/g` 反解周期。

**⚠ 当前完全不工作**：受 `analyze_grid_enable` 控制，该参数默认 **False**
（现行十口径方案走探针/LSE，不用 FFT 网格），所以恒为 NaN。

### 优先级与过滤

```python
_tp_lo, _tp_hi = self._tp_hs_bounds(hs_udp)   # ≈ [2.4√Hs, 9.5√Hs] ∩ [2.5, 20]
if snap.valid_probes >= 1:   # ZC 可信 → 优先 tp_spec，再 tp_sig，再 fft
else:                        # ZC 不可信 → 优先 fft，再 tp_sig，再 tp_spec
```

**⚠ 发现一个实际问题**：`_tp_hs_bounds` 的上界 `9.5√Hs` 对涌浪过严。
现场 Hs=0.16 m ⇒ 上界 3.8 s，而探针谱给出 17.35 s 的长涌被过滤掉 ⇒
`tp_send` 只能 hold 旧值 ⇒ **UDP 的 Tp 恒为 2.932 s 不动**。
`9.5√Hs` 来自风浪充分成长经验式，对涌浪不适用（涌浪 H/L 可以极小而周期很长）。
建议改成用 **波陡/波长** 判据（如 `Hs/(gT²/2π) > 0.001`）而不是 `√Hs` 比例。
本次**未改**（用户未要求），仅记录。

---

## 二、RViz 开机自启（已实现）

### 根因回顾

`livox_lidar_rviz.launch` 第 10 行 `rviz_enable` 默认 **true**，但
`start_wave_livox.sh` 在 `DISPLAY` 为空时主动传 `rviz_enable:=false`
（防无 X 环境下 `respawn="true"` 的 rviz 反复重启）。systemd 服务不带 DISPLAY
⇒ 开机自启下 RViz 被关。

### 修复

`deploy/wave_autostart.service` 增加：

```ini
Environment="DISPLAY=:0"
Environment="XAUTHORITY=/home/ouc/.Xauthority"
```

前提已核实存在：`who` 显示 `ouc :0`、`~/.Xauthority` 存在、`/tmp/.X11-unix/X0` 存在。

### 实测

```
systemctl is-active wave_autostart.service → active
pgrep -af rviz →
  roslaunch .../livox_lidar_rviz.launch            ← 注意：无 rviz_enable:=false
  /opt/ros/noetic/lib/rviz/rviz -d .../display_lidar_points.rviz
```

**RViz 已随开机自启正常打开。**

---

## 三、UDP 多口径融合（已实现）

### 改造前的问题

| 字段 | 旧来源 | 问题 |
|---|---|---|
| Hs | `snap.hs_sig` | 只取**时域 SIG 单一口径** |
| Tp | `snap.tp_spec` 优先 | 见第一节，受 `_tp_hs_bounds` 过严影响会 hold |
| dir | `snap.dir_deg` = `last_fft_direction_deg` | 绑在 `analyze_grid_enable=False` 的**已停用路径** ⇒ 恒发 `000` |

### 新实现

**Hs = 5 个波高口径的中位数**

| 口径 | 话题 | 索引 | CSV 列 |
|---|---|---|---|
| 时域 4σ | `/wave/params_hs_ts` | [0] | `hs_ts_4sigma_m` |
| 时域 SIG | `/wave/params_hs_tdsig` | [0] | `hs_tdsig_m` |
| 上跨零点 Hm0 | `/wave/params_zc` | [2] | `zc_hm0_spec_m` |
| 探针谱 Hm0 | `/wave/probe_grid_params` | [0] | `pg_hm0_m` |
| LSE Hm0 | `/wave/lse_spectrum` | [2] | `lse_hm0_m` |

**dir = 3 个浪向口径的圆形中位数**

| 口径 | 话题 | 索引 | 原始语义 |
|---|---|---|---|
| LSE | `/wave/lse_spectrum` | [0] | 传播方向，mod 180 |
| 探针阵 | `/wave/probe_dir` | [0] | 传播方向，**360°** |
| 梯度 | `/wave/grad_dir` | [0] | ∇η = 传播方向，mod 180 |

### ★ 方向语义（最容易搞错的一处，已用测试锁定）

用户要求「**迎浪 = 180°，随浪 = 0°**」。设船艏 = +X = 方位 0°：

| 情形 | 来源方位 | 传播方向 | 要求报 |
|---|---|---|---|
| 迎浪（波从船艏来） | 0° | **180°** | 180° |
| 随浪（波从船艉来） | 180° | **0°** | 0° |

⇒ **「迎浪180、随浪0」恰好等于传播方向本身**。三个口径给的都是传播方向，
所以取融合值即可，**不能再 +180**。

（旧 FFT 路径的 `direction_deg` 是**来源方位**，那边 `(deg+180)%360` 才对；
本次融合不经过那条路径，初版实现误加了 +180，已修正并被
`test_probe_alone_passthrough_no_180_shift` 锁死。）

### 二义性消解

`lse`/`grad` 只给 mod 180（波往 0° 走与往 180° 走，梯度/功率谱完全相同）。
消解顺序：
1. 有 `probe`（360° 完整）⇒ 用它作参考，把 mod180 的值展开到最近的 360° 分支；
2. 无 `probe` ⇒ 用上一轮已发送值 `last_udp_dir_deg`（已是传播方向）作参考。

### 实现方式

不在发布点插桩，而是**订阅自己的输出话题**（与既有 `_cb_hs_ts_ref` 同一模式）：

```python
for _key, _topic, _idx, _dst in (
    ("hs_4sigma", "/wave/params_hs_ts",      0, "hs"),
    ("hs_tdsig",  "/wave/params_hs_tdsig",   0, "hs"),
    ("hs_zc",     "/wave/params_zc",         2, "hs"),
    ("hs_pg",     "/wave/probe_grid_params", 0, "hs"),
    ("hs_lse",    "/wave/lse_spectrum",      2, "hs"),
    ("dir_lse",   "/wave/lse_spectrum",      0, "dir"),
    ("dir_probe", "/wave/probe_dir",         0, "dir"),
    ("dir_grad",  "/wave/grad_dir",          0, "dir"),
):
    rospy.Subscriber(_topic, Float32MultiArray,
                     self._make_caliber_cb(_key, _idx, _dst), queue_size=1)
```

好处：各口径在什么线程/周期算出都不影响融合；NaN 不覆盖旧值（避免集合抖动）。
新增参数：`udp_caliber_fresh_sec=60`（陈旧剔除）、`udp_hs_fuse=median|mode`、
`udp_dir_fuse=median`。

### 实测

```
$WAVE,2.932,0.155,025     ← 旧行为是 ...000
$WAVE,2.932,0.155,025
/wave/params_udp = [2.932, 0.1596, 20.706]
```

核对 Hs：5 口径 = 0.1578 / 0.1582 / 0.1611 / 0.1607 / 0.1563
→ 中位 **0.1582**，UDP 输出 0.1596~0.1620 ✓（含滑动窗口平滑）

核对 dir：probe=283.1°（−76.9），grad=19.3° → 融合 **20.7°** ✓
**dir 从恒 000 变为随数据变化。**

---

## 四、`/wit/imu` 交叉校验（已实现）

### 设计

- 补偿仍**只用 `/livox/imu`**（`rot_topic`），`/wit/imu` **不参与任何计算**；
- 两路各用一个独立的 `ImuAttitudeEstimator`（kp=0.2、ki=0，**同算法同参数**保证可比）；
- 发布 `/wave/imu_check`（11 字段）：
  `[livox_rpy, wit_rpy, d_roll, d_pitch, age_livox, age_wit, ok]`

### ★ 为什么必须「去均值」再比

现场实测两路 IMU **安装姿态完全不同**：

| | roll | pitch |
|---|---|---|
| `/livox/imu` | −2.39° | **55.61°**（装在 56° 倾斜支架） |
| `/wit/imu` | +1.27° | **0.57°**（独立水平安装） |

绝对 pitch 差恒 **55.04°**（p10~p90 = 54.99~55.12，极稳定）。直接比会永远报警。
真正要校验的是「两者是否测到同一条船的同一运动」，所以各自减去自身滑动均值后再比。

### 实测结果

```
livox_rpy = [-2.388, 55.612, -3.544]
wit_rpy   = [ 1.271,  0.570, -0.827]
绝对 pitch 差 = 55.04°（= 安装倾角，符合预期）
去均值后偏差 = roll -0.19°  pitch +0.03°（容差 2.0°）
ok = 1  → 校验通过 ✓
```

**这证明两路 IMU 确实在测同一条船的运动**，且 livox 的 55.6° 安装角被正确识别。

### 顺带修掉的一个隐蔽 bug（很重要）

首次实现后 `/wave/imu_check` 与 `/wave/params_udp` **双双无输出**，节点看似正常。
根因：

```
1693 行  self._start_pipeline_workers()   ← stage_c 线程在这里启动
1734 行  self.imu_check_enable = ...       ← IMU 属性在这里才定义
```

stage_c 线程首轮就调用 `_publish_imu_check()` → `AttributeError: imu_check_enable`
→ **线程静默死亡** → `_try_send_udp_from_snapshot` 也不再被调用。

修复：
1. 把 `_start_pipeline_workers()` 移到 `__init__` **最末尾**（所有状态/订阅器就绪后）；
2. `_publish_imu_check` 改用 `getattr(self, "imu_check_enable", False)` 防御；
3. 把两处 `except Exception: pass` 改为 `logerr_throttle`——**静默吞异常正是这次难排查的元凶**。

---

## 五、验证汇总

| 项 | 结果 |
|---|---|
| `py_compile` | 全部通过 |
| `ET.parse` launch XML | 通过 |
| `bash -n start_wave_livox.sh` | 通过 |
| 全量回归 | **`files=33 tests=279 failed=0`** |
| 新增测试 | `test_caliber_fusion.py`（12 例，含方向语义 6 例） |
| RViz 随自启 | ✓ 进程存在，无 `rviz_enable:=false` |
| UDP Hs 融合 | ✓ 0.1582（5 口径中位）→ 输出 0.1596~0.1620 |
| UDP dir 融合 | ✓ 000 → **20.7°**，随数据变化 |
| `/wave/imu_check` | ✓ ok=1，去均值偏差 0.19°/0.03° |
| `Traceback` | 0 |

---

## 六、遗留问题（未改，供决策）

1. **UDP 的 Tp 恒为 2.932 s**：`_tp_hs_bounds` 上界 `9.5√Hs` 把 17.35 s 的长涌判为
   与波高不自洽而过滤，导致 hold。建议改用波陡判据。
2. **`probe_dir` 离散很大**：现场观测到 −76.9° / 160.9° / 21.2° 三个截然不同的值
   （p10~p90 曾达 0.5~102°）。融合值会随之跳动。根因可能在互相关时滞的
   基线过短或相关门限过低（`zc_probe_dir_min_corr=0.15`）。
3. **`grad_dir` 与 `probe_dir` 常差 90° 以上**：R6.17 已记录梯度法在 40 m×3 m
   细长视场下易被静态面污染（常被钉在 ~0°/180°）。
