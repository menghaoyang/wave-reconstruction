# R6.27 Tp 单一来源 / 波陡判据 / probe 降权

日期：2026-11-25

---

## 一、删除 `snap.fft_period_s` 与 `snap.tp_sig_s`（UDP 决策链）

### 删除理由

| 字段 | 算法 | 为什么删 |
|---|---|---|
| `snap.fft_period_s` | 空间 2D-FFT 谱峰 | 受 `analyze_grid_enable` 控制，该参数默认 **False**（现行方案走探针/LSE，不用 FFT 网格）⇒ **恒 NaN**，永远不可能提供值，纯死代码 |
| `snap.tp_sig_s` | 对 **SIG Hs 时间序列**做 rFFT | 测的是**波高包络的起伏周期**（群波节拍），不是波面周期。群周期通常比谱峰周期长 1.2~2 倍，混进 Tp 会让输出系统性偏长 |

### 现在的 UDP Tp

```python
tp_spec = snap.tp_spec      # 探针谱集合谱峰（Hann+rFFT，跨探针×跨段平均）
_tp_lo, _tp_hi = self._tp_hs_bounds(hs_udp)
if np.isfinite(tp_spec) and not (_tp_lo <= tp_spec <= _tp_hi):
    tp_spec = float("nan")
tp_send = float(self.last_udp_tp_s)   # 默认 hold
if np.isfinite(tp_spec):
    tp_send = float(tp_spec)
```

字段定义仍保留在 `WaveSnapshot` 与 metrics CSV 里**仅供诊断**，但不再参与 UDP。

---

## 二、`tp_spec` 与十口径两个 Tp 的精度对比（实测）

用全部 129 个历史会话的 CSV（**123 万样本**）分析。三个 Tp 的关系：

- CSV `zc_tp_spec_s` = `/wave/params_zc[1]` = **`t_p_spec_fused`** = **就是 UDP 用的 `snap.tp_spec`**（同一变量）
- CSV `pg_tp_spec_s` = `/wave/probe_grid_params[1]` = 集合谱峰

### 覆盖率

| | 有效样本 | 占比 |
|---|---|---|
| `zc_tp_spec_s`（= UDP 用的 tp_spec） | 1 225 521 | **99.4%** |
| `pg_tp_spec_s` | 645 787 | 52.4% |
| 两者都有效 | 645 787 | — |
| 仅 pg 有效 | **0** | — |

⇒ `pg` 的覆盖集是 `zc` 的**真子集**。

### 一致性

两者都有效时：
- **95.0%** 完全相等（差 < 1e-9）——因为集合谱可用时 `t_p_spec_fused` 被 `_tp_ens` 覆盖
- 4.9% 有差异，`|差|` 中位 0.96 s、最大 16.7 s
- Pearson r = 0.983

### ★ 差异样本的特征（关键结论）

| | 有差异样本 (n=31 860) | 完全相等样本 (n=613 602) |
|---|---|---|
| `valid_probes` 中位 | **16** | **122** |
| `pg_n_probes_used` 中位 | **4** | **114** |
| `n_waves` 中位 | **5** | **27** |
| Hs 中位 | 4.06 m | 0.39 m |

⇒ **只有探针严重不足（<20）时两者才分歧**。

### 谁更可信？用 Tp/Tm 自洽性判定

物理上谱峰周期应大于平均周期（Tp > Tm01）。在分歧样本上：

| 口径 | Tp/Tm 中位 | Tp/Tm < 1 的比例 |
|---|---|---|
| `zc`（= tp_spec） | **1.226** ✓ | 36.9% |
| `pg` | **0.867** ✗ | **56.7%** |

⇒ 探针不足时 **`pg_tp_spec_s` 的 Tp 偏短到物理矛盾**（过半数 Tp<Tm），
而 `zc`（= UDP 用的 `tp_spec`）保持自洽。

### 结论

**UDP 用 `snap.tp_spec` 已是最优选择**：
- 覆盖 99.4%（vs pg 的 52.4%）
- 探针充足时与 pg 完全一致
- 探针不足时用逐探针融合降级，比 pg 的稀疏集合谱更可信
- 它**内部已含降级逻辑**（集合谱可用 → 用 `_tp_ens`；否则 → `t_p_spec_multi`），
  所以删掉外部两个候选不会损失任何信息

分析脚本：`tools/analyze_tp_calibers*.py`

---

## 三、波陡判据（替代 9.5√Hs）

### 旧判据的问题

```python
tp_hi = min(9.5 * sqrt(Hs), 20.0)
```

Hs=0.16 m ⇒ 上界仅 **3.80 s**，而实测探针谱给出 **17.35 s** 的长涌被误判为
「与波高不自洽」过滤掉 ⇒ UDP 的 Tp 只能 hold 旧值（**恒 2.932 s 不动**）。

根因：**Hs 与 Tp 本就是弱耦合**。涌浪可以有很小的 H 和很长的 T
（实测 Hs=0.16 / T=17 s ⇒ L=451 m ⇒ 波陡仅 **1/2828**）。用 √Hs 比例做上界，
等于强行假设「小波高必是短周期」，与涌浪物理矛盾。

### 新判据（深水色散）

从 `L = gT²/2π`、`S = H/L = 2πH/(gT²)` 出发：

$$T = \sqrt{\frac{2\pi H}{g\,S}}$$

- **下界**（近破碎，`H=Hs`、`S ≤ 1/7`）：$T \ge 2.12\sqrt{H_s}$
- **上界**（极平缓涌浪，`S ≥ 1/3000`）：$T \le 43.8\sqrt{H_s}$
- 再与绝对限制 `[2.5, 25]` 求交

`steep_min=1/3000` 的依据：现场实测涌浪波陡低至 1/2828，取 1/3000 可容纳
而仍排除荒谬组合（Hs=0.16 / T=40 s ⇒ S=1/15600，物理不存在）。

### 新旧对照

| Hs | 旧区间 | 新区间 |
|---|---|---|
| 0.16 m | [2.50, **3.80**] | [2.50, **17.54**] |
| 0.20 m | [2.50, 4.25] | [2.50, 19.61] |
| 0.50 m | [2.50, 6.72] | [2.50, 25.00] |
| 2.00 m | [3.39, 13.44] | [2.99, 25.00] |
| 4.00 m | [4.80, 19.00] | [4.24, 25.00] |

**Hs=0.16 的上界从 3.80 → 17.54 s，刚好容纳实测的 17.35 s 长涌。**

### 实测效果

```
改前: $WAVE,2.932,0.155,025   ← Tp 恒 2.932（hold）
改后: $WAVE,4.155,0.091,356   ← Tp 4.155 = 探针谱实测值
```

---

## 四、`probe_dir` 降权 + 一个真实 bug 的修复

### 问题

现场实测 `probe_dir` **离散极大**：−76.9° / 160.9° / 21.2°（p10~p90 曾达 0.5~102°）。
根因是 1 m 级基线下互相关峰很浅（corr 0.15~0.36）⇒ 时滞 τ 估计方差大 ⇒ 角度方差大。

**继续下调 `zc_probe_dir_min_corr` 只会让更多噪声通过、离散更大**，所以正确做法是
降低它在融合中的**置信度**，而不是放宽门限。

### 实现：一致性检查 + 加权

```
第 1 步  cand_mod = median(lse%180, grad%180)        ← 多数派（离散小、可靠）
第 2 步  probe 一致性：mod180 域距离(probe, cand_mod) ≤ 20° ?
           是 → probe 可信，采用它的 360° 分支，数值权重 0.3
           否 → probe 视为噪声跳变，**完全排除**（不参与分支也不参与数值）
第 3 步  参考分支 ref = probe(可信) / last_udp_dir(有限) / cand_mod
第 4 步  展开 lse/grad 到 ref 分支，加权圆形中位
```

新参数：`udp_dir_probe_weight=0.3`（数值权重）、`udp_dir_probe_agree_deg=20.0`（一致性容差）。

这样 probe 保留了它唯一的不可替代作用——**判 360° 分支**，但不再用它的噪声数值
去污染结果。

### ★ 顺带修掉一个真实的消歧 bug

原展开公式用了 mod360：

```python
v = ref + (((v - ref + 180.0) % 360.0) - 180.0)     # ✗ 边界失效
```

它在 `|v - ref| ≈ 180°` 时恒退化为 ±180（边界不收敛），导致 **360° 分支选错**。
现场实测 dir 因此报 **20.7°**，而 `probe=283.1° / grad=19.3°` 的正确分支应在 **199°** 附近。

修正为 mod180 展开：

```python
d = (v - ref) % 180.0      # mod180 域差 ∈ [0,180)
if d > 90.0:
    d -= 180.0             # → (-90, 90]
v = ref + d
```

---

## 五、另一个修好的隐蔽 bug（线程静默死亡）

改完 Tp 逻辑后，`/wave/params_udp` 与 `/wave/imu_check` **双双无输出**，节点看似正常、
日志无 Traceback。

根因：我删除了 `tp_zc` / `tp_fft` / `tp_sig` 三个局部变量，但下游平滑逻辑仍在用：

```python
tp_fresh = np.isfinite(tp_zc) or np.isfinite(tp_fft) or np.isfinite(tp_sig)   # NameError
```

而 `stage_c` 循环里这两个调用是**裸调用**：

```python
self._try_send_udp_from_snapshot()     # 抛 NameError
self._publish_imu_check()              # 永远执行不到
```

⇒ 异常直接杀死整个 stage_c 线程，两个话题同时停。**线程里的未捕获异常是静默的**
（Python 的 `threading.excepthook` 输出不一定进 roslaunch 的 node log），所以极难排查。

修复（两处）：
1. 平滑逻辑改用 `tp_fresh = np.isfinite(tp_spec)`
2. **stage_c 循环里每次迭代独立 try/except + logerr**，保证单次失败不杀线程

```python
for _fn, _nm in ((self._try_send_udp_from_snapshot, "_try_send_udp"),
                 (self._publish_imu_check, "_publish_imu_check")):
    try:
        _fn()
    except Exception as exc:
        rospy.logerr_throttle(10.0, "[wave][stage-c] %s 异常: %s\n%s",
                              _nm, exc, traceback.format_exc())
```

这条加固让故障**立即显形**（重启后 10 秒内就报出 `name 'tp_zc' is not defined`），
否则又要靠猜。这是本次最重要的工程改进。

---

## 六、验证

### 单元测试

```
files=33  tests=288  failed=0
```

`tools/test_caliber_fusion.py` 21 例，新增 9 例：

| 测试 | 锁定内容 |
|---|---|
| `test_probe_outlier_is_downweighted` | probe 与多数派矛盾时被完全排除 |
| `test_probe_consistent_is_trusted` | probe 与多数派一致时采用其 360° 分支 |
| `test_probe_reference_flips_branch` | 参考方向差 180° 时分支确实翻转 |
| `test_swell_17s_at_hs_016_is_allowed` | ★Hs=0.16/T=17.35 s 长涌必须通过 |
| `test_old_bounds_would_reject` | 对照：旧判据确实误杀 |
| `test_absurd_combo_still_rejected` | Hs=0.16/T=40 s 仍被排除 |
| `test_large_hs_lower_bound_active` | 大波高时下界由波陡决定 |
| `test_no_tp_sig_or_fft_reference_in_udp_path` | UDP 决策链不再引用那两个字段 |

### 硬件实测（重启后）

参数生效：
```
udp_dir_probe_weight   0.3
udp_caliber_fresh_sec  60.0
```

各口径与输出：
```
4sigma   0.0937      zc_Tp   4.155
SIG      0.0945      pg_Tp   4.155   （两者一致，探针充足）
ZC-Hm0   0.0961      probe   <无>    （corr 不足，未出值）
pg-Hm0   0.0970      grad    175.79
LSE-Hm0  <无>        lse     17.64
```

UDP 实际包：
```
$WAVE,4.155,0.091,356
$WAVE,4.155,0.091,356
```

- **Tp 4.155 s**（= 探针谱实测值，不再 hold 在 2.932）
- **Hs 0.091 m**（5 口径中位 0.0945，含滑动平滑）
- **dir 356°**（grad 175.79 与 lse 17.64 在 mod180 下接近，展开后取 grad 分支）

IMU 校验：
```
livox_rpy = [-1.96, 55.57, -13.49]
wit_rpy   = [ 1.29,  0.56,  -3.50]
d_roll = 0.107°  d_pitch = -0.134°   ok=1
```

`stage-c 异常数 = 0`，`/wave/params_udp` 出数率 **0.997 Hz**。

---

## 七、遗留

1. `probe_dir` 本次无值（corr 未达 0.15 门限）。若要它参与，需提高探针基线
   （当前约 1 m）或延长 `zc_probe_dir_min_span_sec`，而不是继续降门限。
2. `lse` 与 `grad` 的 mod180 值（17.6° vs 175.8°）在 mod180 域内相差很大
   （158°），说明这两个口径本身对该海况分歧明显；此时靠 `last_udp_dir_deg`
   作参考存在"锁定旧分支"的风险，可考虑在长期分歧时告警。
