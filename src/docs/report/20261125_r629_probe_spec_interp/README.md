# R6.29 集合谱 Tp 抛物线插值 + pg/zc 合并为一次计算

日期：2026-11-25
改动：
- `src/chapter10_tutorials/src/wave_reconstruction_method_probe_grid.py`
- `src/chapter10_tutorials/src/wave_reconstruction_method_zc.py`
- `src/chapter10_tutorials/src/wave_reconstruction.py`
- 新增 `tools/test_probe_spec_interp.py`、`tools/exp_probe_spec_interp.py`、
  `tools/verify_pg_zc_same.py`

---

## 一、为什么改（承接上一轮的三方对比）

上一轮确认：`pg_tp_spec_s`（集合谱 Tp）与 `zc_tp_spec_s`（UDP 用的 `snap.tp_spec`）
**调用同一个 `_probe_spectrum()`、同一份 `probe_series`、参数完全相同**，
只是调用时刻不同（zc 1 Hz / pg 20 s 节流）。由此产生两个问题：

1. **纯重复计算**：集合谱要对 100+ 探针 × 600 段做 FFT 再平均，每 20 s 白算一遍。
2. **网格抖动伪差**：两次调用的 `span` 不同 ⇒ `seg_eff = min(295, span−2dt)` 变
   ⇒ `n_seg` 变 ⇒ 频率网格变 ⇒ argmax 挪格。实测 95% 完全相等、5% 差异、
   最大差 16.7 s —— 这是伪差，不是两个独立口径。

同时发现 **Tp 有严重量化台阶**：`tp = 1/f[argmax]` 无插值，
`df = fs/n_seg = 2/590 = 0.00339 Hz`，在 Tp=16~20 s 处台阶 **0.82~1.23 s（5~6%）**。

---

## 二、改动 1：峰位抛物线插值

### 实现（`_probe_spectrum` 取峰段）

```python
ipk = int(band[int(np.argmax(S[band]))])
f_pk = float(freqs[ipk])
_inside = (ipk > int(band[0]) and ipk < int(band[-1])
           and 0 < ipk < S.size - 1)
if _inside and float(S[ipk]) > 0.0:
    y0, y1, y2 = float(S[ipk-1]), float(S[ipk]), float(S[ipk+1])
    den = y0 - 2.0*y1 + y2
    if abs(den) > 1e-30:
        dd = float(np.clip(0.5*(y0-y2)/den, -0.5, 0.5))   # 限幅 ±0.5 bin
        f_pk = float(freqs[ipk] + dd * df)
tp = 1.0 / max(f_pk, 1e-9)
```

判据与 LSE 的 `_parab_tp` 一致：
- **只在峰位于带内**（两侧都有邻点）时插值；
- 贴边时保持网格值（集合谱无 `tp_edge` 门控，贴边值由下游波陡判据兜底）；
- `dd` 限幅 ±0.5 bin，防止三点非凸时插出带外。

### 新增诊断字段

```python
diag.update({
    "tp_grid_s":   1/freqs[ipk],     # 网格值（对照）
    "tp_interp_s": tp,               # 插值后
    "tp_ipk":      ipk,
    "tp_at_edge":  not _inside,
})
```

### 实测效果（合成 40 探针 × 300 s，真值扫描）

| 真值 Tp | 输出 Tp | 相对误差 | 是否在网格上 |
|---|---|---|---|
| 10.30 | 10.406 | +1.03% | 否（已插值） |
| 12.40 | 12.512 | +0.90% | 否 |
| 14.60 | 14.806 | +1.41% | 否 |
| 16.30 | 16.524 | +1.37% | 否 |
| 18.50 | 18.781 | +1.52% | 否 |
| 19.40 | 19.667 | +1.37% | **是**（argmax 落带边，设计不插值） |

**平均相对误差 1.27%，最大 1.52%**（此前台阶 5~6%）。

### 现场实测（重启后 CSV）

```
落在 1/(k·df) 网格上：3.1%   （插值前 100%）
唯一值个数：294              （插值前同时段约 15 个）
```

⇒ 上一轮报告的「Tp 只有 ~1100 个不同取值」现象已解决。

---

## 三、改动 2：pg 复用 zc 的集合谱（只算一次）

### 方案选择

| 方案 | 问题 |
|---|---|
| zc 复用 pg | pg 20 s 节流 ⇒ zc 会拿到 20 s 旧值 |
| **pg 复用 zc（采用）** | zc 1 Hz 更新 ⇒ pg 读到 ≤1 s 新鲜值 ✓ |
| 删一列 | 会破坏 `tools/` 下多个分析脚本的 CSV 引用 |

### 实现

**zc 侧写入缓存**（`wave_reconstruction_method_zc.py`）：

```python
if _ens is not None:
    _hm0_ens, _tp_ens, _n_ens = float(_ens[0]), float(_ens[1]), int(_ens[2])
    if isinstance(zc_series, dict):
        import time as _time_mod
        zc_series["ensemble_spec"] = {
            # wall clock：pg 侧同进程比较，不依赖探针时间戳（后者可能是 None）
            "t": float(_time_mod.time()),
            "hm0": float(_hm0_ens), "tp": float(_tp_ens),
            "n_probes": int(_n_ens),
            "freqs": _ens[3] if len(_ens) > 3 else None,
            "S":     _ens[4] if len(_ens) > 4 else None,
        }
```

**pg 侧优先读缓存**（`wave_reconstruction.py::_update_probe_grid`）：

```python
result = None
_ens_cache = self.zc_series.get("ensemble_spec") if isinstance(self.zc_series, dict) else None
_ens_fresh = float(rospy.get_param("~probe_grid_ens_cache_fresh_sec", 10.0))
if isinstance(_ens_cache, dict):
    _age = time.time() - float(_ens_cache.get("t", 0.0))
    if (0.0 <= _age <= _ens_fresh and freqs/S 都够大):
        result = (hm0, tp, n_probes, freqs, S)
        spec_diag = {"level_mode": "reuse_zc_ensemble", "cache_age_sec": _age}
if result is None:      # 缓存未就绪/过期 ⇒ 回退自己算
    result = _probe_spectrum(...)
```

缓存新鲜度上限 `probe_grid_ens_cache_fresh_sec=10 s`（可调）。
pg 20 s 节流 + zc 1 Hz ⇒ 正常情况下 `age` 约 0.1 s。

### 实测效果（重启后 session `2026-11-25_235404`）

日志：
```
[probe_grid] 复用 zc 集合谱缓存 (age=0.1s tp=9.84s) 跳过重算
[probe_grid] 复用 zc 集合谱缓存 (age=0.1s tp=19.04s) 跳过重算
[probe_grid] 复用 zc 集合谱缓存 (age=0.1s tp=15.05s) 跳过重算
[PROBESPEC] level=reuse_zc_ensemble hm0=0.136 ...
```

一致性（**在 pg 的更新点上比较**，避免 pg 20 s hold 造成的伪差）：

```
pg 更新点: 244 个
  完全相同      : 241 / 244  (98.8%)
  预热期 (0~240 s) n=219  相同率= 98.6%  |差|中位=0.000 最大=0.004
  复用期 (>240 s)  n=25   相同率=100.0%  |差|中位=0.000 最大=0.000
```

- **复用期 100% 完全相同** —— 合并成功；
- 预热期 98.6%（最大差 0.004 s）—— 此时 zc 集合谱还没预热（需 span ≥ 206 s），
  pg 走自己的回退路径，差异是两次独立计算的数值微差，可接受。

⚠ 注意：**必须按 pg 的更新点比较**。若逐行比较，pg 的 20 s hold 会让
「完全相同比例」虚低到 95.5%、最大差虚高到 16.8 s（那是 hold 而非算法差异）。

---

## 四、「两者保留一个」的处理

**计算层面已合并**（只有 zc 算一次，pg 读缓存）。
**CSV 仍保留两列**（`zc_tp_spec_s` / `pg_tp_spec_s`），原因：

- 二者在复用期**值完全相同**，保留两列不会产生矛盾数据；
- 删列会改变 CSV schema，破坏 `tools/compare_tp_three.py`、
  `compare_tp_periods.py`、`per_session_tp.py` 等已有分析脚本；
- 外部系统（Foxglove 面板）可能引用其中一路。

如需真正删除其中一列，请告知——我会同步更新所有分析脚本。

---

## 五、验证

```
files=34  tests=295  failed=0
```

新增 `tools/test_probe_spec_interp.py` 6 例：

| 测试 | 锁定内容 |
|---|---|
| `test_tp_not_on_grid` | ★Tp 多数不再落在 1/(k·df) 网格上 |
| `test_accuracy_improved` | 相对误差 < 5% |
| `test_diag_reports_interp_vs_grid` | 诊断字段齐全 |
| `test_edge_peak_keeps_grid_value` | 贴边时不插值、不崩 |
| `test_reuse_code_present` | pg 侧存在缓存读取 + 回退分支 |
| `test_zc_writes_cache` | zc 侧写入完整缓存字段 |

其他验证：
- `py_compile` 全部通过
- `bash -n start_wave_livox.sh` 通过
- `ET.parse` launch XML 通过
- 硬件重启：`stage-c 异常 = 0`、`Traceback = 0`

---

## 六、附带结论

1. **Tp 的「唯一值少」不等于「卡死」**。本轮证明前者可能是**网格量化**：
   100% 落在 `1/(k·df)` 上。判据应是「是否落在网格上」而非「唯一值个数」。
2. **用 wall clock 而非探针时间戳做缓存新鲜度**。`probe_arrays` 的元素可能是
   `None`，取 `_probe_arrays[0][0][-1]` 会 `TypeError`。同进程内 wall clock 足够。
3. **比较两列一致性时必须对齐更新点**。节流话题在 CSV 里是 hold 的，
   逐行比较会严重高估差异。
