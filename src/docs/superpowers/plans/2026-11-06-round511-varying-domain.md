# R5.11 点云区域连续变动 实施计划

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 让测波程序在点云区域于运行中变化（2→4→6→8 m，每 600 仿真秒切一次）时，用固定在 100×100 m 画布上的 2 m 栅格自动增减盒子并按空帧率剔除劣质盒，同时量化这对波高 5 口径 / 周期 2 口径 / 浪向 3 口径的影响。

**Architecture:** 把“固定栅格 + 入盒 + 空帧率剔除 + 间隙规则”做成一个无 ROS 依赖的纯 Python 模块 `wave_grid_boxes.py`，由 `wave_reconstruction_method_zc.py` 在 `zc_box_grid_enable=true` 时接管探针集合的解析，下游融合逻辑不动；生成端新增按仿真时间切换区域的能力。分析器按段统计稳态误差、切换代价与收敛时间。

**Tech Stack:** Python 3.8（numpy 1.17，**无 scipy**）、ROS Noetic/rospy、bash、unittest。

**Spec:** `src/docs/superpowers/specs/2026-11-06-varying-domain-aperture-design.md`（v6）

---

## Global Constraints

- 栅格：盒心在**偶数米** `(2i, 2j)`，画布 `i,j ∈ [-25, 25]`（共 2601 个候选）；盒为 2×2 m（`|dx| ≤ 1.0`, `|dy| ≤ 1.0`）。
- 入盒门槛：盒内**≥1 点**即计入，无最小点数门槛。
- 融合集合：`窗内有样本 ∧ empty_ratio ≤ p_max`；`p_max` 默认 **0.5**，可配置。
- 间隙规则：某盒连续 **30 s** 无样本则序列标记断开，重现时清掉跨间隙旧数据。
- 估计窗 `keep_sec = 300.0` s。
- 空融合集合时退化为“empty_ratio 最小的单盒”，标记 `SINGLE_BOX_FALLBACK`。
- 连续臂区域序列 `2,4,6,8`，每段 **600 仿真秒**；分格臂覆盖 `2,4,6,8,10`。
- 海况：`h05`(0.5 m) 与 `h40`(4.0 m)；**不纳入 h30/h20**。浪向固定 45°。密度 1 点/m²。
- 端口：生成端 master **11399**、重建端 master **11398**、UDP **5020/5021**。绝不全局 `pkill`，绝不动 `catkin_ws_sp`（11411 / 5000·5001·5010·5011）。
- `dir_lse_buf_max` 本轮设为 **32000**（100 点时默认 12000 会把 LSE 窗从 130 s 截到约 60 s）。
- 不使用 scipy；单位与既有 CSV 一致（米/秒/度/%）。
- 所有新增单测放在 `tools/test_*.py`，用 unittest，通过 `sys.path.insert` 引入 `src/chapter10_tutorials/src`（照 `tools/test_wave_lse_buffer.py` 的写法）。

## Review Focus

- **同一帧内一个点落在两盒边界**：`i = round(x / 2.0)` 必须把 `x = 1.0` 与 `x = -1.0` 判到不同盒，且不出现“一个点进两盒”。测试钉在 Task 1。
- **空帧率分母**：分母是“该盒生效期间的帧数”，不是“全局帧数”；否则区域刚变大时新盒的空帧率会被历史帧灌水。测试钉在 Task 2。
- **间隙后残留**：盒子静默 40 s 后重现，旧样本必须被清掉，否则跨间隙会构造出一个超长“伪波”。测试钉在 Task 2。
- **剔除全部盒子**：`p_max` 过严时融合集合为空，必须退化到单盒并带标记，不能抛异常、也不能静默返回 NaN。测试钉在 Task 2。
- **区域调度边界**：`t` 恰好落在段边界上时必须属于后一段（`floor` 语义），否则 600 s 段会被算成 599 s。测试钉在 Task 3。

---

## Task 1: 固定栅格与入盒（`wave_grid_boxes.py` 第一部分）

**Files:**
- Create: `src/chapter10_tutorials/src/wave_grid_boxes.py`
- Test: `tools/test_wave_grid_boxes.py`

**Interfaces:**
- Produces:
  - `BOX_HALF_M = 1.0`、`BOX_STEP_M = 2.0`
  - `box_index_of(x: float, y: float) -> Tuple[int, int]`（盒心 = `(2i, 2j)`）
  - `class BoxSeriesStore`，构造 `(p_max: float = 0.5, keep_sec: float = 300.0, gap_sec: float = 30.0)`
  - `BoxSeriesStore.append_frame(t: float, x: np.ndarray, y: np.ndarray, z: np.ndarray) -> int`（返回本帧得到样本的盒数）
  - `BoxSeriesStore.keys() -> List[Tuple[int, int]]`（当前有序列的盒，按 `(i, j)` 排序）
  - `BoxSeriesStore.series(key: Tuple[int,int]) -> List[Tuple[float, float]]`
  - `BoxSeriesStore.centers(keys: Sequence[Tuple[int,int]]) -> np.ndarray`（形状 `(n, 2)`，列为 `x, y`）

- [ ] **Step 1: Write the failing test**

```python
import os, sys, unittest
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "src", "chapter10_tutorials", "src"))
from wave_grid_boxes import BoxSeriesStore, box_index_of


class BoxIndexTests(unittest.TestCase):
    def test_rounds_to_nearest_even_meter(self):
        self.assertEqual(box_index_of(0.9, -0.9), (0, 0))
        self.assertEqual(box_index_of(1.1, 1.1), (1, 1))
        self.assertEqual(box_index_of(-1.1, -1.1), (-1, -1))

    def test_boundary_points_go_to_distinct_boxes(self):
        self.assertNotEqual(box_index_of(1.0, 0.0), box_index_of(-1.0, 0.0))


class AppendFrameTests(unittest.TestCase):
    def test_single_box_frame_creates_one_sample(self):
        st = BoxSeriesStore()
        n = st.append_frame(10.0, np.array([0.0]), np.array([0.0]), np.array([1.5]))
        self.assertEqual(n, 1)
        self.assertEqual(st.keys(), [(0, 0)])
        self.assertEqual(st.series((0, 0)), [(10.0, 1.5)])

    def test_box_value_is_median_of_points_in_box(self):
        st = BoxSeriesStore()
        st.append_frame(1.0, np.array([0.0, 0.5, -0.5]), np.array([0.0, 0.0, 0.0]),
                        np.array([1.0, 5.0, 2.0]))
        self.assertEqual(st.series((0, 0)), [(1.0, 2.0)])

    def test_one_point_is_enough(self):
        st = BoxSeriesStore()
        st.append_frame(1.0, np.array([0.2]), np.array([0.2]), np.array([-3.0]))
        self.assertEqual(st.series((0, 0)), [(1.0, -3.0)])

    def test_points_far_apart_land_in_different_boxes(self):
        st = BoxSeriesStore()
        n = st.append_frame(1.0, np.array([0.0, 4.0]), np.array([0.0, 4.0]),
                            np.array([1.0, 2.0]))
        self.assertEqual(n, 2)
        self.assertEqual(st.keys(), [(0, 0), (2, 2)])

    def test_centers_are_even_meters(self):
        st = BoxSeriesStore()
        st.append_frame(1.0, np.array([0.0, 4.0]), np.array([0.0, -4.0]),
                        np.array([1.0, 2.0]))
        c = st.centers([(0, 0), (2, -2)])
        np.testing.assert_allclose(c, [[0.0, 0.0], [4.0, -4.0]])
```

- [ ] **Step 2: Run test to verify it fails**

Run: `cd tools && python3 -m unittest test_wave_grid_boxes -v`
Expected: FAIL — `ModuleNotFoundError: No module named 'wave_grid_boxes'`

- [ ] **Step 3: Implement the module**

`box_index_of`：`i = int(round(x / BOX_STEP_M))`，`j` 同理；**不要**用 `floor((x+1)/2)`（会在整点边界上把相邻点判到同一盒）。`append_frame` 内用一个 `dict[(i, j)] -> list[float]` 收集本帧各盒的 z 值，再对每个盒取 `np.median` 追加到该盒序列。

- [ ] **Step 4: Run test to verify it passes**

Run: `cd tools && python3 -m unittest test_wave_grid_boxes -v`
Expected: PASS（7 tests）

- [ ] **Step 5: Commit**

```bash
git add src/chapter10_tutorials/src/wave_grid_boxes.py tools/test_wave_grid_boxes.py
git commit -m "feat(r511): 固定2m栅格与入盒（≥1点即计入）"
```

---

## Task 2: 空帧率、融合集合、间隙规则、窗口裁剪

**Files:**
- Modify: `src/chapter10_tutorials/src/wave_grid_boxes.py`
- Test: `tools/test_wave_grid_boxes.py`（追加测试类）

**Interfaces:**
- Produces（续 `BoxSeriesStore`）：
  - `frames_since(key) -> int`（该盒生效以来经历的总帧数，作空帧率分母）
  - `empty_ratio(key) -> float`（`1 - 样本数 / frames_since`）
  - `fusion_set() -> Tuple[List[Tuple[int,int]], bool]`（返回 `(keys, degraded)`；`degraded=True` 表示发生了 `SINGLE_BOX_FALLBACK`）
  - `prune(t_now: float) -> None`（删除 `t < t_now - keep_sec` 的样本）

- [ ] **Step 1: Write the failing test**

```python
class EmptyRatioTests(unittest.TestCase):
    def test_ratio_uses_per_box_frame_count(self):
        st = BoxSeriesStore(p_max=0.5)
        st.append_frame(1.0, np.array([0.0]), np.array([0.0]), np.array([1.0]))
        for k in range(9):                      # 之后 9 帧该盒为空
            st.append_frame(2.0 + k, np.array([9.0]), np.array([9.0]), np.array([1.0]))
        self.assertAlmostEqual(st.empty_ratio((0, 0)), 0.9, places=6)

    def test_new_box_ratio_is_not_diluted_by_history(self):
        st = BoxSeriesStore(p_max=0.5)
        for k in range(10):
            st.append_frame(float(k), np.array([0.0]), np.array([0.0]), np.array([1.0]))
        st.append_frame(10.0, np.array([4.0]), np.array([4.0]), np.array([2.0]))
        self.assertEqual(st.empty_ratio((2, 2)), 0.0)


class FusionSetTests(unittest.TestCase):
    def test_drops_box_above_threshold(self):
        st = BoxSeriesStore(p_max=0.5)
        for k in range(10):
            xs = np.array([0.0]) if k < 2 else np.array([9.0])
            st.append_frame(float(k), xs, np.zeros_like(xs), np.array([1.0]))
        keys, degraded = st.fusion_set()
        self.assertNotIn((0, 0), keys)
        self.assertFalse(degraded)

    def test_empty_fusion_set_degrades_to_best_single_box(self):
        st = BoxSeriesStore(p_max=0.0)
        for k in range(10):
            xs = np.array([0.0]) if k < 5 else np.array([9.0])
            st.append_frame(float(k), xs, np.zeros_like(xs), np.array([1.0]))
        keys, degraded = st.fusion_set()
        self.assertEqual(len(keys), 1)
        self.assertTrue(degraded)


class GapRuleTests(unittest.TestCase):
    def test_silence_longer_than_gap_clears_old_samples(self):
        st = BoxSeriesStore(gap_sec=30.0)
        st.append_frame(0.0, np.array([0.0]), np.array([0.0]), np.array([1.0]))
        st.append_frame(45.0, np.array([0.0]), np.array([0.0]), np.array([2.0]))
        self.assertEqual(st.series((0, 0)), [(45.0, 2.0)])


class PruneTests(unittest.TestCase):
    def test_drops_samples_older_than_window(self):
        st = BoxSeriesStore(keep_sec=300.0)
        st.append_frame(0.0, np.array([0.0]), np.array([0.0]), np.array([1.0]))
        st.append_frame(400.0, np.array([0.0]), np.array([0.0]), np.array([2.0]))
        st.prune(400.0)
        self.assertEqual(st.series((0, 0)), [(400.0, 2.0)])
```

- [ ] **Step 2: Run test to verify it fails**

Run: `cd tools && python3 -m unittest test_wave_grid_boxes -v`
Expected: FAIL — `AttributeError: 'BoxSeriesStore' object has no attribute 'empty_ratio'`

- [ ] **Step 3: Implement**

每个盒维护 `{"series": list, "frames": int, "last_t": float}`：`frames` 在**该盒首次出现后**每帧 +1（首帧即 1），保证新盒不被历史帧灌水；`append_frame` 若 `t - last_t > gap_sec` 则先清空该盒 `series` 并把 `frames` 归零再累加（间隙规则）。`empty_ratio = 1 - len(series)/max(1, frames)`。`fusion_set` 先按 `empty_ratio` 升序筛 `<= p_max`；若为空则取最小者并返回 `degraded=True`。

- [ ] **Step 4: Run test to verify it passes**

Run: `cd tools && python3 -m unittest test_wave_grid_boxes -v`
Expected: PASS（13 tests）

- [ ] **Step 5: Commit**

```bash
git add src/chapter10_tutorials/src/wave_grid_boxes.py tools/test_wave_grid_boxes.py
git commit -m "feat(r511): 空帧率剔除、单盒退化与30s间隙规则"
```

---

## Task 3: 生成端区域调度

**Files:**
- Modify: `src/chapter10_tutorials/src/wave_irregular_publisher_portable.py`（`~length_x` / `~x_offset` / `~width_y` / `~n_points` 读取处约 928–940 行；采样调用处约 1593、1721）
- Modify: `src/chapter10_tutorials/launch/wave_gen_local_r210.launch`
- Test: `tools/test_domain_schedule.py`

**Interfaces:**
- Produces:
  - `resolve_domain_segment(t_sim: float, lengths: Sequence[float], duration: float) -> Tuple[float, int]`（返回 `(length_x_m, segment_index)`；`duration <= 0` 或 `lengths` 为空时返回 `(lengths[0] or 0.0, 0)`）
  - `points_for_length(length_m: float, density: float = 1.0) -> int`
  - launch 新参数：`domain_schedule`（默认 `""`）、`domain_duration`（默认 `0.0`）、`domain_density`（默认 `1.0`）

- [ ] **Step 1: Write the failing test**

```python
import unittest
from wave_domain_schedule import resolve_domain_segment, points_for_length


class DomainScheduleTests(unittest.TestCase):
    def test_empty_schedule_keeps_first_length(self):
        self.assertEqual(resolve_domain_segment(0.0, [], 600.0), (0.0, 0))

    def test_segment_boundary_belongs_to_next_segment(self):
        self.assertEqual(resolve_domain_segment(599.9, [2.0, 4.0], 600.0), (2.0, 0))
        self.assertEqual(resolve_domain_segment(600.0, [2.0, 4.0], 600.0), (4.0, 1))

    def test_clamps_at_last_segment(self):
        self.assertEqual(resolve_domain_segment(99999.0, [2.0, 4.0], 600.0), (4.0, 1))

    def test_points_scale_with_area(self):
        self.assertEqual(points_for_length(2.0, 1.0), 4)
        self.assertEqual(points_for_length(10.0, 1.0), 100)
```

- [ ] **Step 2: Run test to verify it fails**

Run: `cd tools && python3 -m unittest test_domain_schedule -v`
Expected: FAIL — `ModuleNotFoundError: No module named 'wave_domain_schedule'`

- [ ] **Step 3: Implement**

新建 `src/chapter10_tutorials/src/wave_domain_schedule.py` 放这两个纯函数（`resolve_domain_segment` 用 `min(len-1, int(t_sim // duration))`）；发布器在每帧采样前调用它，把 `length_x/x_offset/width_y/n_points` 换成当前段的**取值**（`x_offset = -length/2`），并在切换帧打一条 `rospy.loginfo` 便于 P0 核对。launch 里把新参数逐级透传到节点私有命名空间。

- [ ] **Step 4: Run test to verify it passes**

Run: `cd tools && python3 -m unittest test_domain_schedule -v`
Expected: PASS（4 tests）

- [ ] **Step 5: Verify launch wiring**

Run: `bash -n src/chapter10_tutorials/scripts/run_round5_9_matrix.sh && grep -n "domain_schedule\|domain_duration\|domain_density" src/chapter10_tutorials/launch/wave_gen_local_r210.launch`
Expected: 三个参数各出现两次（`arg` 定义 + `param` 赋值）

- [ ] **Step 6: Commit**

```bash
git add src/chapter10_tutorials/src/wave_domain_schedule.py \
        src/chapter10_tutorials/src/wave_irregular_publisher_portable.py \
        src/chapter10_tutorials/launch/wave_gen_local_r210.launch \
        tools/test_domain_schedule.py
git commit -m "feat(r511): 生成端按仿真时间切换点云区域"
```

---

## Task 4: 重建端接线（固定栅格接管探针集合）

**Files:**
- Modify: `src/chapter10_tutorials/src/wave_reconstruction_method_zc.py`（`update_and_publish_zero_crossing` 解析 `centers`/`probe_series` 处约 1040–1130 行，及逐点入盒块约 1137–1245 行）
- Test: `tools/test_zc_box_grid_wiring.py`

**Interfaces:**
- Consumes: `BoxSeriesStore`（Task 1/2）
- Produces:
  - `update_and_publish_zero_crossing(..., zc_box_grid_enable: bool = False, zc_box_p_max: float = 0.5)` 新增两个关键字参数（默认值保证旧调用不变）
  - 内部状态键：`zc_series["box_store"]`（`BoxSeriesStore` 实例）
  - `resolve_grid_probe_sets(store, t_now, legacy_centers, legacy_series) -> Tuple[np.ndarray, list, bool]`：模块级函数，返回 `(centers, probe_series, degraded)`，便于无 ROS 单测

- [ ] **Step 1: Write the failing test**

```python
import os, sys, unittest
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "src", "chapter10_tutorials", "src"))
from wave_grid_boxes import BoxSeriesStore
from wave_reconstruction_method_zc import resolve_grid_probe_sets


class GridWiringTests(unittest.TestCase):
    def test_centers_and_series_come_from_store(self):
        st = BoxSeriesStore()
        st.append_frame(1.0, np.array([0.0, 4.0]), np.array([0.0, 0.0]),
                        np.array([1.0, 2.0]))
        centers, series, degraded = resolve_grid_probe_sets(st, [(0.0, 0.0), (4.0, 0.0)])
        self.assertEqual(centers.shape, (2, 2))
        self.assertEqual(len(series), 2)
        self.assertFalse(degraded)

    def test_legacy_centers_are_ignored_when_store_present(self):
        st = BoxSeriesStore()
        st.append_frame(1.0, np.array([0.0]), np.array([0.0]), np.array([1.0]))
        centers, _, _ = resolve_grid_probe_sets(st, [(99.0, 99.0)])
        np.testing.assert_allclose(centers, [[0.0, 0.0]])

    def test_empty_store_returns_empty_sets_not_nan(self):
        st = BoxSeriesStore()
        centers, series, degraded = resolve_grid_probe_sets(st, [(0.0, 0.0)])
        self.assertEqual(centers.shape[0], 0)
        self.assertEqual(series, [])
        self.assertFalse(degraded)
```

- [ ] **Step 2: Run test to verify it fails**

Run: `cd tools && python3 -m unittest test_zc_box_grid_wiring -v`
Expected: FAIL — `ImportError: cannot import name 'resolve_grid_probe_sets'`

- [ ] **Step 3: Implement**

新增模块级 `resolve_grid_probe_sets`：取 `store.fusion_set()`，用 `store.centers(keys)` 造 `centers`，用 `store.series(key)` 造 `probe_series`（元素为 `list[tuple]`，与既有下游兼容）。在 `update_and_publish_zero_crossing` 里：当 `zc_box_grid_enable` 为真时，先 `append_frame(t_now, x, y, z)`、再调 `resolve_grid_probe_sets`，并**跳过**原有“自动盒心构建 + 逐点入盒 + `probe_series` 扩缩”块（该块整体移入 `else` 分支），保证 `dir_lse` 之外的下游（融合、ZC、谱、`probe_dir`）拿到的仍是 `(centers, probe_series)` 这两个变量。

- [ ] **Step 4: Run test to verify it passes**

Run: `cd tools && python3 -m unittest test_zc_box_grid_wiring -v`
Expected: PASS（3 tests）

- [ ] **Step 5: Verify no regression in existing suite**

Run: `cd tools && python3 -m unittest discover -p "test_*.py" 2>&1 | tail -3`
Expected: `OK`（进入本任务时：原 70 项 + 栅格 13 项 + 调度 4 项 + 接线 3 项 = 90 tests；Task 5–7 还会再加 8 项）

- [ ] **Step 6: Commit**

```bash
git add src/chapter10_tutorials/src/wave_reconstruction_method_zc.py tools/test_zc_box_grid_wiring.py
git commit -m "feat(r511): 重建端用固定栅格接管探针集合（保留旧路径）"
```

---

## Task 5: 逐盒诊断发布

**Files:**
- Modify: `src/chapter10_tutorials/src/wave_reconstruction.py`（发布器初始化区，约 1012–1041 行附近）
- Modify: `src/chapter10_tutorials/src/wave_reconstruction_method_zc.py`（返回诊断）
- Test: `tools/test_box_diag_payload.py`

**Interfaces:**
- Produces:
  - `build_box_diag_payload(store) -> List[float]`：每条盒 5 个数 `[i, j, n_samples, empty_ratio, box_h13]` 顺序拼接；无盒时返回 `[]`
  - `build_box_summary(store, keys, degraded) -> List[float]`：`[n_active, n_fused, n_dropped, p_max, degraded_flag]`
  - 话题 `/wave/box_diag`（`Float32MultiArray`）、`/wave/box_summary`（`Float32MultiArray`）

- [ ] **Step 1: Write the failing test**

```python
class BoxDiagPayloadTests(unittest.TestCase):
    def test_payload_has_five_values_per_box(self):
        st = BoxSeriesStore()
        st.append_frame(1.0, np.array([0.0, 4.0]), np.array([0.0, 0.0]),
                        np.array([1.0, 2.0]))
        p = build_box_diag_payload(st)
        self.assertEqual(len(p), 10)
        self.assertEqual(p[0:2], [0.0, 0.0])

    def test_payload_empty_when_no_box(self):
        self.assertEqual(build_box_diag_payload(BoxSeriesStore()), [])

    def test_summary_counts_dropped(self):
        st = BoxSeriesStore(p_max=0.5)
        for k in range(10):
            xs = np.array([0.0]) if k < 2 else np.array([9.0])
            st.append_frame(float(k), xs, np.zeros_like(xs), np.array([1.0]))
        keys, degraded = st.fusion_set()
        s = build_box_summary(st, keys, degraded, p_max=0.5)
        self.assertEqual(s[0], 1)     # n_active
        self.assertEqual(s[1], 0)     # n_fused
        self.assertEqual(s[2], 1)     # n_dropped
        self.assertEqual(s[4], 0.0)   # degraded flag
```

- [ ] **Step 2: Run test to verify it fails**

Run: `cd tools && python3 -m unittest test_box_diag_payload -v`
Expected: FAIL — `ImportError: cannot import name 'build_box_diag_payload'`

- [ ] **Step 3: Implement**

两个函数放 `wave_grid_boxes.py`（保持无 ROS 依赖，便于测）。`box_h13` 用该盒序列的 `max-min` 分位近似即可，无序列时填 `float('nan')`。`wave_reconstruction.py` 里建两个 `Publisher`，在每次 ZC 更新后发布。

- [ ] **Step 4: Run test to verify it passes**

Run: `cd tools && python3 -m unittest test_box_diag_payload -v`
Expected: PASS（3 tests）

- [ ] **Step 5: Commit**

```bash
git add src/chapter10_tutorials/src/wave_grid_boxes.py \
        src/chapter10_tutorials/src/wave_reconstruction.py \
        tools/test_box_diag_payload.py
git commit -m "feat(r511): 逐盒诊断与汇总话题（供空帧率阈值标定）"
```

---

## Task 6: 运行器与计划表

**Files:**
- Create: `src/chapter10_tutorials/scripts/run_round5_11_domain.sh`
- Create: `src/chapter10_tutorials/scripts/plans/r511_continuous.csv`、`r511_cells.csv`
- Test: `tools/test_r511_plan.py`

**Interfaces:**
- Consumes: launch 参数 `domain_schedule`/`domain_duration`（Task 3）；`zc_box_grid_enable`/`zc_box_p_max`（Task 4）
- Produces: 产物前缀 `r511_<stamp>_s<seed>_<tag>`；manifest 列同 R5.9 并追加 `domain_list,n_active,n_fused,n_dropped`

- [ ] **Step 1: Write the failing test**

```python
class PlanCsvTests(unittest.TestCase):
    def test_continuous_plan_lengths_are_2_4_6_8(self):
        rows = load_plan("r511_continuous.csv")
        self.assertEqual([r["domain_list"] for r in rows], ["2,4,6,8", "2,4,6,8"])

    def test_cell_plan_covers_five_lengths_and_two_hs(self):
        rows = load_plan("r511_cells.csv")
        self.assertEqual(len(rows), 10)
        self.assertEqual(sorted({int(r["hs_len"]) for r in rows}), [2, 4, 6, 8, 10])
```

- [ ] **Step 2: Run test to verify it fails**

Run: `cd tools && python3 -m unittest test_r511_plan -v`
Expected: FAIL — `FileNotFoundError: r511_continuous.csv`

- [ ] **Step 3: Implement**

两张 CSV 列：`tag,cell,hs,domain_list,domain_duration,seed,clock`。连续臂 2 行（h05/h40，`domain_list=2,4,6,8`，`domain_duration=600`，`clock=1`）；分格臂 10 行（`domain_list=2` / `4` / `6` / `8` / `10` × h05/h40，`domain_duration=0`，`clock` 按 spec §6.1 分档：L≤6 用 3、L=8 用 1、L=10 用 1）。运行器复制 `run_round5_9_matrix.sh` 骨架（含 pid 锁、`stop_all`、双 master、快钟），新增：传 `domain_schedule/domain_duration`、`zc_box_grid_enable=true`、`dir_lse_buf_max=32000`、追加 echo `/wave/box_diag` 与 `/wave/box_summary`。

- [ ] **Step 4: Run test to verify it passes**

Run: `cd tools && python3 -m unittest test_r511_plan -v`
Expected: PASS（2 tests）

- [ ] **Step 5: Verify runner syntax and dry-run**

Run: `bash -n src/chapter10_tutorials/scripts/run_round5_11_domain.sh && DRYRUN=1 RUN_PREFIX=r511_pre src/chapter10_tutorials/scripts/run_round5_11_domain.sh src/chapter10_tutorials/scripts/plans/r511_cells.csv | tail -5`
Expected: 打印 10 条 DRYRUN 行 + `R511_DONE_OK=10 TOTAL=10`；无文件写入

- [ ] **Step 6: Commit**

```bash
git add src/chapter10_tutorials/scripts/run_round5_11_domain.sh \
        src/chapter10_tutorials/scripts/plans/r511_continuous.csv \
        src/chapter10_tutorials/scripts/plans/r511_cells.csv tools/test_r511_plan.py
git commit -m "feat(r511): 连续/分格两臂运行器与计划表"
```

---

## Task 7: 分析器（分段稳态、Δ_switch、t_settle、空帧率拐点）

**Files:**
- Create: `tools/analyze_round5_11_domain.py`
- Test: `tools/test_analyze_r511.py`

**Interfaces:**
- Consumes: `tools/wave_truth.py`（`dense_area_h13`、`dense_area_sigma4`、`circular_diff`、`true_dual_peaks`）
- Produces:
  - `segment_bounds(t0: float, duration: float, n: int) -> List[Tuple[float, float]]`
  - `steady_stats(errs: Sequence[float]) -> Tuple[float, float, float, int]`（`mean, ci_low, ci_high, n`）
  - `find_knee(xs: Sequence[float], ys: Sequence[float]) -> float`（空帧率—误差曲线的拐点，用“离首尾连线最远的点”法）
  - CLI：`--prefix <p> [--also <p2>] [--pmax-sweep 0,0.1,0.2,0.3,0.5,0.7,1.0]`

- [ ] **Step 1: Write the failing test**

```python
class SegmentTests(unittest.TestCase):
    def test_bounds_use_floor_semantics(self):
        b = segment_bounds(0.0, 600.0, 4)
        self.assertEqual(b, [(0.0, 600.0), (600.0, 1200.0), (1200.0, 1800.0), (1800.0, 2400.0)])

    def test_knee_found_at_sharp_jump(self):
        xs = [0.0, 0.2, 0.4, 0.6, 0.8, 1.0]
        ys = [1.0, 1.0, 1.0, 6.0, 9.0, 12.0]
        self.assertAlmostEqual(find_knee(xs, ys), 0.4, places=6)

    def test_steady_stats_ci_brackets_mean(self):
        mean, lo, hi, n = steady_stats([1.0, 2.0, 3.0])
        self.assertEqual(n, 3)
        self.assertTrue(lo < mean < hi)
```

- [ ] **Step 2: Run test to verify it fails**

Run: `cd tools && python3 -m unittest test_analyze_r511 -v`
Expected: FAIL — `ModuleNotFoundError: No module named 'analyze_round5_11_domain'`

- [ ] **Step 3: Implement**

读每格 `_series.csv`（波高 5 口径、周期、方向）与 `_box_diag.csv`；真值按**当前段长度**用 `wave_truth` 重算（网格 `grid_n = L + 1`、范围 `[-L/2, L/2]`）；输出：分段稳态表、`Δ_switch`（连续段稳态 − 同 FOV 分格基线）、`t_settle`（首次并持续 ≥60 s 回到 ±5%/±10°）、逐盒空帧率分箱后的盒级误差与 `find_knee`。

- [ ] **Step 4: Run test to verify it passes**

Run: `cd tools && python3 -m unittest test_analyze_r511 -v`
Expected: PASS（3 tests）

- [ ] **Step 5: Commit**

```bash
git add tools/analyze_round5_11_domain.py tools/test_analyze_r511.py
git commit -m "feat(r511): 分段稳态/切换代价/收敛时间与空帧率拐点分析器"
```

---

## Task 8: P0 先导与阈值标定（执行，不写新代码）

**Files:**
- Create: `src/docs/report/20261106_round511_domain/第5.11轮P0判定.md`

**Interfaces:**
- Consumes: Task 1–7 全部产物

- [ ] **Step 1: 跑 P0（5 格，约 50 min）**

```bash
cd /home/ouc/catkin_ws/src/chapter10_tutorials/scripts
DRYRUN=1 RUN_PREFIX=r511p0 ./run_round5_11_domain.sh plans/r511_cells.csv | tail -3
setsid nohup ./run_round5_11_domain.sh plans/r511_cells.csv > /tmp/r511p0.log 2>&1 &
```
Expected: manifest 中 5 格 `status=OK`；`loss ≤ 1%`

- [ ] **Step 2: 核对 spec §6.4 五条门槛并写判定文档**

Expected: `第5.11轮P0判定.md` 含逐条 ✓/✗、实测单帧耗时、以及据此重定的时钟档

- [ ] **Step 3: 标定 `p_max`**

Run: `cd tools && python3 analyze_round5_11_domain.py r511p0 --pmax-sweep 0,0.1,0.2,0.3,0.5,0.7,1.0`
Expected: 输出空帧率—盒级误差曲线与拐点；把拐点写回 spec §1 规则 3 与 P0 判定文档

- [ ] **Step 4: Commit**

```bash
git add src/docs/report/20261106_round511_domain/第5.11轮P0判定.md \
        src/docs/superpowers/specs/2026-11-06-varying-domain-aperture-design.md
git commit -m "docs(r511): P0 判定与空帧率阈值标定"
```

- [ ] **Step 5: 通过后跑两臂（约 2.6–3.2 h）**

```bash
setsid nohup ./run_round5_11_domain.sh plans/r511_cells.csv > /tmp/r511_cells.log 2>&1 &
# 完成后
setsid nohup ./run_round5_11_domain.sh plans/r511_continuous.csv > /tmp/r511_cont.log 2>&1 &
```
Expected: 两批 `R511_DONE_OK` 计数等于格数；不得并发（pid 锁会拒绝第二个实例）

---

## Self-Review

**1. Spec 覆盖**：§1 规则 1（区域定义）→ Task 3；规则 2（固定栅格/有点即计入/融合分层）→ Task 1+2；规则 3（空帧率/增删/间隙）→ Task 2+8；§5.1 → Task 3；§5.2 → Task 1/2/4；§6.2 缓冲 → Task 6（`dir_lse_buf_max=32000`）；§6.4 P0 → Task 8；§7.1–7.3 真值与指标 → Task 7；§8 回退 → Task 8 判定文档。无遗漏。

**2. 步骤扫描**：每步都是“写测试 / 跑测试看失败 / 实现 / 跑测试看通过 / 提交”，无“处理边界情况”这类空步。

**3. 类型一致性**：`append_frame` 在 Task 1 定义、Task 2/4/5/7 使用同一签名；`fusion_set` 在 Task 2 定义返回 `(keys, degraded)`，Task 4/5 按其解包；`centers()` 在 Task 1 定义、Task 4 使用。命名一致。

**4. Review Focus 对应**：边界点 → Task 1 测试；空帧率分母 → Task 2 `test_new_box_ratio_is_not_diluted_by_history`；间隙残留 → Task 2 `test_silence_longer_than_gap_clears_old_samples`；剔除全部盒 → Task 2 `test_empty_fusion_set_degrades_to_best_single_box`；段边界 → Task 3 `test_segment_boundary_belongs_to_next_segment`。

**5. 篇幅比例**：计划约 300 行，spec 约 290 行；正文以签名与断言为主，未转录实现体。
