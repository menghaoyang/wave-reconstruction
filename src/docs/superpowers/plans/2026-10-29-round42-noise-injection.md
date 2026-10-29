# R4.2 噪点注入与去噪效果量化 实现计划（长峰，catkin_ws）

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 在长峰生成器注入可控噪声点（默认关），移植 R4.1 九探针机制到 catkin_ws，用逐层增量法 + 端到端精度曲线量化测量端去噪链（MAD/ROR/temporal/SOR/MCF）的剔除率/误杀率/精度代价。

**Architecture:** 生成器加纯函数噪声模块（帧内 head-K 位置约定）；测量端过滤链补 L4 逐层计数；编排脚本跑 12 格剂量×过滤矩阵（r52_ 前缀，端口 11399）；后处理脚本按 manifest 做 delta 分析。

**Tech Stack:** ROS Noetic、Python 3.8.10、numpy 1.17.4（无 scipy）、bash 编排、纯 python3 assert 测试（仓库无 pytest 基建）。

**Spec:** `src/docs/superpowers/specs/2026-10-29-round42-noise-injection-design.md`（修订版 f4114ab，含 §0 决策表 D1–D10、§4 实验矩阵、§3.3 移植清单）

## Global Constraints

- 工作空间 `/home/ouc/catkin_ws`，实例 master 端口 **11399**；pkill 一律带 `[w]` 首字符；绝不 `pkill -f rosmaster`
- 生成器噪声改动**默认全关**（`noise_enable=False`）；不改变 v1.0.0 既有行为
- 剂量 K∈{4,12,24}（36 点/帧）；噪声点固定在帧数组**头部前 K 个**（注入在背波面剔除后、旋转前）
- 每格 300 s 收敛 + 300 s 测量 + 40 s 尾时隙；数据前缀 **r52_**
- roslaunch **不支持 `arg:=""` 空赋值**（静默回退默认）——脚本对 `zc_probe_centers` 只能省略不能传空
- **UDP 端口对（双实例并行，用户硬性要求；2026-10-29 现场修订）**：长峰 R4.2 = **5020(点云)/5021(参数)**（初定 5010/5011 已被 sp 第二并行实例占用，现场审计后改口）；**eval 栈独立 master 11499**（默认 11311 上有 sp 并行栈，同名节点会被顶掉）；gen master 11399 不变。短峰 sp 保持 5000/5001 与 5010/5011。脚本内 pkill/pgrep 全部作用域化（工作空间全路径 / csv_prefix 前缀），绝不跨工作空间匹配
- 测试遵循仓库惯例：`scripts/verify_r42_*.py`（纯 python3 断言，可无 master 运行）+ `python3 -m py_compile` + `bash -n` + DRYRUN
- 注释中文、文件 UTF-8；提交按任务分批

## Review Focus

1. **roslaunch 空赋值回退**：`zc_probe_centers:=""` 会被静默忽略回退 `"0.0,0.0"`，自动 3×3 网格全程退化为单探针（R4.1 实锤）。→ Task 6 DRYRUN 断言命令串不含 `zc_probe_centers:=` 赋值；Task 8 PROBECK2 `built=9`。
2. **过滤开关默认值静默开启**：`prefilter_enable/prefilter_mad_enable` 默认 true。→ Task 2 加透传 arg，Task 6 六开关全显式传参，Task 8 `rosparam get` 在线核对。
3. **head-K 约定被破坏**：噪声点必须保持帧数组前 K 位。→ Task 4 函数测试 + Task 4 步骤 6 grep 锚点（vstack 噪声在前、注入位于旋转前）。
4. **稀疏首帧持久化退化单探针**（R4.1 根因）：→ Task 3 `_should_persist_auto_centers` 真值表测试。
5. **LAYER 双节点日志混写**：receiver 与 processor 各自输出 `[LAYER]`，重复解析会翻倍计数。→ Task 7 按节点分组取每层末值，fixture 测试覆盖双节点行。

---

### Task 1: sp 仓库固化提交（移植基线）

**Files:**
- Modify: `/home/ouc/catkin_ws_sp`（仅 git 操作，不改文件内容）

**Interfaces:**
- Produces: sp 侧 R3.14/R4.1 改动的固化 commit（后续移植的 diff 基准）

- [ ] **Step 1: 固化提交**

```bash
git -C /home/ouc/catkin_ws_sp add src/chapter10_tutorials/launch/wave_udp_eval.launch \
  src/chapter10_tutorials/launch/wave_reconstruction.launch \
  src/chapter10_tutorials/src/wave_reconstruction.py \
  src/chapter10_tutorials/src/wave_reconstruction_method_zc.py \
  docs/ src/chapter10_tutorials/scripts/run_round3_14_dir_comp.sh \
  src/chapter10_tutorials/scripts/run_round4_1_probe3x3.sh \
  src/chapter10_tutorials/scripts/postprocess_round3_14.py 2>/dev/null
git -C /home/ouc/catkin_ws_sp commit -qm "R3.14+R4.1 工作区改动固化（R4.2 移植基线）"
git -C /home/ouc/catkin_ws_sp status --short | grep -v '^??' || echo CLEAN
```

Expected: `CLEAN`（tracked 文件无残留修改；未跟踪杂项不管）

- [ ] **Step 2: 记录 commit hash** 供 Task 2/3 移植 diff 引用：`git -C /home/ouc/catkin_ws_sp log --oneline -1`

### Task 2: catkin_ws `wave_udp_eval.launch` 透传移植

**Files:**
- Modify: `/home/ouc/catkin_ws/src/chapter10_tutorials/launch/wave_udp_eval.launch`（约 L28-100：args 区与 include 区）

**Interfaces:**
- Consumes: catkin_ws `wave_reconstruction.launch` 已有 arg：`prefilter_enable`、`prefilter_mad_enable`、`zc_probe_adaptive_enable`、`zc_probe_min_points`（已核实 L209/252/261/516/521）
- Produces: udp_eval 层可传 `zc_probe_min_points / prefilter_enable / prefilter_mad_enable / zc_probe_adaptive_enable`；`zc_probe_centers` 默认空。Task 6 脚本消费。
- 不移植：`dir_comp_enable`（D8：dircorr 为 sp 独有）

- [ ] **Step 1: 修改 `zc_probe_centers` 默认值**

将 L33 `<arg name="zc_probe_centers" default="0.0,0.0" />` 改为 `default=""`，并加注释（说明 R4.1 教训：默认 "0.0,0.0" 曾使自动 3×3 退化为单探针；单探针实验显式传值，roslaunch 不支持空赋值）。

- [ ] **Step 2: 新增四个透传 arg 并在 include 中传参**

args 区加：

```xml
<arg name="prefilter_enable"         default="true" />
<arg name="prefilter_mad_enable"     default="true" />
<arg name="zc_probe_adaptive_enable" default="true" />
<arg name="zc_probe_min_points"      default="2" />
```

include 区（与 `ror_enable` 等既有传参行并列）加对应 4 行 `<arg name="X" value="$(arg X)" />`。

- [ ] **Step 2b: 接收器 UDP 端口透传（双实例并行）**

args 区加：

```xml
<arg name="udp_cloud_port"  default="5000" />
<arg name="udp_params_port" default="5001" />
```

在 `wave_udp_receiver.launch` 的 include 内（`publish_stamp_source` 传参行旁）加：

```xml
<arg name="cloud_port"  value="$(arg udp_cloud_port)" />
<arg name="params_port" value="$(arg udp_params_port)" />
```

- [ ] **Step 3: XML 良构校验**

Run: `python3 -c "import xml.dom.minidom;xml.dom.minidom.parse('/home/ouc/catkin_ws/src/chapter10_tutorials/launch/wave_udp_eval.launch');print('OK')"`
Expected: `OK`

- [ ] **Step 4: Commit**

```bash
git -C /home/ouc/catkin_ws add src/chapter10_tutorials/launch/wave_udp_eval.launch
git -C /home/ouc/catkin_ws commit -m "R4.2: udp_eval launch 移植 R4.1 透传（zc_probe_centers 默认空 + 4 arg）"
```

### Task 3: `wave_reconstruction_method_zc.py` 行为修复 + PROBECK2

**Files:**
- Modify: `/home/ouc/catkin_ws/src/chapter10_tutorials/src/wave_reconstruction_method_zc.py`（自动网格持久化块 ≈L1001-1016；min_waves 过滤行 ≈L1230；`_build_auto_probe_centers` 调用后）
- Test: `/home/ouc/catkin_ws/src/chapter10_tutorials/scripts/verify_r42_zc_port.py`（新建）

**Interfaces:**
- Consumes: 既有 `_build_auto_probe_centers(x, y, nx, ny, partition=...)`；`probe_metrics_all` 列表
- Produces: 模块级纯函数 `_should_persist_auto_centers(n_centers: int, n_points: int) -> bool`（Task 3 测试消费）；运行时 `[PROBECK2]` 日志（Task 8 消费）

- [ ] **Step 1: 写失败测试 `scripts/verify_r42_zc_port.py`**

```python
# -*- coding: utf-8 -*-
"""R4.2 移植验收：稀疏帧持久化 guard 真值表 + min_waves bypass + PROBECK2 存在。"""
import re, sys
sys.path.insert(0, "/home/ouc/catkin_ws/src/chapter10_tutorials/src")
import wave_reconstruction_method_zc as zc

f = zc._should_persist_auto_centers
assert f(1, 3) is False   # 稀疏首帧单中位退化 → 不持久化
assert f(1, 8) is True    # 点数充足即使单中心也持久化
assert f(9, 2) is True    # 网格已建成（≥2）就持久化
assert f(3, 36) is True
src = open("/home/ouc/catkin_ws/src/chapter10_tutorials/src/wave_reconstruction_method_zc.py", encoding="utf-8").read()
assert "probe_metrics = list(probe_metrics_all)" in src          # 门 C bypass
assert "[PROBECK2]" in src and "x.size" in src                   # 构建直证插桩
assert re.search(r"_should_persist_auto_centers\(centers\.shape\[0\],\s*int\(x\.size\)\)", src)
print("verify_r42_zc_port OK")
```

- [ ] **Step 2: 运行验证失败**

Run: `python3 /home/ouc/catkin_ws/src/chapter10_tutorials/scripts/verify_r42_zc_port.py`
Expected: `AttributeError`（`_should_persist_auto_centers` 不存在）

- [ ] **Step 3: 实现**

模块级（`_build_auto_probe_centers` 定义附近）加：

```python
def _should_persist_auto_centers(n_centers: int, n_points: int) -> bool:
    """R4.1 修复：稀疏首帧（n_points<8）使网格退化为单中位探针，此时不持久化，
    待点数充足的一帧再建网格并持久化（防整轮卡死单探针）。"""
    return bool(int(n_centers) >= 2 or int(n_points) >= 8)
```

持久化块：`if isinstance(zc_series, dict):` → `if isinstance(zc_series, dict) and _should_persist_auto_centers(centers.shape[0], int(x.size)):`（注释引用 R4.1 r51sp 事故）。
门 C：`probe_metrics = [m for m in probe_metrics_all if int(m["n_waves"]) >= int(min_waves)]` → `probe_metrics = list(probe_metrics_all)`（注释：6×6 稀疏采样下自适应 min_waves 永真阻断三路发布，R4.1 ZCGATE 实证；稳健性由融合层承担）。
PROBECK2：在 auto 网格 `centers, _probe_boxes = _build_auto_probe_centers(...)` 之后插入 sp diff 中的 `loginfo_throttle(20.0, "[PROBECK2] x=%d nx=%d ny=%d partition=%s built=%d first=%s last=%s", ...)` 块（块内 `import rospy as _rp2`，照抄 sp hunk）。

- [ ] **Step 4: 运行验证通过**

Run: `python3 /home/ouc/catkin_ws/src/chapter10_tutorials/scripts/verify_r42_zc_port.py && python3 -m py_compile /home/ouc/catkin_ws/src/chapter10_tutorials/src/wave_reconstruction_method_zc.py && echo PASS`
Expected: `verify_r42_zc_port OK` + `PASS`

- [ ] **Step 5: Commit**

```bash
git -C /home/ouc/catkin_ws add src/chapter10_tutorials/src/wave_reconstruction_method_zc.py src/chapter10_tutorials/scripts/verify_r42_zc_port.py
git -C /home/ouc/catkin_ws commit -m "R4.2: method_zc 移植 R4.1（稀疏帧持久化 guard + 门 C bypass + PROBECK2）"
```

### Task 4: 生成器噪声模块（默认关）

**Files:**
- Modify: `/home/ouc/catkin_ws/src/chapter10_tutorials/src/wave_irregular_publisher_portable.py`（参数区锚点 `backface_cos_threshold = float(rospy.get_param(...))` 之后；rng 锚点 `rng_rot = np.random.default_rng(rot_seed)`；注入锚点 `pts_pub = np.vstack((pts_main[front_idx], pts_main[keep_back_idx])).astype(np.float32)` 之后、`if rot_enable:` 之前；纯函数放 `parse_components` 附近的模块级区域）
- Test: `/home/ouc/catkin_ws/src/chapter10_tutorials/scripts/verify_r42_noise_gen.py`（新建）

**Interfaces:**
- Produces: 模块级纯函数
  `_generate_noise_points(rng, k, mode, x_min, x_max, y_min, y_max, z_min, z_max, sigma_z, surface_fn=None) -> np.ndarray`（(k,3) float32；k<=0 返回 (0,3)；mode "uniform"→z~U[z_min,z_max]，"surface"→z=surface_fn(x,y)+N(0,sigma_z)，surface_fn 缺省时退回 uniform）
  参数 `~noise_enable(False)/~noise_mode("uniform")/~noise_per_frame(0)/~noise_z_min(-1.5)/~noise_z_max(1.5)/~noise_sigma_z(0.2)/~noise_seed(2028)`；遥测 `rospy.set_param("~noise_live", ...)`。Task 6 脚本消费参数名。

- [ ] **Step 1: 写失败测试 `scripts/verify_r42_noise_gen.py`**

```python
# -*- coding: utf-8 -*-
"""R4.2 生成器噪声模块验收。"""
import sys
import numpy as np
sys.path.insert(0, "/home/ouc/catkin_ws/src/chapter10_tutorials/src")
from wave_irregular_publisher_portable import _generate_noise_points as gen

rng = np.random.default_rng(2028)
a = gen(np.random.default_rng(7), 12, "uniform", -3, 3, -3, 3, -1.5, 1.5, 0.2)
assert a.shape == (12, 3) and a.dtype == np.float32
assert (a[:, 0] >= -3).all() and (a[:, 0] <= 3).all()
assert (a[:, 2] >= -1.5).all() and (a[:, 2] <= 1.5).all()
assert gen(np.random.default_rng(7), 0, "uniform", -3, 3, -3, 3, -1.5, 1.5, 0.2).shape == (0, 3)
b1 = gen(np.random.default_rng(9), 8, "surface", -3, 3, -3, 3, -1.5, 1.5, 0.2,
         surface_fn=lambda x, y: np.full_like(x, 0.7))
assert b1.shape == (8, 3) and (np.abs(b1[:, 2] - 0.7) < 1.0).all()   # 5σ 界
assert (gen(np.random.default_rng(7), 12, "uniform", -3, 3, -3, 3, -1.5, 1.5, 0.2) == a).all()  # seed 确定性
src = open("/home/ouc/catkin_ws/src/chapter10_tutorials/src/wave_irregular_publisher_portable.py", encoding="utf-8").read()
assert "np.vstack((noise_pts, pts_pub))" in src    # head-K：噪声在前
src_inject = src[src.index("pts_pub = np.vstack((pts_main[front_idx]"):]
assert src_inject.index("noise_pts") < src_inject.index("if rot_enable:")  # 注入在旋转前
print("verify_r42_noise_gen OK")
```

- [ ] **Step 2: 运行验证失败**

Run: `python3 /home/ouc/catkin_ws/src/chapter10_tutorials/scripts/verify_r42_noise_gen.py`
Expected: `ImportError`（`_generate_noise_points` 不存在）

- [ ] **Step 3: 实现纯函数 + 参数 + 注入**

1) 模块级 `_generate_noise_points`：x~U[x_min,x_max]、y~U[y_min,y_max]；uniform 的 z~U[z_min,z_max]；surface 的 z=surface_fn(x,y)+rng.normal(0,sigma_z,k)（surface_fn 返回数组）；`np.column_stack(...).astype(np.float32)`。
2) 参数区（`backface_cos_threshold` 行后）按 Interfaces 默认值加 7 个 `get_param` + `rng_noise = np.random.default_rng(noise_seed)` 说明留主循环外；`rospy.set_param("~noise_live", int(noise_per_frame) if noise_enable else 0)` + loginfo 一行。
3) 主循环：`rng_noise` 在 `rng_rot` 定义旁初始化；注入锚点后插（surface 模式用局部闭包 `surface_fn=lambda nx,ny: _compute_surface_and_slope(nx, ny, t)[0]`）：

```python
        # ── R4.2 噪声注入（默认关闭；head-K 约定：噪声点固定帧数组前 K 个）──
        if noise_enable and noise_per_frame > 0:
            noise_pts = _generate_noise_points(
                rng_noise, int(noise_per_frame), noise_mode,
                float(x_offset), float(x_offset + length_x),
                -float(width_y) / 2.0, float(width_y) / 2.0,
                noise_z_min, noise_z_max, noise_sigma_z,
                surface_fn=(lambda nx, ny: _compute_surface_and_slope(nx, ny, t)[0])
                if noise_mode == "surface" else None)
            if noise_pts.shape[0] > 0:
                pts_pub = np.vstack((noise_pts, pts_pub)).astype(np.float32)
```

- [ ] **Step 4: 运行验证通过**

Run: `python3 /home/ouc/catkin_ws/src/chapter10_tutorials/scripts/verify_r42_noise_gen.py && python3 -m py_compile /home/ouc/catkin_ws/src/chapter10_tutorials/src/wave_irregular_publisher_portable.py && echo PASS`
Expected: `verify_r42_noise_gen OK` + `PASS`

- [ ] **Step 5: 默认关闭回归** —— 确认 `noise_enable` 缺省 False 时不进入注入分支（测试已覆盖函数级；本步 grep 断言 `noise_enable and noise_per_frame > 0` 门条件存在）

Run: `grep -c "if noise_enable and noise_per_frame > 0:" src/chapter10_tutorials/src/wave_irregular_publisher_portable.py`
Expected: `1`

- [ ] **Step 6: Commit**

```bash
git -C /home/ouc/catkin_ws add src/chapter10_tutorials/src/wave_irregular_publisher_portable.py src/chapter10_tutorials/scripts/verify_r42_noise_gen.py
git -C /home/ouc/catkin_ws commit -m "R4.2: 生成器噪声模块（uniform/surface 双模式，默认关，head-K 约定）"
```

### Task 5: 过滤链 L4 逐层计数布点

**Files:**
- Modify: `/home/ouc/catkin_ws/src/chapter10_tutorials/src/wave_reconstruction.py`（过滤链块：`apply_prefilter_mad(` 调用至 `apply_min_cluster_filter(` 的区段；`LayerCounters` 已 import——若无则在 preprocess import 行后补 `from wave_layer_counters import LayerCounters`）

**Interfaces:**
- Produces: 层名 `L4_mad / L4_ror / L4_temp / L4_sor / L4_mcf`（Task 7 解析、Task 8 grep 消费）

- [ ] **Step 1: 在过滤链块引入计数收集**

链入口（`apply_prefilter_mad` 调用前）记 `l4_in = int(pts_filter.shape[0]) if "pts_filter" in dir() else None`——以实际变量为准：先读该块代码，确认入口变量名（sp 侧为 `b_points/pts_filter`），用**五键字典**收集：初始化 `l4 = {"L4_mad": None, "L4_ror": None, "L4_temp": None, "L4_sor": None, "L4_mcf": None}`；每个启用级在该级调用后 `l4["L4_x"] = int(pts_filter.shape[0])`（MAD 级用其返回点数变量的 shape）；级关闭时保持 None。

- [ ] **Step 2: 链末统一 bump（None→入口点数，语义=该级直通）**

```python
        for _k4, _v4 in l4.items():
            LayerCounters.inst().bump(_k4, _v4 if _v4 is not None else _n_chain_in)
```

`_n_chain_in` = 链入口点数（MAD 前的 pts 变量 shape）。

- [ ] **Step 3: 验证**

Run: `python3 -m py_compile /home/ouc/catkin_ws/src/chapter10_tutorials/src/wave_reconstruction.py && grep -c 'bump("L4_\|bump(_k4' src/chapter10_tutorials/src/wave_reconstruction.py && grep -n "L4_mad\|L4_ror\|L4_temp\|L4_sor\|L4_mcf" src/chapter10_tutorials/src/wave_reconstruction.py | wc -l`
Expected: 编译通过；L4 五个层名各出现 ≥1 次（键定义处）

- [ ] **Step 4: Commit**

```bash
git -C /home/ouc/catkin_ws add src/chapter10_tutorials/src/wave_reconstruction.py
git -C /home/ouc/catkin_ws commit -m "R4.2: 过滤链 L4 逐层计数布点（mad/ror/temp/sor/mcf）"
```

### Task 6: 编排脚本 `run_round4_2_noise.sh`

**Files:**
- Create: `/home/ouc/catkin_ws/src/chapter10_tutorials/scripts/run_round4_2_noise.sh`（从 `run_round3_11_diag_v2.sh` 复制派生）

**Interfaces:**
- Consumes: Task 2 的 udp_eval 透传 arg；Task 4 的生成器 noise 参数；r40 脚本的 gen 启动段（`/tmp/${CUR_PREFIX}_gen.log`）与 eval 启动段（L212 `wave_udp_eval.launch`）
- Produces: r52_* 数据集 + manifest 列 `noise_k,noise_mode,filter_tag`；日志 `/tmp/${PREFIX}*_gen.log`、`/tmp/${PREFIX}*_launch.log`。Task 7/8 消费。

- [ ] **Step 1: 复制并改造配置区**

差异清单（相对 r40 脚本）：`PREFIX_BASE` 默认 `r52_$(date +%Y%m%d_%H%M%S)`；几何 `S_SIZE=6`（GEN_LX=6、GEN_XOFF=-3.0、N_PTS=36；评估裁剪沿用脚本既有推导，6×6 下即 ±3.0）；`PROBE_R=1.0`（对应 `zc_probe_radii`）；**UDP 端口对 5010/5011**（gen 传 `udp_port:=5010 udp_params_port:=5011`；eval 传 `udp_cloud_port:=5010 udp_params_port:=5011`）；gen/eval 传参新增：
- gen 侧：`noise_enable:=true noise_mode:=<cell> noise_per_frame:=<K> noise_z_min:=-1.5 noise_z_max:=1.5 noise_sigma_z:=0.2 noise_seed:=2028`（z 界与 σ 由 HS 现算：`zmin=$(python3 -c "print(-0.75*HS)")` 等；K=0 格不传 noise 参数）
- eval 侧：`zc_probe_radii:=1.0 zc_probe_min_points:=1 dir_lse_buf_max:=250000 zc_probe_adaptive_enable:=${ADAPTIVE:-true}` + 六过滤开关按 F-tag 全显式 + **绝不传 `zc_probe_centers`**（省略=自动 3×3）
- `dir_lse_buf_max` 若 udp_eval 无此 arg 则核对 reconstruction.launch 是否已有（有=直接传；无=加透传，同 Task 2 模式）
- 格表：`A1:0:-:F0 A2:0:-:F1 A3:4:uniform:F1 A4:12:uniform:F1 A5:24:uniform:F1 A6:12:uniform:F2 A6b:0:-:F2 A7:12:uniform:F3 A7b:0:-:F3 B1:12:surface:F1 B2:24:surface:F1 B3:24:surface:F0`
- F-tag 映射：F0=六开全 false；F1=全 true；F2=仅 temporal_enable:=true；F3=仅 ror_enable:=true sor_enable:=true
- manifest 每格追加写 `noise_k,noise_mode,filter_tag` 三列
- 安全红线照抄 r40（`pkill -9 -f "[w]ave_udp_eval.launch"`、只清 11399 实例 master、DRYRUN 只打印）

- [ ] **Step 2: 语法与 DRYRUN 校验**

Run: `bash -n src/chapter10_tutorials/scripts/run_round4_2_noise.sh && CELLS="A5" DRYRUN=1 bash src/chapter10_tutorials/scripts/run_round4_2_noise.sh 2>&1 | tee /tmp/r42_dryrun.txt | tail -20`
Expected: 无语法错误；打印 A5 格参数串，含 `noise_per_frame:=24 noise_mode:=uniform`、六开关全显式、`zc_probe_radii:=1.0`、`dir_lse_buf_max:=250000`，且**不含** `zc_probe_centers:=`

- [ ] **Step 3: DRYRUN 断言（红线 1/2/3 的机器检查）**

Run: `grep -c "zc_probe_centers:=" /tmp/r42_dryrun.txt; grep -c "prefilter_enable:=" /tmp/r42_dryrun.txt; grep -c "noise_enable:=true" /tmp/r42_dryrun.txt; grep -c "udp_port:=5010" /tmp/r42_dryrun.txt`
Expected: `0`（红线 1）、`1`（红线 2）、`1`（K>0 格）、`≥2`（gen+eval 两处端口）

- [ ] **Step 4: Commit**

```bash
git -C /home/ouc/catkin_ws add src/chapter10_tutorials/scripts/run_round4_2_noise.sh
git -C /home/ouc/catkin_ws commit -m "R4.2: 12 格噪声×过滤编排脚本（r52_，端口 11399，安全红线沿用）"
```

### Task 7: 后处理 `postprocess_round4_2.py`

**Files:**
- Create: `/home/ouc/catkin_ws/src/chapter10_tutorials/scripts/postprocess_round4_2.py`
- Test: `/home/ouc/catkin_ws/src/chapter10_tutorials/scripts/verify_r42_postproc.py`（新建，含内联合成 fixture）

**Interfaces:**
- Consumes: manifest（含 `noise_k,noise_mode,filter_tag` 列）；`<prefix>_<cell>_lse_spectrum.csv`（10 字段，`dc()` 末 N 列 float 解析，仓库惯例）；`<prefix>_<cell>_probe_grid.csv`（5 字段 [Hm0_m,Tp_spec_s,Tm_zc_s,n_used,n_total]）；launch 日志 `[LAYER]` 行（格式 `L4_mad:n=12 avg=36.00 hist={...} nan=0 | ...`，rospy 前缀 `[节点名]: [LAYER] `）
- Produces: `${PREFIX}_layers_delta.csv`（node,layer,cell_clean,cell_noise,avg_clean,avg_noise,delta,survival_ratio=delta/K）、`${PREFIX}_denoise_summary.csv`（每格 lse Hm0/Tp/dir/σ + probe_grid Hm0/Tp/n_used vs 实现场参考）、`${PREFIX}_noise_curves.png`。Task 8/结题报告消费。

- [ ] **Step 1: 写失败测试（内联 fixture）**

测试内用 tempfile 造：manifest 2 行（A1:K0F0 / A5:K24F1-uniform）、各格 lse/probe CSV 各 1 行、eval 日志含**同一层两节点行**（`[wave_reconstruction]: [LAYER] L4_mad:n=10 avg=40.00 ...` 与 `[udp_receiver]: [LAYER] L4_mad:n=10 avg=41.00 ...`）。断言：① 层解析取每节点末值且不混并（40.0 与 41.0 都在输出，无 81.0）；② A5−A1 的 L4 delta（processor 节点）= 24×1.0 容差内；③ summary 行数=2 且 lse Hm0 列可解析。

- [ ] **Step 2: 运行验证失败**

Run: `python3 src/chapter10_tutorials/scripts/verify_r42_postproc.py`
Expected: 失败（模块/函数不存在）

- [ ] **Step 3: 实现**

CLI：`--out --prefix --gen-log-glob --eval-log-glob`。函数：`parse_manifest()`、`dc(line, n)`（float 过滤+末 N，照抄仓库惯例）、`parse_layers(log_path)`（regex `r"\[([^\]]+)\]: \[LAYER\] (.*)$"` + 配对 `(\w+):n=(\d+) avg=([\d.]+)`，取每 (node,layer) **末值**）、`build_deltas(manifest, layers)`（uniform：A5/A4/A3 vs A2（F1）、A6 vs A6b、A7 vs A7b；surface：B2/B1 vs A2、B3 vs A1）、`build_summary()`（真值参考列 `hs_realized = HS_NOMINAL*(1-0.148)`，实现偏差口径）。曲线图 K 为 x 轴、按 filter_tag 分线。

- [ ] **Step 4: 运行验证通过**

Run: `python3 src/chapter10_tutorials/scripts/verify_r42_postproc.py && python3 -m py_compile src/chapter10_tutorials/scripts/postprocess_round4_2.py && echo PASS`
Expected: `verify_r42_postproc OK` + `PASS`

- [ ] **Step 5: Commit**

```bash
git -C /home/ouc/catkin_ws add src/chapter10_tutorials/scripts/postprocess_round4_2.py src/chapter10_tutorials/scripts/verify_r42_postproc.py
git -C /home/ouc/catkin_ws commit -m "R4.2: 后处理（L4 delta 表 + 双口径精度 summary + 剂量曲线）"
```

### Task 8: 联调冒烟（1 格快跑）

**Files:** 无新增（运行 Task 6 脚本）

**Interfaces:**
- Consumes: Task 2–7 全部产物
- Produces: 冒烟数据 r52_smoke（作废数据，仅验链路）

- [ ] **Step 1: 快跑 A5 格（K=24 uniform + F1）**

Run: `cd /home/ouc/catkin_ws/src/chapter10_tutorials && CELLS="A5" CONVERGE=30 MEASURE=30 TAIL=10 DRYRUN=0 bash scripts/run_round4_2_noise.sh`
Expected: 退出码 0；`/tmp/r52*_launch.log` 生成

- [ ] **Step 2: 四项在线核对**

Run: 
```bash
grep -m2 "PROBECK2.*built=9" /tmp/r52*_launch.log
rosparam get /wave_irregular_publisher/noise_live
grep -m1 "\[LAYER\].*L4_mad" /tmp/r52*_launch.log
ss -ulnp 2>/dev/null | grep -E "5010|5011"
ls /home/ouc/catkin_ws/wave_eval/r52*smoke*lse_spectrum.csv /home/ouc/catkin_ws/wave_eval/r52*smoke*probe_grid.csv
```
Expected: `built=9 first=... last=...`（红线 1/4）；`noise_live=24`；L4_mad 行存在；5010/5011 监听中（双实例端口就绪）；两 CSV 存在且 `n_used=9`

- [ ] **Step 3: 过滤开关在线核对（红线 2）**

Run: `rosparam get /wave_reconstruction/prefilter_enable; rosparam get /wave_reconstruction/temporal_enable; rosparam get /wave_reconstruction/sor_enable`
Expected: `True` / `True` / `True`（A5=F1 全开）

- [ ] **Step 4: 冒烟后清理** —— 确认栈已停（脚本自带 cleanup；`pgrep -af "[w]ave_udp_eval.launch"` 为空），冒烟数据文件标记或删除（防混入正式 r52 数据集）

- [ ] **Step 5: Commit（若有脚本微修）** —— 冒烟暴露的脚本问题就地修复并 `git commit -m "R4.2: 冒烟修正"`

### Task 9: 全量 12 格实跑 + 分析（执行阶段）

- [ ] **Step 1: 全量运行**（约 128 min）：`bash scripts/run_round4_2_noise.sh`（默认 CONVERGE=300 MEASURE=300）
- [ ] **Step 2: 后处理**：`python3 scripts/postprocess_round4_2.py --out /home/ouc/catkin_ws/wave_eval --prefix r52_<ts> --gen-log-glob "/tmp/r52_<ts>*_gen.log" --eval-log-glob "/tmp/r52_<ts>*_launch.log"`
- [ ] **Step 3: 产出检查**：`layers_delta.csv` 覆盖 L1→L5+L4 五级 × 12 格；`denoise_summary.csv` 12 行无 NaN 主列；曲线 PNG 生成
- [ ] **Step 4: 结题报告与归档**（`docs/R4.2结题报告.md` + git + 记忆）——按仓库惯例另列细目
