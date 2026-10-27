# R3.1 空白数量-精度剂量响应实验 实现计划

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 把空白自变量从「类型」换成「数量」，在 R2.10 修复链路上测得随机 N / 游走 M / 混合 N+M 三条剂量-响应曲线。

**Architecture:** 生成器新增游走空洞多实例（模块级纯类 `WanderHoleField`，ROS 闭包只做薄包装）；编排脚本从 `run_round2_10_holes_ext_sweep.sh` 派生（13 格矩阵 + DRYRUN 自检）；后处理从 `postprocess_round210.py` 派生（每格指标 → 剂量轴塌缩四图）。

**Tech Stack:** Python 3.8 / numpy 1.17 / matplotlib(Agg) / bash + roslaunch（ROS Noetic）

**Spec:** `src/docs/superpowers/specs/2026-10-19-round31-hole-count-dose-response-design.md`

## Global Constraints

- **无 git 仓库**：所有「Commit」步骤以「验证命令通过」为 checkpoint，不执行 git 命令。
- numpy 1.17.4：禁 `sliding_window_view`；无 scipy。matplotlib 用 `Agg` 后端。
- `wave_irregular_publisher_portable.py` 缩进为 **4 空格**；`wave_reconstruction*.py` 为 TAB——本计划只改前者，勿混。
- 安全红线：pkill 一律 `[w]` 首字符；只按 launch 文件名定位实例；绝不 pkill rosmaster；不碰 A 机文件。
- 生成端独立 master `:11399` + UDP 回环 `127.0.0.1:5000/5001`（沿 R2.10）。
- 空白口径（R2.9）：r=1.5m；随机 `refresh_hz:=1.0`；游走 `step_m:=0.1`（1 m/s）；约束窗 `holes_x_min/max:=-4.5/4.5`。
- 实验矩阵（13 格，45° 单浪向，Hs=4.0）：m0；rn1/rn2/rn4/rn8；wm1/wm2/wm4；mix11/mix22/mix42/mix24/mix44。
- 后处理窗 `WIN_LO, WIN_HI = 330.0, 620.0`；`HS_TRUE = 4.0`；误差统计用中位数。
- timing.csv 为 rosbag echo -p 风格：**数值在每行最后 8 列**，`total_points`=最后 1 列、`used_points`=倒数第 2 列（复用 `postprocess_round210.py:read_echo_tail` 模式）。

## Review Focus

1. **游走 count=1 向后兼容**：同 seed 下新 `WanderHoleField(count=1)` 的初始中心与步进序列必须与旧 `_init_wander_hole`/`_apply_wander_hole` 逐帧一致（R2.9/2.10 旧数据可比性的前提）——Task 1 测试 ②③ 锁定。
2. **mix 格参数冲突**：随机+游走参数同时拼接时 roslaunch 必须都生效（遥测 `~random_holes_live` 与 `~wander_centers_live` 数量应分别等于 N 与 M）——Task 2 DRYRUN 锁参数串，Task 4 冒烟锁运行时。
3. **DRYRUN 副作用**：`DRYRUN=1` 不得 roscore、不得 pkill、不得写 manifest——Task 2 测试锁定。
4. **深饥饿格不崩**：rn8/mix44 发布可能整窗为空，后处理必须产出「无发布」标注行而非抛异常——Task 3 自测含空窗 fixture。
5. **剂量轴用实测**：剂量 = timing.csv `total_points` 中位数，禁止用名义剩余点画横轴——Task 3 断言剂量列来自 timing。

---

### Task 1: 生成器游走空洞多实例 `WanderHoleField`

**Files:**
- Modify: `src/chapter10_tutorials/src/wave_irregular_publisher_portable.py`（模块级类新增于 import 区之后；参数块 L854-862；闭包 L1391-1429；主循环 L1644-1651；遥测 L1640 附近）
- Test: `src/chapter10_tutorials/scripts/verify_r31_wander_field.py`

**Interfaces:**
- Consumes: 既有闭包参数 `wander_hole_radius/step_std/seed/step_m`、`holes_x_min/max`、`width_y`、`rng_wander`（L1511）。
- Produces: 模块级纯类
  `WanderHoleField(count: int, radius: float, step_m: float, step_std: float, seed: int, bounds: Tuple[float,float,float,float])`
  → `.centers() -> np.ndarray`（shape (M,2)）、`.step() -> None`、`.apply(xs, ys) -> Tuple[np.ndarray, np.ndarray]`。
  ROS 侧新参 `~wander_hole_count`（int，默认 1）；遥测 rosparam `~wander_centers_live`（M×2 list，每秒刷新）、`~random_holes_live`（当前随机洞 cx,cy,rr 摊平 list，每次 1Hz 刷新时更新）。

- [ ] **Step 1: 写失败测试 `scripts/verify_r31_wander_field.py`**

断言六条（直接 `import wave_irregular_publisher_portable as g` 后用 `g.WanderHoleField`）：
1. `count=4, bounds=(-4.4,4.4,-4.4,4.4)` → centers shape (4,2)，互异，全在 bounds 内；
2. **兼容-初始**：`count=1` 的初始中心 == 复刻旧算法期望值 `rng0=default_rng(seed+1); (uniform(x_lo,x_hi), uniform(y_lo,y_hi))`；
3. **兼容-步进**：`count=1, step_m=0.1` 连续 100 次 `step()` 后中心 == 用 `rng=default_rng(seed)` 按旧公式（`uniform(0,2π)` 步进 + 触界反射）独立复刻的轨迹；
4. 确定性：同参数两个实例 100 步轨迹逐点相等；
5. apply 正确性：构造 3×3 网格点 + 双圆中心，圆内点全剔除、圆外全保留、无 NaN；
6. 防清空：单圆盖住全部点时 `apply` 返回原始点集。

- [ ] **Step 2: 跑测试确认失败**

Run: `cd src/chapter10_tutorials && python3 scripts/verify_r31_wander_field.py`
Expected: FAIL `AttributeError: module ... has no attribute 'WanderHoleField'`

- [ ] **Step 3: 实现 `WanderHoleField` + 接线**

- 模块级类：初始化用 `default_rng(seed+1)` 按「先 x 后 y」逐实例抽中心；`step()` 用单一生成器 `default_rng(seed)`，每实例每帧抽 1 次 `uniform(0,2π)`（保持调用序与旧单点版一致）；反射边界同旧公式；`apply` 链式 keep_mask，全剔除时返回原数组。
- 参数块加 `wander_hole_count = int(rospy.get_param("~wander_hole_count", 1))`。
- 闭包 `_init_wander_hole/_apply_wander_hole` 替换为构造 `WanderHoleField`；主循环 L1650-1651 改为 `wander_field.step(); xs_cur, ys_cur = wander_field.apply(xs_cur, ys_cur)`（state 变量删除）。
- 遥测：主循环内每 10 帧 `rospy.set_param("~wander_centers_live", wander_field.centers().ravel().tolist())`；随机洞 1Hz 重采样处（L1644 附近）set `~random_holes_live`。

- [ ] **Step 4: 跑测试确认通过 + 编译**

Run: `python3 scripts/verify_r31_wander_field.py && python3 -m py_compile src/wave_irregular_publisher_portable.py && echo OK`
Expected: 六条断言 PASS + 编译 OK

- [ ] **Step 5: checkpoint**（验证输出留存在会话记录）

---

### Task 2: 编排脚本 `run_round3_1_hole_count_sweep.sh`

**Files:**
- Create: `src/chapter10_tutorials/scripts/run_round3_1_hole_count_sweep.sh`（复制 `run_round2_10_holes_ext_sweep.sh` 后修改）
- Test: `bash -n` + `DRYRUN` 参数串断言

**Interfaces:**
- Consumes: Task 1 的 `~wander_hole_count`；既有 `zero_density_hole_count_range/radius_range/refresh_hz`；`wave_gen_local_r210.launch`；R2.10 脚本的 stop/cleanup/recorder 函数。
- Produces: `wave_eval/r31_<ts>_manifest.csv`（列 `prefix,cell,n_random,n_wander,nominal_left,cond,converge_s,measure_s`，`nominal_left=81-7.07*(n_random+n_wander)` 四舍五入，仅记录不作分析轴）；环境变量 `CELLS`（子集选择，默认 13 格全）、`DRYRUN`（=1 时只打印参数串）、`CONVERGE/MEASURE/TAIL`、`SNAP_CELLS`（默认 `rn4 mix22`）。

- [ ] **Step 1: 复制 R2.10 脚本为新文件**（保留头部红线注释，改写轮次说明为 R3.1）

- [ ] **Step 2: 实现格名映射与矩阵**

```bash
CELLS_ALL="m0 rn1 rn2 rn4 rn8 wm1 wm2 wm4 mix11 mix22 mix42 mix24 mix44"
cell_args() {  # $1=cell → 生成端附加参数串
  case "$1" in
    m0)    echo "" ;;
    rn*)   local n=${1#rn}; echo "zero_density_holes_enable:=true zero_density_hole_count_range:=[$n,$n] zero_density_hole_radius_range:=[1.5,1.5] zero_density_hole_refresh_hz:=1.0" ;;
    wm*)   local m=${1#wm}; echo "wander_hole_enable:=true wander_hole_radius:=1.5 wander_hole_step_m:=0.1 wander_hole_count:=$m" ;;
    mix*)  local nm=${1#mix} n=${nm%[0-9]} ; n=${nm:0:1}; local m=${nm:1:1}
           echo "zero_density_holes_enable:=true zero_density_hole_count_range:=[$n,$n] zero_density_hole_radius_range:=[1.5,1.5] zero_density_hole_refresh_hz:=1.0 wander_hole_enable:=true wander_hole_radius:=1.5 wander_hole_step_m:=0.1 wander_hole_count:=$m" ;;
  esac
}
```
（mix 解析如上式在此环境易错，实现时可用 `${1#mix}` 后按两位数字 `n=${nm:0:1} m=${nm:1:1}` 拆——最终以「DRYRUN 输出正确」为准。）
- `CONDS_STR` 固定 `4.0:45`；启动生成端的参数拼接处改为 `GEN_LAUNCH 基参 + $(cell_args $CUR_CELL)`；manifest 写入 n_random/n_wander。

- [ ] **Step 3: DRYRUN 分支**

`DRYRUN=1` 时：主循环只 `echo "[dryrun] $cell :: $(cell_args $cell)"`，跳过 roscore/launch/pkill/manifest 写盘。

- [ ] **Step 4: 验证**

Run: `bash -n scripts/run_round3_1_hole_count_sweep.sh && DRYRUN=1 bash scripts/run_round3_1_hole_count_sweep.sh 2>&1 | grep -E "rn2|mix24|wm4"`
Expected: 13 行 dryrun 输出；`rn2` 含 `count_range:=[2,2]` 且无 wander 参数；`wm4` 含 `wander_hole_count:=4` 且无 zero_density 参数；`mix24` 同时含 `count_range:=[2,2]` 与 `wander_hole_count:=4`。

- [ ] **Step 5: checkpoint**

---

### Task 3: 后处理 `postprocess_round3_1.py`

**Files:**
- Create: `src/chapter10_tutorials/scripts/postprocess_round3_1.py`
- Test: 内置 `--selftest`（合成 fixture，离线可跑）

**Interfaces:**
- Consumes: `wave_eval/r31_*_manifest.csv`；每格 `*_series.csv`（列含 `t_sec,hs_4sigma_m`）、`*_probe_grid.csv`（`t,Hm0_m,Tp_spec_s,Tm_zc_s,n_probes_used,n_probes_total`）、`*_timing.csv`（echo-p，取每行最后 8 列，`total_points`=末列）。窗 `WIN_LO=330.0, WIN_HI=620.0`、`HS_TRUE=4.0`（参照 `postprocess_round210.py` 的 `read_series/win_med/read_echo_tail` 实现，可复制函数体）。
- Produces: `wave_eval/r31_dose_metrics.csv`，每格一行：
  `cell,n_random,n_wander,dose_points,t_hs4sigma_med,err_pct,tm_zc_med,tm_err_pct,probes_alive_med,pub_rate,dose_src`
  （`pub_rate` = series 行数/timing 行数；`dose_src` 恒 `timing_total_points`）；4 张 PNG 于 `src/docs/report/20261019_round31_hole_count/`：①Hs 误差 vs dose（三臂同图，点标格名）②Tm 误差 vs dose ③探针存活 vs N+M ④pub_rate vs dose。深饥饿格（series 无窗内行）写 `err_pct=nan` 并在 ④ 中以 dose 位置标出。

- [ ] **Step 1: 写 `--selftest` 失败版**

`--selftest` 在 `/tmp/r31_selftest/` 生成 3 个合成格（m0 正常 600 行；rn8 正常但 hs=3.2；mix44 **窗内 series 为空**、timing 仍有行），跑 collect→metrics→plots 全管线，断言：metrics 恰 3 行、mix44 行 `err_pct` 为 nan 而进程退出码 0、4 个 PNG 存在、**`dose_points` 等于 fixture timing 末列中位而非名义剩余点**（rn8 fixture 的 timing total_points 故意取与名义 25 不同的值 31 以锁死）。

- [ ] **Step 2: 跑自测确认失败**（文件不存在，ModuleNotFound/AssertionError 均算 FAIL）

Run: `python3 scripts/postprocess_round3_1.py --selftest`

- [ ] **Step 3: 实现主脚本**

函数清单（签名即接口）：`detect_prefix() -> str`（glob `r31_*_manifest.csv` 取最新）、`read_manifest(path) -> rows`、`read_series(path)`、`read_probe_grid(path)`、`read_timing_total(path, lo, hi) -> float`（echo-p 末列中位）、`collect(manifest) -> list[dict]`、`make_plots(rows, outdir) -> None`（matplotlib Agg）。误差口径 `(med-HS_TRUE)/HS_TRUE*100`；Tm 参考 = m0 格 `tm_zc_med`（R2.9 口径：ZC 平均周期自比）。

- [ ] **Step 4: 跑自测确认通过**

Run: `python3 scripts/postprocess_round3_1.py --selftest && python3 -m py_compile scripts/postprocess_round3_1.py`
Expected: 全部断言 PASS + 4 PNG 存在 + 编译 OK

- [ ] **Step 5: checkpoint**

---

### Task 4: 冒烟试跑 → 全量 13 格 → 出报告

**Files:**
- Create: `src/docs/report/20261019_round31_hole_count/第3.1轮空白数量剂量响应实验结果.md`（数据回来后填写）
- Consumes: Task 2 脚本、Task 3 后处理、Foxglove/链路进程无残留。

**Interfaces:**
- Produces: `wave_eval/r31_*` 全 13 格数据 + `r31_dose_metrics.csv` + 4 图 + 报告。

- [ ] **Step 1: 冒烟单格**（~4 min）

Run: `CONVERGE=60 MEASURE=120 TAIL=20 CELLS="wm2" bash scripts/run_round3_1_hole_count_sweep.sh`
验证：manifest 1 行且 `n_wander=2`；`rosparam get /wave_generator/wander_centers_live` 为 4 个数（2×2）；timing/probe_grid/series 三 csv 非空；结束后无残留进程（`pgrep -af "[w]ave_"` 为空）。

- [ ] **Step 2: 全量试跑**

Run: `CONVERGE=300 MEASURE=300 bash scripts/run_round3_1_hole_count_sweep.sh`（13 格 ≈2.3h；中断可 `CELLS` 排除已完成格续跑）

- [ ] **Step 3: 出指标与图**

Run: `python3 scripts/postprocess_round3_1.py`
验收：rn1 与 wm1 的 `err_pct` ≤3%（R2.10 回归线）；13 格 metrics 齐全；dose_points 单调合理（m0≈97→rn8≈25）。

- [ ] **Step 4: 填写报告**（四图嵌入 + §5.1-5.4 预判逐条对答案：密度塌缩是否成立 / 配比效应 / 探针饥饿阈值 / 门限截断位置；写明 rn8/mix44 若无发布的处理方式）

- [ ] **Step 5: checkpoint（报告落盘 + 记忆更新 `r210-extended-field-holes.md` 增补 R3.1 小节）**
