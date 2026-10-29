# R4.2 设计规格：生成端噪点注入与测量端去噪效果量化（长峰波）

日期：2026-10-29
研究线：**长峰波**（本工作空间 `/home/ouc/catkin_ws`；短峰副本 `catkin_ws_sp` 独立演进，互不混线）
基线：tag v1.0.0（a517072）；几何/探针采用 **R4.1 口径（6×6 m、3×3 探针阵列，用户指定）**，相关测量端改动自 sp 移植（§3.3）；r40 五格基线保留为过滤链行为的历史参考
前序轮次编号沿用全局序列 R3.13 → R3.14(sp) → R4.1(sp) → **R4.2（本轮，长峰）**
状态：**待用户评审**（brainstorming 产物；未获批准不得进入 writing-plans 与实现）

---

## 0. 用户修正后的自主决策（均可推翻）

用户指令：① 本轮为长峰波研究，规格放本工作空间；② 询问 A 机生成端可否同时给两个工作空间发不同点云（§7 给出结论并纳入设计）。

| # | 决策 | 理由 |
|---|------|------|
| D1 | 轮次 R4.2、数据前缀 **r52_**（catkin_ws 已用至 r47_，sp 侧带 sp 后缀，r52_ 全局无歧义） | 前缀占用现状 |
| D2 | 几何/探针采用 R4.1 口径（用户指定）：**6×6 m 视场、36 点/帧 @10 Hz（1 点/m²，gen_length_x=6, x_offset=−3.0）**、探针 **3×3 自动网格**（≈2×2 m 单元）、**探针半径 1.0 m**、评估裁剪窗 ±3.0 m；波形仍为长峰 Ochi 双峰（L1=1.5/L2=3.0/ratio2.0/frac2=0.35）+ N_COMP=10 + 长峰 ISSC（dir_spread=0），dir=45° | 用户指令；与 sp R4.1 几何一致便于跨线对比 |
| D3 | 噪声两模式：**uniform**（空间均匀杂波）+ **surface**（贴面高斯软噪声）；飞点暂不做（YAGNI） | uniform 压测全链；surface 对应泡沫/喷溅、最难检测 |
| D4 | 剂量轴每帧绝对噪声点数 **K ∈ {4, 12, 24}**（36 点/帧的 11%/33%/67%） | 36 点/帧下百分比过粗；绝对 K 使 head-K 标签精确 |
| D5 | 度量 = 在线逐层增量法为主（L4 计数补点）+ 端到端精度曲线为辅；离线 bag 精标仅预留通道 | 复用 R3.12 LAYER 基建，改动面最小 |
| D6 | 实验海况 **h20（Hs=2.0 m）、dir=45°** | 与 r40 五格中位档对齐 |
| D7 | 过滤处置 F0 全关 / F1 全开 / F2 仅 temporal / F3 仅 SOR+ROR（§4 定义表） | 最小有信息消融集 |
| D8 | 精度口径只保留 **lse_spectrum + probe_grid(九探针，R4.1 口径)**；dircorr 为 sp 独有改造，长峰不涉及 | 长峰栈无 dir_comp_enable；九探针经 §3.3 移植后可用 |
| D9 | 生成器改动全部默认关闭；v1.0.0 基线与 r40 数据可比性不破坏 | 冻结基线上的加法式研究 |
| D10 | R4.1 九探针机制自 sp **移植**至 catkin_ws（清单见 §3.3）；移植前先在 sp 提交固化其未提交改动 | 用户指定 3×3 口径；sp 侧 R3.14/R4.1 改动仍在工作区未提交 |

## 1. 目标与成功标准

**目标**：在生成端注入可控噪声点，量化测量端现有去噪链（prefilter/MAD/ROR/temporal/SOR/MCF）的
① 噪声剔除率、② 真点误杀率、③ 端到端精度（Hm0/Tp/方向）随剂量的退化。

**成功标准**：
1. 生成端注入可复现：seed 固定、每帧 K 固定、`~noise_live` 遥测在线可核对。
2. 每档 dose × 过滤配置产出：逐层计数表（L1→L5 含 L4 各级）+ 两口径精度值（lse_spectrum / probe_grid 九探针，预期 `n_used=9`）。
3. 结论能回答：各过滤器对两模式噪声的剔除率与误杀率；从哪个剂量起精度不可接受；全开 vs 全关净收益。

## 2. 生成端改造（`wave_irregular_publisher_portable.py`，默认全关）

### 2.1 注入位置与顺序

帧组装流程插入在**背波面剔除之后、平台旋转之前**（噪声属传感器系杂波，不受波面可见性剔除，随旋转一并进入接收端）：

```
采样(x,y) → 波面η → 背波面剔除 → 【噪声注入 K 点】 → 旋转 → 发布(ROS+UDP)
```

### 2.2 噪声点生成

- **uniform 模式**：(x,y) 在生成域均匀撒点（`[x_offset, x_offset+length_x] × [-width_y/2, +width_y/2]`，与既有 `_sample_uniform` 同域）；z 在 `[noise_z_min, noise_z_max]` 均匀。物理对应：海杂波/漂浮物。
- **surface 模式**：(x,y) 同上；`z = η(x,y,t) + N(0, noise_sigma_z)`（复用 `_compute_surface_and_slope`）。物理对应：泡沫/喷溅贴面杂波——z 向与波面不可分，仅时序一致性/局部密度类过滤器可能有效。
- 每帧**固定 K = noise_per_frame**，独立 rng（`noise_seed`，默认 2028），不扰动主采样流。

### 2.3 head-K 标签约定（为离线精标预留）

噪声点固定放帧点云**数组头部前 K 个**。UDP 28B header 的 n_points=36+K，接收端按 header 解析、`create_cloud` 保序，协议零改动。在线链路不使用该约定；后续 bag 离线精标可直接按位置取真值。

### 2.4 新增参数（get_param，向后兼容）

```
~noise_enable      (bool,  默认 False)
~noise_mode        (str,   "uniform" | "surface"，默认 "uniform")
~noise_per_frame   (int,   默认 0)
~noise_z_min       (float, 默认 -1.5)   # uniform 模式；编排脚本按 ±0.75·Hs 设
~noise_z_max       (float, 默认 +1.5)
~noise_sigma_z     (float, 默认 0.2)    # surface 模式；编排脚本按 0.1·Hs 设
~noise_seed        (int,   默认 2028)
```

遥测：`rospy.set_param("~noise_live", K)`（对齐 `random_holes_live` 惯例）。

## 3. 测量端改造（最小侵入）

### 3.1 L4 逐层计数布点（`wave_reconstruction.py` 过滤链段）

现有 LAYER 计数器缺过滤级（L1/L2/L3/L5 已有）。在过滤链各级后补 5 个 bump：
`L4_mad / L4_ror / L4_temp / L4_sor / L4_mcf`；级关闭时记录输入点数并打 skip 标志。
过滤全关时 L1/L2/L3/L5 语义不变（r40 基线数据可比性不破坏）。

### 3.2 过滤链开关

六个 launch 开关（`prefilter_enable / prefilter_mad_enable / ror_enable / temporal_enable / sor_enable / mcf_enable`）在 catkin_ws 的 launch 中须先核实现状（sp 副本同源：前两者默认 true、后四者默认 false；R3.13 曾发现"未透传而默认开启"问题）。R4.2 编排脚本**全部显式传参**，不依赖默认值。
### 3.3 R4.1 九探针机制移植清单（sp → catkin_ws，前置改造）

catkin_ws 停在 v1.0.0，不含 sp 侧 R4.1 改动。需移植：

1. `wave_udp_eval.launch`：`zc_probe_centers` 默认值 `"0.0,0.0"` → **空**（省略即自动 3×3 网格；R4.1 根因修复）；新增 `zc_probe_min_points` 透传 arg
2. `wave_reconstruction_method_zc.py`：稀疏帧（<8 点）单中位中心**不持久化**防护
3. 编排脚本参数：`dir_lse_buf_max=250000`（36 点/帧 × 310 s ≈ 11.2 万行 > 默认 2 万）、`zc_probe_radii=1.0`、几何 `gen_length_x=6 / x_offset=−3.0`、裁剪窗 ±3.0
4. 可选：PROBECK2 构建直证插桩（验收用，验证 `built=9`）

前置条件：sp 侧 R3.14/R4.1 改动目前为**工作区未提交态**，移植前先在 sp 提交固化，再按 hunk 移植到 catkin_ws（两仓生成器/launch 同源，冲突面小）。
## 4. 实验矩阵（一格 = 300 s 收敛 + 300 s 测量 + 40 s 尾时隙 ≈ 640 s；端口 11399）

| 格 | K | 模式 | 过滤 | Hs/dir | 说明 |
|----|---|------|------|--------|------|
| A1 | 0 | – | F0 全关 | h20/45° | clean 对照（F0） |
| A2 | 0 | – | F1 全开 | h20/45° | clean 对照（F1）→ 误杀率基线 |
| A3–A5 | 4/12/24 | uniform | F1 | h20/45° | 剂量响应（全开） |
| A6 | 12 | uniform | F2 仅 temporal | h20/45° | 消融 |
| A6b | 0 | – | F2 | h20/45° | F2 clean 对照（供 A6 delta） |
| A7 | 12 | uniform | F3 仅 SOR+ROR | h20/45° | 消融 |
| A7b | 0 | – | F3 | h20/45° | F3 clean 对照（供 A7 delta） |
| B1–B2 | 12/24 | surface | F1 | h20/45° | 软噪声剂量响应 |
| B3 | 24 | surface | F0 | h20/45° | 软噪声无过滤对照 |

共 12 格 ≈ 128 min。r40 五格基线为 F0 clean 的跨海况参考（h20 主对照由 A1 承担）。

**过滤处置定义**（六个开关全部显式传参）：

| 处置 | 开关状态 |
|------|----------|
| F0 | 六个全 false |
| F1 | 六个全 true（R3.12 修复后参数） |
| F2 | 仅 `temporal_enable=true`，其余 false |
| F3 | 仅 `ror_enable=true` + `sor_enable=true`，其余 false |

数据前缀 **r52_**；编排脚本 `scripts/run_round4_2_noise.sh`（`run_round3_11_diag_v2.sh` 派生 + 几何/探针段参照 sp `run_round4_1_probe3x3.sh`：S_SIZE=6、N_PTS=36、GEN_XOFF=−3.0、裁剪窗 ±3.0、`zc_probe_radii=1.0`、`dir_lse_buf_max=250000`、`zc_probe_min_points=1`；DRYRUN、[w] pkill 红线、只清 11399 实例 master、SNAP 默认空、DRYRUN 打印每格 K/模式/过滤参数串）。

## 5. 指标与分析（`scripts/postprocess_round4_2.py`）

1. **逐层噪声存活率**（delta 法）：同配置 `n_layer(noise 格) − n_layer(clean 格)`，覆盖 L1→L5 与 L4 各级，得各过滤器前后噪声存活数与**级内剔除率**。
2. **真点误杀率**：clean 运行下 F1−F0 各级差 = 该级累计真点损失。
3. **端到端精度曲线**：lse Hm0/Tp/dir_deg/σ、probe_grid（九探针平均，R4.1 口径）对 K 作图，按过滤配置分线；真值用实现场 Hm0（长峰实现偏差口径沿用 r40/R3.13 §11 既有标定）。
4. 局限声明：delta 为一阶近似（噪声会二阶改变过滤器对真点的行为）；head-K 约定保留离线精标通道。

## 6. 风险与对策

| 风险 | 对策 |
|------|------|
| 过滤器参数（voxel 0.4 m、SOR k/std 等）为 2 万点时代调参，36 点/帧下可能整体失效 | 作为**发现**如实记录；若 F1 clean 格（A2）误杀 >30%，立案 R4.2b 再调参（不扩本轮 scope） |
| K=24 时噪声:信号 = 2:3，dose 顶格 | 设计压力档，如实出数 |
| 噪声点入单探针圆期望 ≈ K·π/36（K=24 → ~2.1 点/帧 vs 真点 ~3.5 点/圆），九探针平均后 probe_grid 噪声暴露低于整帧口径 | 逐层计数按整帧口径统计，两口径差异本身即结论之一 |
| sp 侧 R4.1 改动未提交，移植基线漂移风险 | 移植前先在 sp 提交固化；移植后 PROBECK2 直证 `built=9` + DRYRUN 透传核对 |
| launch 过滤开关默认值与预期不符（R3.13 教训） | 实现计划含透传在线核对步（rosparam 实测） |
| 本工作空间存在 R3.13 后未提交状态 | 实现前由用户决定提交/归置；本 spec 提交不触碰其它文件 |

## 7. 双工作空间并行运行（用户问题结论）

**A 机生成端可以同时给两个工作空间发送不同的点云数据**，需三个分离条件：

1. **ROS 实例 master 分离（已具备）**：长峰 `GEN_MASTER_PORT=11399`、短峰副本 `11398`，两套 roslaunch 实例与话题互不可见。
2. **UDP 端口对错开（须显式配置）**：生成端 `~udp_target_port`（默认 5000）/`~udp_params_port`（默认 5001），接收端 `~cloud_port`/`~params_port`。两空间默认值相同，并行时必须错开（如长峰 5000/5001、短峰 5010/5011），否则两路点云在接收端混流。参数已齐备，仅改编排脚本传参。
3. **数据天然不同**：长峰 dir_spread=0（纯长峰 ISSC），短峰副本 cos² 方向扩展，各自 launch 独立配置。

资源评估：两套 10 Hz numpy 生成器 + 两套测量栈负载轻；双实例**错峰启动**（避免同时 roslaunch 启动风暴加剧 master 瞬断，R3.13 教训，短峰副本已有 get_param 容错）。

**绑定分配（2026-10-29 用户确认双实例并行；R4.2 落地；现场审计后修订）**：长峰 R4.2 = **UDP 5020(点云)/5021(参数) + eval 独立 master 11499**（初定 5010/5011 已被 sp 第二并行实例 r52ac2 占用；默认 master 11311 上有 sp r52ac1 栈，eval 必须独立图防同名顶掉）——gen 传 `udp_port:=5020 udp_params_port:=5021`（`wave_gen_local_r210.launch` 已有 arg），eval 侧 `wave_udp_eval.launch` 新增 `udp_cloud_port/udp_params_port` arg 透传至 `wave_udp_receiver.launch`（后者 arg 已有）；gen master 11399 不变。短峰 sp = 5000/5001（r52ac1）与 5010/5011（r52ac2），脚本不动。编排脚本 pkill/pgrep 全部作用域化（catkin_ws 全路径 / csv_prefix 前缀），绝不跨工作空间匹配；端口被占预检 ABORT 不抢。R4.2 编排为单实例运行，本分配保证与 sp 双实例三栈并行互不干扰。

## 8. 交付清单

1. 生成器噪声模块（默认关）+ `~noise_live` 遥测（§2）
2. L4 计数布点（§3.1）
3. `run_round4_2_noise.sh` + `postprocess_round4_2.py`
4. r52_* 数据集 + R4.2 结题报告（含逐层表、精度曲线、结论）
5. 记忆与 git 归档（报告与 spec 提交；实现改动按文件分批提交）
