# wave_reconstruction 实验记录

## 1. 实验目的
利用生成端 [wave_irregular_with_rviz.launch](launch/wave_irregular_with_rviz.launch) 产生的已知波浪场，验证重建端 [wave_reconstruction.launch](launch/wave_reconstruction.launch) 的算法正确性、稳定性与参数敏感性。

## 2. 实验对象
- 生成端：`wave_irregular_with_rviz.launch`
- 重建端：`wave_reconstruction.launch`
- 可选评估链路：`wave_reconstruction_eval.launch`

## 3. 预期验证内容
- 生成端输出的波浪方向、波高、周期与重建端结果是否一致。
- 不同重建方法在相同已知波场下的误差差异。
- 不同参数设置对结果稳定性的影响。
- 生成端与重建端之间的话题、录包、日志是否完整连通。

## 4. 实验环境
填写实验当天的环境信息：

| 项目 | 内容 |
|---|---|
| 日期 |  |
| 机器/主机名 |  |
| 系统版本 |  |
| ROS 版本 |  |
| 工作区 |  |
| Git 分支/版本 |  |
| CUDA/显卡 |  |

## 5. 实验配置

### 5.1 生成端配置
- 启动文件：`launch/wave_irregular_with_rviz.launch`
- 关键参数：`gen_components`、`gen_use_components_arg`、`random_sampling`、`resample_each_frame`、`rot_enable`、`fixed_rot_y_deg`、`fixed_z_offset_m`

### 5.2 重建端配置
- 启动文件：`launch/wave_reconstruction.launch`
- 关键参数：`reconstruction_method`、`fit_only_mode`、`sig_enable`、`zc_enable`、`x_min`、`x_max`、`rotation_deg`

### 5.3 评估配置（如启用）
- 启动文件：`launch/wave_reconstruction_eval.launch`
- 关键参数：`method`、`csv_prefix`、`csv_output_dir`、`eval_mode`、`est_topic`

## 6. 实验步骤
1. 启动生成端，确认 `/livox/lidar`、`/wave/params_gen`、`/wave/summary_gen` 等话题正常发布。
2. 启动重建端，确认 `/wave/params`、`/wave/params_zc`、`/wave/params_sig`、`/wave/reconstruction_error` 等话题正常输出。
3. 若需要对比算法，启动评估链路并固定 `method` 或 `reconstruction_method`。
4. 记录生成端真值与重建端结果，比较方向、波高、周期及误差指标。
5. 保存 launch 日志、CSV、图像和必要的截图。

## 7. 推荐命令

### 7.1 生成端
```bash
cd /home/ouc/catkin_ws
source devel/setup.bash
roslaunch chapter10_tutorials wave_irregular_with_rviz.launch
```

### 7.2 重建端
```bash
cd /home/ouc/catkin_ws
source devel/setup.bash
roslaunch chapter10_tutorials wave_reconstruction.launch rot_topic:=/wit/imu rot_msg_type:=imu udp_camera_bridge_enable:=false
```

### 7.3 评估端（可选）
```bash
cd /home/ouc/catkin_ws
source devel/setup.bash
roslaunch chapter10_tutorials wave_reconstruction_eval.launch method:=fft reconstruction_method:=fft
```

## 8. 结果记录

### 8.1 生成端真值
| 项目 | 数值 | 备注 |
|---|---:|---|
| 波高 Hs |  |  |
| 周期 T |  |  |
| 浪向 Dir |  |  |
| 波长 Lambda |  |  |

### 8.2 重建结果
| 方法 | 波高 | 周期 | 浪向 | RMSE | MAE | 备注 |
|---|---:|---:|---:|---:|---:|---|
| FFT |  |  |  |  |  |  |
| Grid |  |  |  |  |  |  |
| MLS |  |  |  |  |  |  |
| Spec-LS |  |  |  |  |  |  |
| Poisson |  |  |  |  |  |  |
| Neural |  |  |  |  |  |  |
| SIG |  |  |  |  |  |  |
| ZC |  |  |  |  |  |  |

## 9. 结果判定
- 若重建方向与生成端方向基本一致，说明角度链路正常。
- 若波高和周期在可接受误差内，说明核心算法可用。
- 若不同算法差异明显，记录其对应参数和场景条件。
- 若话题或 CSV 缺失，优先检查 launch 参数、ROS 连接和数据节流逻辑。

## 10. 常见问题
- 生成端未发布点云：检查 `wave_irregular_with_rviz.launch` 是否启动成功、RViz 是否抢占资源。
- 重建端无结果：检查 `x_min/x_max`、`rotation_deg`、`sig_enable`、`zc_enable` 和输入话题是否正确。
- CSV 无数据：检查 `wave_reconstruction_eval.launch` 的 `enable_csv_logger` 和 `csv_prefix`。

## 11. 备注
- 本文档作为实验记录模板使用，可按每次实验复制一份填写。
- 如果需要批量对比，可结合 `scripts/` 下的批处理脚本和对应 README 记录实验输出路径。

## 12. 四工况 30min 批处理实验日志（生成端+重建端+评估端）

### 12.1 脚本与目标
- 脚本：`src/chapter10_tutorials/scripts/run_wave_4sea_30min_eval.sh`
- 目标：按“低/中/高/恶劣”四种海况依次运行，每工况 30 分钟，自动启动：
	1. 生成端 launch（`wave_irregular_with_rviz.launch`）
	2. 重建端 launch（`wave_reconstruction.launch`）
	3. 评估端 launch（`wave_reconstruction_eval.launch`）

### 12.2 评估图定义（4 子图）
- 第 1 幅：生成端 Hs 与重建端 Hs 对比
- 第 2 幅：生成端谱峰周期 Tp 与重建端谱峰周期 Tp 对比
- 第 3 幅：有义波高误差（`Hs_recon - Hs_gen`）
- 第 4 幅：有义波高误差百分比（`(Hs_recon - Hs_gen) / Hs_gen * 100%`）

> 说明：上述布局由 CSV logger 新增 `plot_layout=hs_tp_herr_herrpct` 提供。

### 12.3 执行命令
```bash
cd /home/ouc/catkin_ws
source .venv/bin/activate
source devel/setup.bash

# 默认每工况 1800 秒（30 分钟）
./src/chapter10_tutorials/scripts/run_wave_4sea_30min_eval.sh

# 或显式传参（单位：秒）
./src/chapter10_tutorials/scripts/run_wave_4sea_30min_eval.sh 1800

# 控制 RViz（第2个参数，默认 true；手动关闭传 false）
./src/chapter10_tutorials/scripts/run_wave_4sea_30min_eval.sh 1800 false
```

### 12.4 输出目录与关键文件
- 输出根目录：`/home/ouc/catkin_ws/wave_eval/four_sea_states_YYYYmmdd_HHMMSS/`
- 每工况目录：`low/`、`mid/`、`high/`、`severe/`
- 关键文件：
	- `*_summary.png`：四子图汇总图
	- `*_samples.csv`：样本误差序列
	- `*_stats.csv`：滚动统计
	- `*.gen.log` / `*.recon.log` / `*.eval.log` / `*.roscore.log`
- 总汇：`summary.csv`

### 12.4.1 四子图汇总图（直接嵌入）

> 以下图片引用固定目录 `wave_eval/four_sea_states_latest`。每次运行 `run_wave_4sea_30min_eval.sh` 后会自动覆盖为最新结果。

#### Low
![low_summary](../../wave_eval/four_sea_states_latest/low_summary.png)

#### Mid
![mid_summary](../../wave_eval/four_sea_states_latest/mid_summary.png)

#### High
![high_summary](../../wave_eval/four_sea_states_latest/high_summary.png)

#### Severe
![severe_summary](../../wave_eval/four_sea_states_latest/severe_summary.png)

### 12.5 本次执行记录（填写）
| 字段 | 内容 |
|---|---|
| 执行时间 | 2026-04-13 09:48:49 ~ 11:10:55 |
| 执行人 | 自动批处理 |
| 脚本版本 | `run_wave_4sea_30min_eval.sh` |
| 每工况时长 | 1200 s（20 min） |
| 输出根目录 | `/home/ouc/catkin_ws/wave_eval/four_sea_states_20260413_094849` |
| summary.csv 路径 | `/home/ouc/catkin_ws/wave_eval/four_sea_states_20260413_094849/summary.csv` |

### 12.6 四工况结果摘录（填写）
| 工况 | stats_rows | H_mean (m) | H_rmse (m) | H_med (m) | pass_rate |
|---|---:|---:|---:|---:|---:|
| low | 1026 | 0.119564 | 0.119613 | 0.120189 | 0.010791 |
| mid | 1144 | 0.369494 | 0.369585 | 0.373048 | 0.014337 |
| high | 1143 | 0.760965 | 0.761074 | 0.762702 | 0.000000 |
| severe | 1074 | 1.076915 | 1.076964 | 1.076908 | 0.000000 |

### 12.7 备注
- 若需避免与现有 ROS Master 冲突，脚本会为每个工况使用独立端口启动 roscore。
- 如需缩短验证时间，可将脚本参数改为 `600` 先做 10 分钟烟雾测试。

### 12.8 参数下沉原则（脚本与 launch 的职责边界）

为避免后续维护时把固定参数重新写回批处理脚本，统一遵循以下原则：

- 原则 1：固定策略参数下沉到 launch 默认值。
	- 包括算法开关、评估布局、默认话题映射、桥接开关、零位标定默认行为等。
	- 这类参数应在 `wave_reconstruction.launch`、`wave_reconstruction_eval.launch`、`wave_irregular_with_rviz.launch` 中维护。

- 原则 2：批处理脚本只传“本次运行必变参数”。
	- 例如海况组件（`gen_components`）、运行时长（脚本入参）、输出路径/前缀（`csv_output_dir`、`csv_prefix`）、是否开 RViz。
	- 不在脚本中重复传递与场景无关的固定参数。

- 原则 3：若某参数成为长期固定策略，先改 launch 默认，再从脚本删除覆盖。
	- 禁止出现“launch 默认 A、脚本强制 B”的长期分叉。
	- 临时试验覆盖应写明目的和有效期，试验结束后回收。

- 原则 4：README 命令示例与脚本保持一致。
	- 变更参数归属后，应同步更新本文档，避免示例误导后续同学。

执行检查（建议）：

- 提交前检查 `run_wave_4sea_30min_eval.sh` 是否仅包含动态参数传递。
- 提交前检查相关 launch 默认值是否已承载固定策略。
- 做一次短时烟雾测试（如 5~10 秒/工况）确认流程与输出目录正常。

### 12.9 本次结果分析（20260413_094849）

- 从 low -> mid -> high -> severe，`H_rmse` 单调增大（0.1196 -> 0.3696 -> 0.7611 -> 1.0770），说明海况增强时重建难度与误差同步上升。
- `pass_rate` 在 low/mid 仅约 1% 量级，在 high/severe 降为 0，当前阈值配置下高海况基本不满足通过条件。

## 13. 新 SIG 并行算法四工况短测（局部中位基准 + 分带聚合）

### 13.1 目的
- 在不改动老 SIG 的前提下，并行增加一条“局部中位基准 + 分带聚合”的新 SIG 路径。
- 对比三条高度估计链路：
	- 老 SIG：`/wave/params_sig`
	- 新 SIG：`/wave/params_sig_local`
	- ZC：`/wave/params_zc` 的 `Hm0_spec`（索引 2）
- 统一用生成端谱真值 `Hs_spec` 做高度误差对比，观察 H 偏差是否收敛。

### 13.2 执行信息
| 字段 | 内容 |
|---|---|
| 执行时间 | 2026-04-27 06:38:22 起 |
| 脚本 | `src/chapter10_tutorials/scripts/run_wave_4sea_sig_compare.sh` |
| 每工况时长 | 180 s |
| 输出根目录 | `/home/ouc/catkin_ws/wave_eval/four_sea_sig_compare_20260427_063822` |
| 汇总文件 | `/home/ouc/catkin_ws/wave_eval/four_sea_sig_compare_20260427_063822/summary.csv` |

### 13.3 结果摘录
| 工况 | 老 SIG H_rmse (m) | 新 SIG H_rmse (m) | ZC Hm0 H_rmse (m) | 结论 |
|---|---:|---:|---:|---|
| low | 0.0813 | 0.0610 | nan | 新 SIG 优于老 SIG；180 s 内 ZC 未形成有效统计 |
| mid | 0.3674 | 0.4088 | 0.2134 | 新 SIG 劣于老 SIG；ZC 最优 |
| high | 0.7804 | 0.8912 | 0.3486 | 新 SIG 劣于老 SIG；ZC 明显最优 |
| severe | 1.0698 | 1.2115 | 0.2688 | 新 SIG 劣于老 SIG；ZC 明显最优 |

### 13.4 结果判断
- 新 SIG 这版并未在四工况上整体收敛，只在 low 海况相对老 SIG 有改善。
- 在 mid/high/severe，新 SIG 仍然明显低估谱真值，而且低估幅度比老 SIG 更大。
- ZC 的 `Hm0_spec` 在 mid/high/severe 上明显优于两条 SIG 路径，说明当前“局部中位基准 + 分带聚合”还不足以替代基于时序/谱积分的高度估计。
- low 海况下 ZC 在本轮 180 s 短窗内没有形成有效统计，后续若要纳入 low 对比，建议延长窗口或单独复核 `valid_probe_count / n_waves` 的起量速度。

### 13.5 当前结论
- “局部基准 + 分带聚合” 方向本身是合理的，但这版代表值和跨带融合仍偏保守，尚未达到“整体优于老 SIG”的目标。
- 若继续沿新 SIG 方向迭代，下一步应优先尝试：
	- 从当前点级残差代表值，改成更接近局部 crest-trough 的波高代表值；
	- 引入按覆盖率/有效带数的质量加权，而不是固定的顶部带聚合；
	- 把分带统计和时间窗统计进一步解耦，避免稀疏帧把窗口代表值整体压低。

## 14. 新 SIG 二次迭代与 300 s 更长窗对比

### 14.1 代码策略调整
- 新 SIG 继续保留为实验分支，不替换现网默认。
- `wave_reconstruction.launch` 已新增 `sig_local_enable`，默认值为 `false`，因此常规重建流程仍只依赖老 SIG `/wave/params_sig`。
- 对比脚本 `src/chapter10_tutorials/scripts/run_wave_4sea_sig_compare.sh` 会显式传入 `sig_local_enable:=true`，只在实验批处理中开启 `/wave/params_sig_local`。
- 新 SIG 的每带代表值进一步向局部 crest-trough 代理推进，但仍保留对稀疏带的残差统计混合，以避免低支持度下过激放大。

### 14.2 执行信息
| 字段 | 内容 |
|---|---|
| 执行时间 | 2026-04-27 08:47:22 起 |
| 脚本 | `src/chapter10_tutorials/scripts/run_wave_4sea_sig_compare.sh` |
| 每工况时长 | 300 s |
| 输出根目录 | `/home/ouc/catkin_ws/wave_eval/four_sea_sig_compare_20260427_084722` |
| 汇总文件 | `/home/ouc/catkin_ws/wave_eval/four_sea_sig_compare_20260427_084722/summary.csv` |

### 14.3 结果摘录
| 工况 | 老 SIG H_rmse (m) | 新 SIG H_rmse (m) | ZC Hm0 H_rmse (m) | 结论 |
|---|---:|---:|---:|---|
| low | 0.0893 | 0.1351 | 0.1885 | low 海况下 ZC 已起量，但老 SIG 仍最好 |
| mid | 0.3776 | 0.5512 | 0.1883 | 新 SIG 明显劣于老 SIG；ZC 最优 |
| high | 0.7831 | 1.0326 | 0.2808 | 新 SIG 仍系统性偏低；ZC 最优 |
| severe | 1.0749 | 1.3770 | 0.3059 | 新 SIG 仍系统性偏低；ZC 最优 |

### 14.4 观察与判断
- low 海况在 300 s 窗内，ZC `Hm0_spec` 已能形成有效统计（125 行样本），说明前一轮 180 s 未起量主要是窗口还不够长。
- 这版新 SIG 在四个海况上的误差都大于老 SIG，没有出现“中高海况收敛、低海况保持稳定”的预期改善。
- 从样本序列看，新 SIG 在 high/severe 上仍然持续为负偏，而且绝对误差通常大于老 SIG，说明当前“局部 crest-trough 代理 + 稀疏带混合”还没有解决系统性低估问题。
- 当前最稳妥的工程决策是：
	- 继续保留老 SIG 作为默认在线输出；
	- 把新 SIG 严格作为实验分支继续打磨；
	- 在需要高度精度的中高海况对比场景下，优先参考 ZC 的 `Hm0_spec`。

### 14.5 当前阶段结论
- “保留老 SIG，新 SIG 暂不替换默认” 的决策得到这轮 300 s 对比支持。
- 如果继续迭代新 SIG，下一步不应只在“点级残差 vs crest-trough 代理”的代表值上小修，而应进一步引入局部时序信息或跨帧局部波高代理，否则很难追平 ZC/老 SIG 的稳定性。

## 15. 新 SIG 引入分带跨帧时序后的 low 海况 600 s 对比

### 15.1 本轮改动
- 新 SIG 不再只做单帧分带统计，而是对每个 x 分带维护跨帧的 `upper/lower` 时序。
- 在时间窗内，按每带上包络与下包络的稳健差值构造局部 crest-trough 波高代理，再做跨带融合。
- 该实验分支仍由 `sig_local_enable` 控制，默认关闭；仅在实验脚本中开启。
- 新增 low-only 对比脚本：`src/chapter10_tutorials/scripts/run_wave_low_sig_compare.sh`。

### 15.2 执行信息
| 字段 | 内容 |
|---|---|
| 执行时间 | 2026-04-27 09:29:50 起 |
| 脚本 | `src/chapter10_tutorials/scripts/run_wave_low_sig_compare.sh` |
| 时长 | 600 s |
| 输出目录 | `/home/ouc/catkin_ws/wave_eval/low_sig_compare_20260427_092950` |
| 汇总文件 | `/home/ouc/catkin_ws/wave_eval/low_sig_compare_20260427_092950/summary.csv` |

### 15.3 结果摘录
| 方法 | H_rmse (m) | H_mean (m) | H_med (m) | pass_rate |
|---|---:|---:|---:|---:|
| 老 SIG | 0.1073 | 0.1070 | 0.1087 | 0.0160 |
| 新 SIG（分带跨帧时序） | 0.0323 | 0.0322 | 0.0320 | 0.4758 |
| ZC Hm0_spec | 0.1607 | 0.1606 | 0.1605 | 0.0000 |

### 15.4 对 low 海况稳定段的判断
- ZC 在 600 s 窗内已形成 458 行有效统计，说明不只是“刚起量”，而是持续输出。
- 从 `low_10min_zc_hm0_stats.csv` 尾段看，ZC 的 `h_mean / h_rmse / h_med` 已稳定在约 `0.16065 / 0.16065 / 0.16047 m`，尾段波动很小，说明起量后的稳定段是存在的。
- 新 SIG 的分带跨帧版本在同一 low 海况下显著优于老 SIG，`H_rmse` 从约 `0.1073 m` 降到约 `0.0323 m`，且 `pass_rate` 提升到约 `0.476`。
- 这说明“局部跨帧时序信息”对 low 海况是有效的，至少优于此前只做单帧分带统计的版本。

### 15.5 当前结论
- 在 low 海况上，这条“分带跨帧时序 + 局部波高代理”的新 SIG 分支已经显示出明确收益。
- 但现阶段仍不应替换默认老 SIG，因为它在 mid/high/severe 上还没有重新验证，之前的更长窗对比也尚未证明其在中高海况能优于老 SIG。
- 因此当前工程结论保持为：
	- 老 SIG 继续作为默认输出；
	- 新 SIG 保持实验分支；
	- low 海况可继续沿分带跨帧时序方向迭代；
	- 若要推广到中高海况，下一步必须补做 mid/high/severe 的再验证。

## 16. 分带跨帧时序版新 SIG 的 mid/high/severe 再验证

### 16.1 执行信息
| 字段 | 内容 |
|---|---|
| 执行时间 | 2026-04-27 12:08:16 起 |
| 脚本 | `src/chapter10_tutorials/scripts/run_wave_4sea_sig_compare.sh` |
| 每工况时长 | 300 s |
| 输出目录 | `/home/ouc/catkin_ws/wave_eval/four_sea_sig_compare_20260427_120816` |
| 汇总文件 | `/home/ouc/catkin_ws/wave_eval/four_sea_sig_compare_20260427_120816/summary.csv` |

### 16.2 结果摘录
| 工况 | 老 SIG H_rmse (m) | 新 SIG H_rmse (m) | ZC Hm0 H_rmse (m) | 结论 |
|---|---:|---:|---:|---|
| low | 0.0893 | 0.0139 | 0.1817 | 新 SIG 明显最优 |
| mid | 0.3830 | 0.0260 | 0.1812 | 新 SIG 明显最优 |
| high | 0.7862 | 0.0493 | 0.2822 | 新 SIG 明显最优 |
| severe | 1.0782 | 0.0685 | 0.3027 | 新 SIG 明显最优 |

### 16.3 稳定段观察
- mid 海况尾段，新的分带跨帧时序 SIG 稳定在 `H_rmse ≈ 0.0260 m`，同时 `pass_rate ≈ 0.469`。
- high 海况尾段，新的分带跨帧时序 SIG 稳定在 `H_rmse ≈ 0.0493 m`，同时 `pass_rate ≈ 0.396`。
- severe 海况尾段，新的分带跨帧时序 SIG 稳定在 `H_rmse ≈ 0.0685 m`，同时 `pass_rate ≈ 0.373`。
- 对比老 SIG 的 `0.3830 / 0.7862 / 1.0782 m` 和 ZC `Hm0_spec` 的 `0.1812 / 0.2822 / 0.3027 m`，新的时序版 SIG 在中高海况也表现出明显优势。

### 16.4 结论更新
- low 海况的收益不仅没有消失，而且可以外推到 mid/high/severe。
- 关键改善点不是“单帧代表值本身”，而是“分带跨帧时序 + 局部上下包络”的局部波高代理，这一步显著改变了新 SIG 的误差水平。
- 到这一轮为止，实验结果已经支持继续把这条新 SIG 分支向更正式的候选方案推进。

### 16.5 当前工程判断
- 现阶段仍可保守地维持老 SIG 为默认输出，避免直接切换影响既有链路。
- 但从实验角度看，这版带时序的新 SIG 已经不再只是“low 海况特例”，而是对 low/mid/high/severe 四档海况都表现出更低的 H 偏差。
- 下一步若继续推进，优先级应调整为：
	- 补做更长窗正式评估；
	- 复核 severe 海况尾段残差与稳定段是否存在隐藏退化；
	- 再决定是否将其升级为默认或双路并行正式输出。

## 17. 分带跨帧时序版新 SIG 的 1200 s 正式评估与 severe 尾段复核

### 17.1 执行信息
| 字段 | 内容 |
|---|---|
| 执行时间 | 2026-04-27 12:44:31 起 |
| 脚本 | `src/chapter10_tutorials/scripts/run_wave_4sea_sig_compare.sh` |
| 每工况时长 | 1200 s |
| 输出目录 | `/home/ouc/catkin_ws/wave_eval/four_sea_sig_compare_20260427_124431` |
| 汇总文件 | `/home/ouc/catkin_ws/wave_eval/four_sea_sig_compare_20260427_124431/summary.csv` |

### 17.2 四工况结果摘录
| 工况 | 老 SIG H_rmse (m) | 新 SIG H_rmse (m) | ZC Hm0 H_rmse (m) | 结论 |
|---|---:|---:|---:|---|
| low | 0.1102 | 0.0421 | 0.1644 | 新 SIG 最优 |
| mid | 0.3959 | 0.2000 | 0.1786 | 新 SIG 优于老 SIG，但略劣于 ZC |
| high | 0.7771 | 0.3765 | 0.2321 | 新 SIG 优于老 SIG，但明显劣于 ZC |
| severe | 1.0762 | 0.5478 | 0.2082 | 新 SIG 优于老 SIG，但明显劣于 ZC |

### 17.3 与 300 s 结果的关系
- 相比上一轮 300 s 对比，新 SIG 在 1200 s 长窗下仍保持对老 SIG 的显著优势，但相对 300 s 的误差水平明显回升。
- 这种回升在 high/severe 最明显：
	- high：约 `0.0493 -> 0.3765 m`
	- severe：约 `0.0685 -> 0.5478 m`
- 这说明“分带跨帧时序 + 局部上下包络”虽然解决了短窗问题，但长窗下仍存在累计偏差或慢漂移，尚不足以在中高海况全面超过 ZC。

### 17.4 severe 海况尾段复核
- severe 的新 SIG 尾段统计并未出现突然塌陷或末段失控，`h_rmse` 在尾段大致从 `0.5452` 平滑抬升到 `0.5478 m`，变化幅度较小。
- 同一时段样本尾部的 `h_err` 约稳定在 `-0.552 ~ -0.553 m`，说明问题主要是持续性的负偏，而不是尾段突然恶化。
- 对比 ZC `Hm0_spec`，其 severe 尾段稳定在约 `0.2082 m`；对比老 SIG，其 severe 尾段稳定在约 `1.0762 m`。
- 因此可以判断：
	- 新 SIG 在 severe 长窗下没有隐藏的“后段额外退化”；
	- 但它存在明显的稳态负偏，且这一稳态负偏显著大于 ZC。

### 17.5 当前结论
- 1200 s 正式评估支持把新 SIG 视为“明显优于老 SIG 的候选方案”，但还不支持直接替换 ZC 或无条件升为默认主输出。
- 更准确的阶段性判断是：
	- low 海况：新 SIG 已经成熟，优于老 SIG 和 ZC；
	- mid 海况：新 SIG 有竞争力，但仍略逊于 ZC；
	- high/severe 海况：新 SIG 明显优于老 SIG，但长窗稳态负偏仍偏大，尚不如 ZC。
- 下一步若继续推进，应优先定位长窗稳态负偏的来源，而不是再做短窗对比。

## 18. high/severe 长窗诊断批次：分带上下包络是否被慢速压缩

### 18.1 执行信息
| 字段 | 内容 |
|---|---|
| 执行时间 | 2026-04-27 14:29:11 起 |
| 脚本 | `src/chapter10_tutorials/scripts/run_wave_high_severe_sig_diagnostic.sh` |
| 每工况时长 | 1200 s |
| 输出目录 | `/home/ouc/catkin_ws/wave_eval/high_severe_sig_diagnostic_20260427_142911` |
| 汇总文件 | `/home/ouc/catkin_ws/wave_eval/high_severe_sig_diagnostic_20260427_142911/summary.csv` |
| 诊断文件 | `high/high_20min_sig_local_diag.csv`、`severe/severe_20min_sig_local_diag.csv` |

### 18.2 诊断结论
- 结论不是“所有分带都被统一慢速压缩”，而是 high/severe 中前两段更容易出现长窗包络收缩，第三段并不总是同步收缩。
- high 海况：
	- band0：`long_amp` 约 `0.504 -> 0.538 m`，基本不缩，反而略增。
	- band1：`long_amp` 约 `0.597 -> 0.501 m`，出现明显收缩。
	- band2：`long_amp` 约 `0.495 -> 0.490 m`，基本稳定。
- severe 海况：
	- band0：`long_amp` 约 `0.685 -> 0.591 m`，收缩明显。
	- band1：`long_amp` 约 `0.755 -> 0.602 m`，收缩明显。
	- band2：`long_amp` 约 `0.571 -> 0.696 m`，不是收缩，反而扩张。

### 18.3 对“稳态负偏”的定位
- 因为 high/severe 下收缩主要集中在前两段，而不是三段一致压窄，所以长窗稳态负偏更像是“分带间的非均匀包络演化”，不是一个全局统一缩放问题。
- severe 的新 SIG 全局长窗负偏，可能主要来自：
	1. 前两段包络在长窗里被压窄；
	2. 跨带融合时，收缩段仍占主要权重；
	3. 后段 band2 的扩张不足以抵消前两段的压缩。
- 这也解释了为什么 severe 尾段虽然没有突然崩坏，但仍维持稳定负偏：问题更像是慢性的跨带结构失衡，而不是末段失稳。

### 18.4 当前工程策略
- low 海况：继续把新 SIG 作为强候选。
- mid/high/severe：当前仍以 ZC `Hm0_spec` 作为主参考更稳妥。
- 如果后续还要跑正式实验，应优先继续使用 severe/high 的长窗诊断批次，而不是回到四工况短窗对比。
- `stats_rows` 均在千级，说明 20 分钟运行期间评估链路稳定持续写入，结果具备统计连续性。
- 本轮图像已切换为融合主线展示：
	- Hs 图同时展示 `fusion Hs`、`FFT Hs`、`SIG`、`ZC H1/3`、`ZC Hm0`。
	- Tp 图同时展示 `fusion Tp`、`FFT Tp`、`ZC Tp`。

## 19. band0/band1 定向校正实验：前段托举能否抑制长窗负偏

### 19.1 实现与执行信息
| 字段 | 内容 |
|---|---|
| 执行时间 | 2026-04-27 15:59:43 起 |
| 代码改动 | 在 `wave_reconstruction_method_sig_local.py` 中，仅对 `band0/band1` 引入实验性托举：当 `recent_amp >= 0.35 m` 时，将前段 `long_amp` 按 `alpha=0.55` 向当前全带最大 `long_amp` 轻量靠拢，并把 `corrected_amp`、`correction_gain` 写入诊断 topic。 |
| 新参数 | `sig_local_front_band_correct_enable=true`、`sig_local_front_band_count=2`、`sig_local_front_band_recent_amp_min=0.35`、`sig_local_front_band_lift_alpha=0.55` |
| 脚本 | `src/chapter10_tutorials/scripts/run_wave_high_severe_sig_diagnostic.sh` |
| 每工况时长 | 1200 s |
| 输出目录 | `/home/ouc/catkin_ws/wave_eval/high_severe_sig_diagnostic_20260427_155943` |
| 汇总文件 | `/home/ouc/catkin_ws/wave_eval/high_severe_sig_diagnostic_20260427_155943/summary.csv` |

### 19.2 结果对比
- high：`local_sig_h_rmse 0.3776 -> 0.3668 m`，有改善，但幅度较小；`zc_h_rmse` 仍约 `0.2526 m`，ZC 仍更优。
- severe：`local_sig_h_rmse 0.5479 -> 0.4894 m`，改善明显；但 `zc_h_rmse` 仍约 `0.2034 m`，ZC 仍保持明显优势。
- 说明这条“前段托举”方向是有效的，但只能消掉 high/severe 长窗负偏的一部分，不能单独解释全部误差。

### 19.3 分带诊断结论
- high 尾段：
	- band0：`raw_amp` 约 `0.5365 m`，`corrected_amp` 约 `0.5380 m`，几乎不需要补偿。
	- band1：`raw_amp` 约 `0.5115 m`，`corrected_amp` 约 `0.5256 m`，`gain` 约 `1.028`，说明 band1 收缩被部分抑制。
	- band2：保持 `0.4947 m`，未受校正影响。
- severe 尾段：
	- band0：`raw_amp` 约 `0.6077 m`，`corrected_amp` 约 `0.6501 m`，`gain` 约 `1.070`。
	- band1：`raw_amp` 约 `0.5741 m`，`corrected_amp` 约 `0.6322 m`，`gain` 约 `1.102`。
	- band2：保持 `0.6975 m`，未受校正影响。
- 这表明 band0/band1 的尾段收缩确实被托住了，尤其 severe 更明显，因此先前诊断“前两段收缩是重要成因”是成立的。

### 19.4 当前判断
- high：仍存在 band1 之外的残余误差来源，仅靠前段托举不够，后续更值得查“前段原始 envelope 自身为什么长期变窄”，而不只是融合后补偿。
- severe：前段托举已经能显著缓解稳态负偏，可以作为后续更细分带校正或分带权重设计的起点。
- low：本轮改动由 `recent_amp >= 0.35 m` 门控，低海况基本不会触发，因而 low 路线保持不动。

## 20. high 前段长期变窄的成因拆解与 coverage-aware SIG 修正

### 20.1 生成端因素拆解
- 在同一组 high 海况分量下，只保留理想海面与粒子运动、不叠加观测效应时，三段原始幅值 head/tail 基本稳定：
	- band0：约 `0.1083 -> 0.1050 m`
	- band1：约 `0.1392 -> 0.1382 m`
	- band2：约 `0.1241 -> 0.1245 m`
- 一旦叠加当前默认观测效应，且不经过重建端，只看生成端输出点云本身，high 前段就已经开始掉点和掉幅值：
	- band0：点数约 `55.5 -> 30.9`，原始幅值约 `0.1391 -> 0.1127 m`
	- band1：点数约 `23.2 -> 12.6`，原始幅值约 `0.1274 -> 0.1281 m`
	- band2：点数约 `25.7 -> 16.2`，原始幅值约 `0.1232 -> 0.1310 m`
- 因而 high 前段长期变窄的起点首先在生成端观测层，而不是新 SIG 自身平白制造出来。

### 20.2 三项观测因素的相对贡献
- 距离衰减是主驱动：关闭 `range_decay` 后，high 尾段 band0 点数从约 `30.9` 回升到 `49.3`，band0 原始幅值从约 `0.1127` 回升到 `0.1178 m`；band1/band2 点数也同步明显回升。
- 坡度缺测影响很弱：关闭 `slope_drop` 后，high 尾段 band0 点数与幅值几乎不变（约 `31.3`、`0.1129 m`），说明当前 high 前段长期收缩并不是坡度筛掉造成的主导效应。
- 船速后移与高斯采样中心会显著重排“哪一段最吃亏”：
	- 默认高斯中心偏后 (`x≈72 m`) 且开启 `ship_shift=1.2 m/s` 时，head 阶段 band0 点数最多。
	- 关闭船速后移后，点数优势转移到 band1，中后段重排明显。
	- 把高斯中心移回 `x≈60 m` 后，是否开船速会再次改变三段覆盖分布，说明 ship shift 与采样中心存在明显耦合，不宜单独看任一参数。

### 20.3 新 SIG 的解决方向
- 既然主因是“前段观测覆盖不足导致 envelope 被审查性压窄”，新 SIG 不应再只做纯幅值托举，而应显式把“覆盖不足”建模进校正逻辑。
- 本轮在实验 local SIG 中加入 coverage-aware 修正：
	- 对 `band0/band1` 维护 `recent_count`。
	- 带划分固定在重建端 `x_min/x_max` 对应的传感器坐标系带区上，不再跟随当前可见范围漂移。
	- 覆盖参考不再用“同帧最大 `recent_count`”，而是用“按采样模板预期覆盖”定义每带 `expected_weight`。
	- 当前段 `coverage_ratio = recent_count / (total_recent_count * expected_weight)` 偏低时，先用 count-based gain 对 `raw_amp` 做有限去稀释修正，再叠加原有轻量 anchor 托举。
	- 诊断 topic 现已新增 `recent_count` 与 `coverage_ratio` 字段，便于直接判断修正是否由覆盖不足触发。

### 20.4 coverage-aware 修正结果
| 工况 | 上一版 count-anchor local H RMSE | 本轮 expected-coverage local H RMSE | 变化 |
|---|---:|---:|---:|
| high | `0.3620 m` | `0.3005 m` | 明显继续改善 |
| severe | `0.4780 m` | `0.3938 m` | 明显继续改善 |

- high 尾段：
	- band0：`coverage_ratio≈2.583`，`gain≈1.004`，说明按模板期望覆盖看，band0 并不缺测，基本只保留轻量 anchor 修正。
	- band1：`coverage_ratio≈0.584`，`gain≈1.012`，修正主要落在真正低于模板期望覆盖的 band1。
- severe 尾段：
	- band0：`coverage_ratio≈1.687`，`gain≈1.073`
	- band1：`coverage_ratio≈0.724`，`gain≈1.093`
- 这与前面的成因拆解一致：expected-coverage 修正确实是在“按模板偏离修”，而不是把静态采样中心偏置错当成动态缺测去整体抬高前段。

### 20.5 当前结论
- high/severe 的前段长期变窄，主因已确认是生成端观测层造成的空间性缺测/稀释，其中距离衰减是最强项，船速后移与高斯采样中心决定受害带位置，坡度缺测不是主因。
- 对应到新 SIG，正确修正方向应是“固定带边界 + expected-coverage debias + 轻量 anchor 托举”，而不是继续做纯幅值后融合补偿。
- 从结果看，这条方向在 high/severe 都显著有效，说明把静态采样模板从动态缺测里分离出来是必要步骤；后续更值得继续优化的是 expected weight 的来源，而不是回到 max-count 参考。

### 20.6 生成端 coverage 基线扫描
- 新增脚本：`src/chapter10_tutorials/scripts/scan_wave_generator_coverage_baseline.py`
- 作用：把 `range decay` 与高斯采样中心做 `2x2` 解耦扫描，直接输出固定带 `coverage_ratio` 随时间的基线图和 CSV。
- 本轮完整输出目录：`/home/ouc/catkin_ws/wave_eval/generator_coverage_scan_20260427`
- 对当前默认模板（高斯中心 `x≈72 m`）得到的固定带期望权重为：`[0.20625, 0.759375, 0.034375]`。

### 20.7 expected weight 自动化
- reconstruction 端现在优先使用三层来源：显式 `sig_local_expected_band_weights` 配置，其次是根据 `/wave_irregular_publisher` 的采样模式和 `sig_local_band_x_min/x_max` 自动推导的模板权重，最后才退化到 local SIG 内部的慢时标在线 band-count 基线。
- 这样仿真场景不再需要手抄常数权重；真实观测场景在尚无实际扫描几何模板时，也能先保留 fixed-band + expected-coverage 结构，用在线学习的“长期几何基线”代替硬编码模板。

### 20.8 range-decay-aware 自动模板与更强 fallback 诊断
- 自动模板权重继续前推一层：不再只按采样分布几何推导，而是把 `/wave_irregular_publisher/obs_range_decay_ref_m` 对应的静态 `range decay` 可见性也并入 expected weight，形成 `sampling_template_range_decay` 来源。
- `/wave/sig_local_band_diagnostics` 新增每带 `effective_expected_weight`、`online_expected_weight` 与 `configured_expected_weight` 三项，后续可直接在线观察 fallback 学到的 expected weight 是否收敛，不必再离线回放 band count。
- 1200 s high/severe 自动模板复跑结果：`high_severe_sig_diagnostic_20260428_081234` 中 local H RMSE 为 high≈0.3132、severe≈0.3998，已接近上一轮手工常数模板 high≈0.3005、severe≈0.3938。
- 无模板输入回退验证中，reconstruction 日志已确认进入 `no_sampling_template; fallback to online band-count baseline` 路径；基于同一批 1200 s 诊断流回放，`sig_local_expected_band_online_window_sec=600` 的 late 段方差已较小，暂不需要先调大到 900 s。

### 20.9 range-decay-aware 模板正式复跑与在线 fallback 观测
- 新一轮正式 1200 s high/severe 自动模板复跑目录：`/home/ouc/catkin_ws/wave_eval/high_severe_sig_diagnostic_20260428_104737`。
- reconstruction 日志确认本轮已切到 `sampling_template_range_decay`，自动模板权重为：`[0.587714, 0.412286, 0.0]`。
- 本轮 local H RMSE 为：high≈0.3116、severe≈0.4040。与上一版自动模板（high≈0.3132、severe≈0.3998）相比，high 略有改善、severe 略有回退；与手工常数模板（high≈0.3005、severe≈0.3938）相比，整体仍未继续逼近，说明仅把静态 `range decay` 并入模板还不够，front/mid band 的长期可见性仍有未建模部分。
- 真正在线 fallback 观测目录：`/home/ouc/catkin_ws/wave_eval/fallback_online_observe_20260428_112856`。该轮通过删除 `/wave_irregular_publisher/*` 模板参数，强制进入 `no_sampling_template; fallback to online band-count baseline` 路径，并持续 720 s 记录新版 `/wave/sig_local_band_diagnostics`。
- online_expected_weight 三带轨迹在这轮 high 工况中的统计为：前三分之一均值约 `[0.4966, 0.4081, 0.0953]`，最后三分之一均值约 `[0.4221, 0.4011, 0.1767]`；最后 60 s 的均值/std 约为 band0 `0.3243/0.0257`、band1 `0.4923/0.0195`、band2 `0.1834/0.0062`。这说明 600 s 后 band2 已较稳，而 band0/band1 仍在慢时标漂移，当前 `600 s` 窗口可用但还未达到“完全静止”的基线状态。

### 20.10 ship-shift 占空模板与在线权重冻结
- 自动模板继续前推：不再只做静态 `range decay` 修正，而是按有限时间窗口对观测密度做时间平均，把 `obs_ship_speed_mps` 造成的 ship-shift 与重建端前向 `x_min/x_max` 观测区裁剪后的长期占空一起并入 expected weight，新的来源名为 `sampling_template_range_decay_ship_duty`。
- 这一步不采用生成端内部的 modulo 回卷，而是按传感器前向观测的物理直觉，在固定时间窗 `sig_local_expected_band_template_time_sec` 上对 source template 向后平移后的可见密度做平均，因此能把“高斯采样中心被船速长期推离前向观测区”的效应写进模板。
- fallback 在线基线新增冻结判据：在最近窗口 `sig_local_expected_band_online_freeze_window_sec` 内，若三带 `online_expected_weight` 的最大标准差不超过 `sig_local_expected_band_online_freeze_std_thresh`，且前后半窗均值最大漂移不超过 `sig_local_expected_band_online_freeze_drift_thresh`，则锁定当前在线权重并把 diagnostics 中的 `online_frozen_flag` 置为 `1`。
- 首轮 1200 s fallback-freeze 复跑曾观察到仅约 12 个样本就进入冻结，随后定位为实现 bug：冻结门控错误地把绝对 epoch 时间 `t_now` 当成学习时长使用，导致 `600 s` 判据被立即满足。
- 现已在 `wave_reconstruction_method_sig_local.py` 中增加 `expected_band_weights_online_start_t`，冻结门控改为基于 `elapsed_sec = t_now - start_t` 判断，避免绝对时间泄漏到收敛逻辑。

### 20.11 freeze 门控修复后的正式复跑
- helper 级烟雾验证先确认了修复方向：构造 200 s 稳定序列时 `expected_band_weights_online_frozen=False`，构造 800 s 稳定序列时才允许 `expected_band_weights_online_frozen=True`，与 `600 s` 冻结窗口预期一致。
- 修复后正式 1200 s high/severe fallback 目录：`/home/ouc/catkin_ws/wave_eval/high_severe_fallback_freeze_eval_20260428_171457`。
- 本轮 two-case 诊断中，`online_frozen_flag` 在 high 与 severe 全程都未切到 `1`；也就是说，在真实 high/severe 观测漂移下，当前 `sig_local_expected_band_online_freeze_window_sec=600`、`sig_local_expected_band_online_freeze_std_thresh=0.03`、`sig_local_expected_band_online_freeze_drift_thresh=0.03` 组合仍不足以判定“已收敛可冻结”。
- 由于没有发生冻结，本轮不存在有效的 pre-freeze/post-freeze 分段 RMSE；全程 fallback RMSE 为 high≈0.3227、severe≈0.4484。此前那组“冻结后 RMSE 改善”的结论应视为由旧 bug 触发的伪结果，不再采用。
- 当前结论应更新为：freeze 机制的时长门控已经修正，但在 high/severe 下阈值偏严或在线权重仍持续慢漂移，短期内不应把 `online_frozen_flag` 当成默认会触发的稳定收敛事件；若后续仍希望启用冻结，需要优先重新扫描 `freeze_window/std/drift` 阈值，而不是继续解读旧批次结果。

### 20.12 freeze 参数扫描（目标：1200 s 内 high/severe 都触发可信冻结）
- 为避免再次直接盲扫长批次，先离线回放 `high_severe_fallback_freeze_eval_20260428_171457` 的 `online_expected_weight` 轨迹，确认 high 工况主要受 `std_thresh` 约束，而 severe 对 `drift_thresh` 也较敏感；据此只挑两组最接近现有阈值的候选做正式复跑。
- 候选 A：`freeze_window=240 s`、`std_thresh=0.05`、`drift_thresh=0.03`，输出目录：`/home/ouc/catkin_ws/wave_eval/high_severe_fallback_freeze_eval_scanA_20260428_183442`。
- 候选 A 结果：high 在约 `613.1 s` 首次冻结，冻结后 533 个样本、post-freeze RMSE≈`0.3046`，优于冻结前的 pre-freeze RMSE≈`0.3355`；但 severe 在这组参数下仍未触发冻结，说明仅放宽 `std_thresh` 仍不足以覆盖 severe 的慢漂移。
- 候选 B：`freeze_window=180 s`、`std_thresh=0.05`、`drift_thresh=0.04`，输出目录：`/home/ouc/catkin_ws/wave_eval/high_severe_fallback_freeze_eval_scanB_20260428_193604`。
- 候选 B 结果：high 在约 `613.2 s` 首次冻结，severe 在约 `616.6 s` 首次冻结，均明显晚于 `600 s` 在线学习门槛，因此可视为“可信冻结”而非早冻伪像。
- 候选 B 的分段 RMSE 为：high pre-freeze≈`0.3355`、post-freeze≈`0.3046`、all≈`0.3209`；severe pre-freeze≈`0.4385`、post-freeze≈`0.4452`、all≈`0.4417`。这说明该组参数已经满足“两个工况都能冻结”的运行目标，但冻结对 high 有利、对 severe 略有副作用，当前还不能把它直接视为统一最优参数。
- 本轮扫描后的实用结论是：`180/0.05/0.04` 可作为“保证 1200 s 内 high/severe 都能触发冻结”的工作基线；如果下一步目标转为“冻结后 RMSE 同时改善”，应优先围绕这组继续做局部微调，例如固定 `std_thresh=0.05`，只细扫 `drift_thresh=0.035~0.045` 或 `freeze_window=180~240 s`。

### 20.13 自动解冻重学状态机
- 为适配真实海况下观测几何与采样分布可能缓慢变化的场景，fallback 在线 expected weight 不再是单向“冻结后永久锁死”，而是改成“冻结/解冻/重学”状态机。
- 新机制在冻结态下仍持续观察近期 band-count 分布；若最近 `sig_local_expected_band_online_unfreeze_window_sec` 时间窗内的均值相对冻结权重发生持续漂移，且最大带间偏差超过 `sig_local_expected_band_online_unfreeze_drift_thresh`，就自动解冻并清空冻结值，恢复在线学习。
- helper 级验证结果：稳定段输入先在约第 `60` 个 10 s 步进入冻结，输入分布突变后约在第 `71` 步自动解冻；随后在新的稳定段约第 `131` 步再次冻结，说明“先冻结、再解冻、再重学并重新冻结”的最小状态机闭环已经成立。
- 本轮实现只扩展了在线 fallback 状态机，没有改动 fixed-band + expected-coverage 主体修正公式，因此后续若要正式评估 real-data 或 no-template 路径，只需围绕新增的 `unfreeze_window` / `unfreeze_drift` 两个阈值做针对性扫描。

### 20.14 scanB 基线下的 no-template 解冻观测
- 采用当前 freeze 工作基线 `freeze_window/std/drift = 180/0.05/0.04`，并使用默认解冻参数 `unfreeze_window=180 s`、`unfreeze_drift=0.06`，重新执行 no-template 1200 s high/severe 长窗：`/home/ouc/catkin_ws/wave_eval/high_severe_fallback_freeze_eval_scanB_thaw_20260428_220130`。
- reconstruction 日志确认两条 case 都走了 `sig_local expected band weights source=no_sampling_template; fallback to online band-count baseline` 路径，没有误用生成端模板。
- diagnostics 时序显示，两条 case 都出现了明确的二次切换：high 在约 `613.1 s` 发生 `0 -> 1`，又在约 `617.5 s` 发生 `1 -> 0`；severe 在约 `639.2 s` 发生 `0 -> 1`，又在约 `640.4 s` 发生 `1 -> 0`。
- 也就是说，当前 scanB 冻结基线加默认解冻阈值时，真实时序里已经能观测到“冻结后再解冻”的闭环，但冻结持续时间很短：high 仅维持约 `4.3 s`，severe 仅维持约 `1.1 s`，更像是阈值交界处的短暂锁定/回退，而不是长时间稳态冻结。
- 分段 RMSE 也支持这一点：high 在短冻结段前/中/后约为 `0.3354 / 0.3199 / 0.3024`，severe 约为 `0.4426 / 0.4410 / 0.4542`。由于冻结段只覆盖 `4` 个 high 样本和 `3` 个 severe 样本，这一段 RMSE 统计意义有限，当前主要结论应放在“二次切换已出现，但存在明显抖动”。
- 本轮结论：自动解冻机制在真实 no-template 长窗里已经被实际触发，但当前 `freeze=180/0.05/0.04` 与 `unfreeze=180/0.06` 的组合 hysteresis 仍偏弱。若目标是获得更稳定的冻结保持时长，下一步应优先增大 freeze/unfreeze 之间的滞回带，例如抬高 `unfreeze_drift_thresh` 或延长 `unfreeze_window_sec`，而不是继续降低 freeze 门槛。

### 12.10 SIG 双口径对照方案（建议后续固定执行）

为区分“算法本身低估”与“真值口径不一致”，建议每次都做两份对照：

| 方案 | `eval_mode` | `est_topic` | `sig_truth_mode` | 目的 |
|---|---|---|---|---|
| A. 基线 | `sig` | `/wave/params_sig` | `spectral` | 保持当前主线口径，观察 SIG 输出相对谱真值的偏差量级。 |
| B. 口径对齐 | `sig` | `/wave/params_sig` | `h13` | 把生成端真值切到时域 H1/3，检查误差是否明显收敛。 |

两份结果的解读方式如下：

- 如果 A 的误差明显大、B 的误差显著收敛，说明主问题是口径不一致，而不是评估节点或话题链路错误。
- 如果 A 和 B 都大，说明 SIG 估计本身偏低，需要继续检查 `sig_top_fraction`、窗口长度、探针/帧统计策略，或者考虑改用 `ZC/FFT` 作为主比较口径。
- 如果只有高海况下 A/B 差异显著，说明问题带有明显的海况依赖性，通常是 SIG 统计策略对高幅值场景不够稳健。

建议的执行方式：

```bash
cd /home/ouc/catkin_ws
source .venv/bin/activate
source devel/setup.bash

# 方案 A：保留 spectral 真值
roslaunch chapter10_tutorials wave_reconstruction_eval.launch \
	eval_mode:=sig \
	est_topic:=/wave/params_sig \
	eval_sig_truth_mode:=spectral

# 方案 B：改为 h13 真值
roslaunch chapter10_tutorials wave_reconstruction_eval.launch \
	eval_mode:=sig \
	est_topic:=/wave/params_sig \
	eval_sig_truth_mode:=h13
```

记录结果时建议至少保留以下字段：

- `h_mean`、`h_rmse`、`h_med`、`pass_rate`
- `samples.csv` 中 `h_err_m` 的正负比例
- `recon.log` 中 `Hs_sig` 的最终稳定值
- `gen.log` 中生成端真值的类型说明，确认是 spectral 还是 H1/3

### 12.11 同批数据并排判读建议

如果要进一步确认“高海况先饱和”的来源，建议在同一批数据上按下面方式并排跑两组评估：

| 组别 | `eval_mode` | `est_topic` | `sig_truth_mode` | 判读重点 |
|---|---|---|---|---|
| 组 1 | `sig` | `/wave/params_sig` | `spectral` | 保持当前主线口径，观察 SIG 相对谱真值的偏差是否随海况放大。 |
| 组 2 | `sig` | `/wave/params_sig` | `h13` | 将生成端真值切到时域 H1/3，检查误差是否明显收敛。 |

并排对照时，建议同时把以下三路话题按同一时间窗口导出并对齐：

- `/wave/params`：重建端 FFT/主重建结果，用来观察基础重建是否先进入饱和。
- `/wave/params_sig`：SIG 通道，用来观察有义波高估计是否先饱和。
- `/wave/params_zc`：零交叉通道，用来观察 H1/3、Hm0、Tp 的变化趋势。

对齐方式建议以同一 `stamp` 窗口为准，只比较同时刻或近邻时刻的数据，不要把不同节流周期的点直接拼接成单序列。这样可以区分三类问题：

- 如果 `/wave/params_sig` 先压平，而 `/wave/params` 和 `/wave/params_zc` 仍继续变化，说明 SIG 自身先饱和。
- 如果三路都在高海况下同步压平，说明更可能是输入点云、网格填充率或重建窗口整体先到极限。
- 如果只有某一路明显异常，而另外两路稳定，通常是那一路的发布门限、索引配置或同步口径有问题。

`pass_rate` 的判读建议只作为辅助信息。为了避免通过率把趋势图淹没，可在可视化阶段临时把阈值放宽到 10%~15%，只用于看曲线形状和饱和点，不要把这个放宽阈值当成正式验收标准。正式判定时仍应回到原始阈值，保持可比性。

### 12.12 本次离线对照结果（20260413_094849）

在现有四工况数据上，把 SIG 真值从 spectral 切到 H1/3 后，误差确实略有收敛，但没有消失，仍然保持系统性负偏：

| 工况 | spectral 真值 Hs | H1/3 真值 Hs | spectral mean err (m) | H1/3 mean err (m) | spectral RMSE (m) | H1/3 RMSE (m) |
|---|---:|---:|---:|---:|---:|---:|
| low | 0.468188 | 0.457770 | -0.112649 | -0.102230 | 0.115062 | 0.104884 |
| mid | 0.903327 | 0.886962 | -0.322902 | -0.306537 | 0.331782 | 0.315877 |
| high | 1.447757 | 1.366630 | -0.727206 | -0.646080 | 0.732771 | 0.652336 |
| severe | 1.877019 | 1.791850 | -1.009373 | -0.924204 | 1.018461 | 0.934120 |

这组结果说明：

- H1/3 口径能把误差稍微拉回一些，但不足以解释高海况下的大误差。
- 随海况升高，负偏差仍然持续增大，说明 SIG 通道本身在高海况下存在更明显的低估。
- 另外，FFT 与 ZC 在高海况末段的稳定值大约分别落在 0.47~0.52 m 和 0.40~0.41 m，ZC 明显比 FFT 更早进入下限平台。

### 12.13 谱峰周期误差深度分析（20260413_094849）

这轮周期误差不是单向偏差，而是 FFT 偏短、ZC 先偏长后偏短的混合问题。

#### 12.13.1 生成端 Tp 真值

生成端的 `Tp` 不是“所有分量的平均周期”，而是按能量峰值分量取值，也就是主能量波的周期：

| 工况 | 主能量分量周期 Tp_truth (s) |
|---|---:|
| low | 5.5 |
| mid | 8.0 |
| high | 10.0 |
| severe | 11.8 |

#### 12.13.2 FFT 周期为什么明显偏短

FFT 侧末段稳定值与真值对比为：

| 工况 | FFT Tp (s) | 误差 (s) | 相对误差 |
|---|---:|---:|---:|
| low | 4.35 | -1.15 | -20.9% |
| mid | 4.35 | -3.65 | -45.6% |
| high | 3.86 | -6.14 | -61.4% |
| severe | 3.86 | -7.94 | -67.3% |

主要原因有三点：

- FFT 是在单帧二维快照上找最强空间峰，再通过深水色散把空间波数换成周期，它不是时域谱峰估计，因此不应再作为周期主口径。
- 这批数据是多分量叠加海面，有限空间窗口下短波峰更容易形成尖锐、集中的频域峰，导致主峰被短周期分量“抢走”。
- `analyze_wave()` 里的主峰搜索还会受网格分辨率、低通、裁剪和旋转残差影响，真值越大、谱越复杂，这种偏短越明显。

所以 FFT 的问题不是“随机抖动”，而是“选峰逻辑 + 有限窗口 + 多分量海况”共同造成的系统性短周期偏置。

#### 12.13.3 ZC 周期为什么先偏长、再转为偏短

ZC 侧末段稳定值与真值对比为：

| 工况 | ZC Tp_spec (s) | 误差 (s) | 相对误差 |
|---|---:|---:|---:|
| low | 7.93 | +2.43 | +44.2% |
| mid | 8.73 | +0.73 | +9.1% |
| high | 9.31 | -0.69 | -6.9% |
| severe | 10.26 | -1.54 | -13.1% |

ZC 的核心逻辑在 [wave_reconstruction_method_zc.py](src/wave_reconstruction_method_zc.py#L368) 之后：

- 先对时间序列做平滑，再找零上跨点。
- 用零上跨之间的间隔求平均周期。
- 再乘一个固定系数 `zc_tp_mean_coeff`，默认 1.2。

但在本轮口径修正后，以上 ZC 周期仅作为内部对照量；正式发布到 `/wave/params_zc` 的周期字段已经切换为 `Tp_spec`，也就是同一条探针时序的谱峰周期。

这会带来两个偏差源：

- 低/中海况下，固定系数 1.2 偏大，容易把周期抬高。
- 高/恶劣海况下，零上跨间隔会被多分量混合、窗口截断、探针融合和最小波数门槛重新塑形，平均间隔开始被短波和局部波群拉短，因此结果又会转成偏短。

也就是说，ZC 不是“纯粹错大了”，而是一个会随海况分布变化而翻转偏差方向的估计器。

#### 12.13.4 为什么这和波高大误差是同一类问题

波高与周期虽然是不同指标，但在这轮数据里它们的失真方向是关联的：

- FFT 先在空间域选到了偏短的主峰，说明重建面已经更偏向高频短波。
- ZC 则在时间域上被多分量波群和固定系数拉偏，说明代表性水位序列并没有稳定跟住主能量分量。
- SIG 波高本身又明显低估，所以这轮并不是“只有 H 不准”，而是“空间峰、时间峰和幅值统计都在不同程度上偏离主能量分量”。

因此，这轮误差大不是单点失败，而是三个口径同时在高海况下失真：

- 幅值口径：SIG 偏低。
- 空间口径：FFT 选峰偏短。
- 时间口径：ZC 受固定系数和波群混合影响，偏差方向随海况翻转。

### 12.14 评估模式升级建议（双口径并行 + 周期入统）

本轮分析后，评估链路建议拆成两条独立批次：

1. SIG 双口径并行批次：保持生成端与重建端不变，只让评估器同时跑两份口径。
	- 方案 A：`sig_truth_mode:=spectral`
	- 方案 B：`sig_truth_mode:=h13`
	- 输出会分别落到 `spectral/` 与 `h13/` 子目录，避免 topic 和文件名冲突。

2. 周期正式入统批次：单独启用 `period_compare_enable`，让 `Tp` 进入 `stats.csv` 和 `summary.csv`，不再只依赖汇总图目测。
	- 评估目标建议直接切到 `/wave/params_zc`，并用 `sig_est_period_index:=1` 读取 `Tp_spec`。
	- 这样可以同时保留 `H1/3` 和 `Tp_spec` 两条正式统计口径。

新增脚本：

```bash
cd /home/ouc/catkin_ws
source .venv/bin/activate
source devel/setup.bash

# 双口径并行：sig+spectrum vs sig+h13
./src/chapter10_tutorials/scripts/run_wave_4sea_30min_eval_dual_sig.sh 1200 false

# 周期正式入统：把 Tp_spec 纳入 stats
./src/chapter10_tutorials/scripts/run_wave_4sea_30min_period_eval.sh 1200 false
```

新的 summary 已补充 `t_mean/t_rmse/t_med` 字段，后续可以直接做四工况周期对比。

### 12.15 波浪参数详细计算原理（Hs / Tp / 浪向 / 融合）

本节把当前工程里用到的波浪参数计算口径统一说明，方便后续对照代码、图表和 CSV。

#### 12.15.1 总体计算流程

1. 生成端按已知分量构造海面：`eta(x,y,t)=Σ A_i cos(k_i·r - ω_i t + φ_i)`。
2. 重建端从点云得到二维波面，再分别走 FFT、SIG、ZC 等分支计算波高、周期、浪向。
3. ZC 分支对多个探针结果做稳健融合，输出 `/wave/params_zc`。
4. 评估端根据 `eval_mode`、`est_topic`、`sig_truth_mode` 选择比较口径；若要正式比较周期，需要开启 `period_compare_enable`。

#### 12.15.2 有义波高 Hs 的计算原理

1. 生成端真值 Hs：
	- 每个分量能量取 `E_i = 0.5 A_i^2`。
	- 总零阶矩 `m0 = ΣE_i`。
	- `Hs_gen = 4√m0`。
	- 同时也保留时域口径的 `H1/3`，作为和 SIG / ZC 的对照。

2. FFT 重建 Hs：
	- 先把网格波面去均值，必要时做平面去趋势和分位裁剪。
	- 在频域中用 `|F|^2` 估计谱能量，取 `m0 = Σ|F_lp|^2 / N^2`。
	- `Hs_fft = 4√m0`。

3. ZC 重建 Hs：
	- 每个探针先做平滑、去均值、零上跨识别。
	- 用零上跨之间的波高序列取最大三分之一均值，得到 `Hs_h13`。
	- 对多个探针再做融合，发布到 `/wave/params_zc`。

#### 12.15.3 谱峰周期 Tp 的计算原理

1. 生成端真值 Tp：
	- 不是所有分量的平均周期，而是按能量最大的分量取周期，也就是主能量波周期。

2. FFT 周期 Tp：
	- 在二维波面上找主峰波数 `k`，再用深水色散换成周期。
	- 若 `k` 以 cycles/m 表示，则先转为 `k_rad = 2πk`。
	- 用 `ω = √(g k_rad)`，再得 `Tp = 2π / ω`。
	- 因此 FFT 周期本质上是“空间快照主峰 → 色散换算”的周期，不是时域谱峰。

3. ZC 周期 Tp_spec：
	- 对单个探针时间序列做可选中值平滑，然后去均值。
	- 对去均值序列做零上跨识别，先得到零上跨间隔的周期集合。
	- 同时在频带 `[1/max_period, 1/min_period]` 内做谱峰搜索，得到谱峰周期 `Tp_spec`。
	- 若谱峰搜索失败，则回退到 `Tp_zc = zc_tp_mean_coeff × mean(零上跨周期)`。
	- 当前外部主口径发布使用 `Tp_spec`，`Tp_zc` 只作为内部对照量。

#### 12.15.4 浪向 Dir 的计算原理

1. 生成端浪向：
	- 每个分量也有能量权重 `E_i`。
	- 将方向角转换为单位圆上的向量，再按能量加权求和：
	  - `C = Σ E_i cos(θ_i)`
	  - `S = Σ E_i sin(θ_i)`
	- `Dir_gen = atan2(S, C)`。
	- 这相当于能量加权的圆统计平均方向，而不是简单算术平均角度。

2. FFT 重建浪向：
	- 在二维频谱中找到主峰 `(k_x, k_y)`。
	- 用 `Dir_fft = atan2(k_y, k_x)` 作为主传播方向。
	- 若启用能量加权质心，则会在主峰附近做质心修正，以降低单点噪声峰影响。

#### 12.15.5 ZC 探针融合方式

ZC 不是只算一个探针，而是先对多个探针分别计算，再做稳健融合：

1. 探针筛选：
	- 先对每个探针计算 `Hs_h13 / Tp_zc / Tp_spec / Hm0_spec / n_waves`。
	- 只保留满足 `n_waves >= min_waves` 的探针参与融合。
	- `min_waves` 还可以根据海况与窗口长度自适应调整。

2. 融合策略：
	- 若有效探针足够且探针间离散度较小，用加权平均。
	- 若离散度中等，用截尾均值。
	- 否则退回中位数。
	- 权重默认按 `samples × n_waves` 计算，代表样本更充分、波数更多的探针权重更高。

3. 周期融合：
	- `Tp_spec` 的融合方式与 `Hs_h13 / Hm0_spec / n_waves` 一致。
	- 当前 `/wave/params_zc` 发布格式为 `[Hs_h13_m, Tp_spec_s, Hm0_spec_m, n_waves, valid_probes]`。

#### 12.15.6 推荐的正式评估口径

1. 只看波高时：
	- `eval_mode:=sig`
	- `est_topic:=/wave/params_sig`
	- `sig_truth_mode:=spectral` 或 `h13`

2. 需要把周期正式纳入 stats 时：
	- `eval_mode:=sig`
	- `est_topic:=/wave/params_zc`
	- `sig_truth_mode:=h13`
	- `sig_est_height_mode:=h13`
	- `sig_est_period_index:=1`
	- `period_compare_enable:=true`

3. 双口径并行对比时：
	- 同一批数据下同时跑 `sig_truth_mode:=spectral` 与 `sig_truth_mode:=h13`。
	- 只比较同一时间窗口内的输出，不要把不同节流周期的点直接拼接。

这样写的好处是：以后看 README 就能直接知道 Hs、Tp、浪向分别从哪里来、怎么算、怎么融合、又该用什么评估口径。

### 12.16 正式周期入统实验结果（20260419_012132）

本轮使用已经切换到“ZC 发布 `Tp_spec` 主口径 + 多探针平均功率谱取峰 + `zc_window_sec=900s`”的版本，按正式四工况批处理完整执行了一轮 `period_eval`。

#### 12.16.1 执行记录

| 字段 | 内容 |
|---|---|
| 执行时间 | 2026-04-19 01:21:32 ~ 02:42:30 |
| 脚本 | `src/chapter10_tutorials/scripts/run_wave_4sea_30min_period_eval.sh` |
| 每工况时长 | 1200 s（20 min） |
| RViz | false |
| 输出根目录 | `/home/ouc/catkin_ws/wave_eval/four_sea_states_period_20260419_012132` |
| summary.csv | `/home/ouc/catkin_ws/wave_eval/four_sea_states_period_20260419_012132/summary.csv` |
| latest 标记 | `/home/ouc/catkin_ws/wave_eval/four_sea_states_latest/latest_period_run.txt` |

执行命令：

```bash
cd /home/ouc/catkin_ws
source .venv/bin/activate
source devel/setup.bash

./src/chapter10_tutorials/scripts/run_wave_4sea_30min_period_eval.sh 1200 false
```

#### 12.16.2 summary.csv 摘录

| 工况 | stats_rows | H RMSE (m) | T RMSE (s) | pass_rate |
|---|---:|---:|---:|---:|
| low | 1061 | 0.163041 | 8.797265 | 0.037992 |
| mid | 1032 | 0.204874 | 0.030447 | 0.074932 |
| high | 1021 | 0.282072 | 0.007583 | 0.151685 |
| severe | 1031 | 0.277436 | 0.635897 | 0.056241 |

说明：

- `summary.csv` 中的 `t_mean / t_rmse / t_med` 是“周期误差统计”，不是重建周期本身。
- 本轮评估口径是 `est_topic:=/wave/params_zc`，其中周期字段读取的是已发布的 `Tp_spec`。

#### 12.16.3 末段融合结果对照

下表使用各工况 `*_period_zc_probe.csv` 末行，直接读取最终融合后的 `Tp_zc` 与 `Tp_spec`：

| 工况 | Tp_truth (s) | fused Tp_zc (s) | fused Tp_spec (s) | Tp_spec 误差 (s) | valid_probes | n_waves |
|---|---:|---:|---:|---:|---:|---:|
| low | 5.5 | 13.357467 | 14.286274 | +8.786274 | 5 | 79 |
| mid | 8.0 | 11.042258 | 8.033545 | +0.033545 | 5 | 98 |
| high | 10.0 | 11.802806 | 10.000978 | +0.000978 | 5 | 91 |
| severe | 11.8 | 12.867950 | 11.839796 | +0.039796 | 5 | 83 |

从这组结果可以直接看出：

- `Tp_zc` 在四个工况里都系统性偏长，不适合作为正式对外周期主口径。
- `Tp_spec` 在 mid / high / severe 三个工况已经明显优于 `Tp_zc`，其中 high 基本贴住真值，mid 与 severe 也只剩很小残差。
- low 工况虽然已经形成稳定有效波列，但 `Tp_spec` 仍然锁在约 14.29 s，说明问题已经从“窗口太短导致无值”转成了“低海况多分量下主峰选错”。

#### 12.16.4 本轮结果分析

1. `zc_window_sec=900s` 是有效的，但它解决的是“可用性”问题，不是“low 海况选峰正确性”问题。
	- quick 3 分钟诊断时，`fused_tp_zc_s` / `fused_tp_spec_s` 长时间为 `nan`。
	- 本轮 20 分钟正式实验里，四个工况末段都达到 `valid_probes=5`，low 也累计到了 `n_waves=79`，说明长窗口已经足够让 ZC 侧稳定出值。

2. 多探针平均功率谱取峰显著改善了 mid / high / severe 的 `Tp_spec`。
	- mid 末段 `Tp_spec=8.033545s`，相对真值 8.0 s 的误差约为 +0.03 s。
	- high 末段 `Tp_spec=10.000978s`，几乎与真值 10.0 s 重合。
	- severe 末段 `Tp_spec=11.839796s`，相对真值 11.8 s 的误差约为 +0.04 s。
	- 这说明把 ZC 正式发布周期切到 `Tp_spec` 是对的，当前主口径已经基本跑通。

3. low 海况仍然存在明显失效，而且失效模式很清晰。
	- low 的 `T RMSE=8.797265s`，与 `*_samples.csv` 末段 `t_err≈+8.80s` 一致。
	- 同时 low 的 `Tp_zc≈13.36s`、`Tp_spec≈14.29s`，两条周期口径都一起偏长，不是单独某一个融合器坏掉。
	- 结合 low 生成端本身由 `4.4 / 5.0 / 5.5 / 6.1 / 6.7 s` 多个接近周期叠加而成，这更像是长窗口下低频包络或长波群占优，导致平均谱峰落到了错误的更长周期，而不是“没采够样本”。

4. 波高口径仍保持系统性低估，但本轮重点已经从“周期无值”推进到“周期 low 工况误选峰”。
	- `H RMSE` 从 low 到 high 依次为 `0.163 -> 0.205 -> 0.282 m`，severe 仍在 `0.277 m` 高位。
	- 各工况 `samples.csv` 末段 `h_err_m` 均为负值，说明 `/wave/params_zc` 发布的 H1/3 仍低于生成端 H1/3 真值。
	- 但周期侧已经不再是“全面失真”，而是收敛为“low 工况特殊失败、其余海况基本正确”。

#### 12.16.5 本轮结论

- 结论 1：ZC 对外周期主口径继续保持 `Tp_spec`，不要退回 `Tp_zc`。
- 结论 2：`zc_window_sec=900s` 应保留。它对 low 海况是必要条件，否则连稳定周期值都难以形成。
- 结论 3：当前剩余的主问题已经收敛到 low 海况的谱峰选错，而不是 mid / high / severe 的整体周期能力不足。
- 结论 4：下一步若继续优化，应优先针对 low 海况增加谱峰稳定约束，例如限制过长周期候选、引入主峰连续性约束，或对多探针平均谱做更严格的频带/峰宽筛选。

### 12.17 low 海况谱峰稳定约束复验（20260419_090505）

针对 12.16 暴露出的 low 海况 `Tp_spec` 错选长周期问题，在 `wave_reconstruction_method_zc.py` 中增加了一版“多探针平均谱局部峰候选 + 历史主峰连续性约束”，随后单独跑了一轮 low-only 正式验证。

#### 12.17.1 代码改动点

- 文件：`src/chapter10_tutorials/src/wave_reconstruction_method_zc.py`
- 改动：
	- 不再对多探针平均功率谱直接无条件取全带 `argmax`。
	- 先提取频带内局部谱峰候选，再结合历史 `Tp_spec` 中值做连续性打分。
	- 只有当候选峰能量/显著性足够时，才允许远离历史主峰的跃迁。
- 目的：抑制 low 海况里与真实 5.5 s 主峰竞争的错误长周期峰。

#### 12.17.2 执行记录

| 字段 | 内容 |
|---|---|
| 执行时间 | 2026-04-19 09:05:05 ~ 09:25:12 |
| 脚本 | `src/chapter10_tutorials/scripts/run_wave_low_period_eval.sh` |
| 每工况时长 | 1200 s（20 min） |
| 输出目录 | `/home/ouc/catkin_ws/wave_eval/low_period_eval_20260419_090505` |

执行命令：

```bash
cd /home/ouc/catkin_ws
source .venv/bin/activate
source devel/setup.bash

bash ./src/chapter10_tutorials/scripts/run_wave_low_period_eval.sh 1200 false 15327
```

#### 12.17.3 改前后对比

下表把“改前正式四工况中的 low”与“改后 low-only 复验”直接并排：

| 指标 | 改前 low 正式批次 | 改后 low-only 复验 |
|---|---:|---:|
| 末段 fused `Tp_spec` (s) | 14.286274 | 5.485324 |
| 末段 fused `Tp_zc` (s) | 13.357467 | 10.789844 |
| `T RMSE` (s) | 8.797265 | 0.006836 |
| `T mean err` (s) | 8.797261 | 0.002828 |
| `H RMSE` (m) | 0.163041 | 0.140696 |
| `pass_rate` | 0.037992 | 0.077437 |
| `Tp_spec` regime switch 次数 | 124 | 1 |

低海况末段 `zc_probe.csv` 新结果显示：

- `fused_tp_spec_s` 稳定在 `5.485 ~ 5.493 s`。
- `fused_tp_zc_s` 仍然偏长，约 `10.67 ~ 10.79 s`。
- `valid_probes=5`，`n_waves≈94`，说明这次不是靠放宽门限“碰巧过线”，而是在完整长窗口下稳定收敛到了正确谱峰。

#### 12.17.4 细分排查结论

本轮 low 工况误选的主因，更接近“主峰连续性缺失”，而不是“频带上界设置错误”。

1. 不是 `zc_max_period` 上界本身导致的。
	- 当前 `zc_max_period=20s`，错误峰落在约 `14.28s`，并没有贴住 `20s` 边界。
	- 用 low 海况生成分量离线合成理想时序，在同样的 `[2s, 20s]` 频带内做谱峰搜索时，`180~900s` 各窗口都稳定选到 `5.45~5.49s`，没有自然跳到 `14s`。
	- 这说明“频带过宽”不是首因；真正的问题来自重建探针序列中的附加低频峰，而不是生成端真值本身。

2. 存在竞争长周期峰，但它更像扰动源，不是最终根因。
	- 改前 low 工况 `Tp_spec` 在早期会在 `5.44~5.58s` 与 `13.99~14.72s` 间来回切换。
	- 这说明平均谱里确实同时存在“正确短周期峰”和“错误长周期峰”。
	- 后期随着长窗口累积，错误长峰略占上风，于是无约束的 `argmax` 长时间锁到了 `14.28s`。

3. 决定性问题是缺少主峰连续性约束。
	- 改前 `Tp_spec` regime switch 次数达到 `124`，说明系统在两个候选峰之间频繁翻转。
	- 加入历史连续性约束后，switch 次数降到 `1`，而且从首次 finite 值开始就稳定保持在正确的 `5.5s` 附近。
	- 同时 `T RMSE` 从 `8.80s` 直接降到 `0.0068s`，说明主问题不是“峰宽判别能力不足”，而是“在竞争峰并存时没有稳健地延续主峰”。

综合判断如下：

- 误选源头：重建探针序列里存在额外低频竞争峰。
- 主要失效机制：无连续性约束的全带 `argmax` 被竞争峰反复劫持。
- 非主因：频带上界本身。
- 次要现象：`Tp_zc` 仍明显偏长，说明零上跨均值周期依旧不适合作为 low 海况正式主口径。

#### 12.17.5 本轮结论

- 结论 1：这版“局部峰候选 + 历史连续性”约束已经有效修复 low 海况 `Tp_spec` 误选问题。
- 结论 2：low 工况周期主口径现在可以继续保持 `Tp_spec`，不需要临时退回 `Tp_zc`。
- 结论 3：后续若还要继续增强鲁棒性，优先顺序应为：
	1. 保留当前连续性约束；
	2. 再考虑对长周期竞争峰增加局部 prominence / 峰宽判别；
	3. 最后才考虑是否需要收窄 `zc_max_period` 这类硬频带裁剪。

### 12.18 四工况正式复验与 `Tp_zc` 后续结论（20260419_094506）

在完成 12.17 的 low 海况专项修正后，又用同一版代码重新跑了一轮四工况正式 `period_eval`，目标是确认这版 `Tp_spec` 稳定约束不会把 mid / high / severe 带坏。

#### 12.18.1 执行记录

| 字段 | 内容 |
|---|---|
| 执行时间 | 2026-04-19 09:45:06 ~ 11:05:06 |
| 脚本 | `src/chapter10_tutorials/scripts/run_wave_4sea_30min_period_eval.sh` |
| 每工况时长 | 1200 s（20 min） |
| 输出目录 | `/home/ouc/catkin_ws/wave_eval/four_sea_states_period_20260419_094506` |
| summary.csv | `/home/ouc/catkin_ws/wave_eval/four_sea_states_period_20260419_094506/summary.csv` |

#### 12.18.2 summary.csv 摘录

| 工况 | stats_rows | H RMSE (m) | T RMSE (s) | pass_rate |
|---|---:|---:|---:|---:|
| low | 991 | 0.173462 | 0.009629 | 0.080000 |
| mid | 1034 | 0.406957 | 0.027036 | 0.071869 |
| high | 1011 | 0.197893 | 0.007717 | 0.129032 |
| severe | 1031 | 0.182403 | 0.638751 | 0.067961 |

这轮结果说明：

- `Tp_spec` 稳定约束在 low / mid / high 三个工况都工作正常，周期误差分别收敛到约 `0.01 s / 0.03 s / 0.008 s`。
- severe 仍然保持约 `0.64 s` 的周期 RMSE，说明它没有被新约束带坏，但当前高海况长周期误差也还没有被进一步压缩。
- 因此可以认为“多探针局部峰候选 + 历史连续性”这条 `Tp_spec` 主口径修正已经通过四工况正式复验。

#### 12.18.3 关于 `Tp_zc` 的后续结论

本轮还继续尝试了 low 海况 `Tp_zc` 偏长的修正，但最终没有把实验性改动保留在代码中。

尝试情况如下：

1. 做过基于零上跨周期分簇/稳健聚合的 `Tp_zc` 试验。
2. 做过把 `Tp_zc` 从均值改为中位数的试验。

结论是：

- 这些试验虽然一度把 `Tp_zc` 从约 `10.7 s` 压到约 `8.1 s`，但会通过当前探针筛选/门控链路间接反向污染 `Tp_spec`，导致 low 海况 `Tp_spec` 又重新跳回约 `14.29 s`。
- 因此这些 `Tp_zc` 修正方案目前都不能安全合并。
- 最终代码已回退到“`Tp_spec` 稳定约束保留、`Tp_zc` 仍为原始内部对照量”的已验证稳定版本。

#### 12.18.4 当前可采纳结论

- 结论 1：`Tp_spec` 稳定约束已通过 low / mid / high / severe 正式批次验证，可继续作为 ZC 对外周期主口径。
- 结论 2：`Tp_zc` 当前仍然只适合作为内部诊断量，不适合作为正式主口径或回退口径。
- 结论 3：后续若继续优化 `Tp_zc`，必须在不影响 `Tp_spec` 门控和探针筛选链路的前提下单独设计，不能再直接改动当前共享的单探针周期统计基准。

### 12.19 常规四工况复跑对比（20260419_174450 vs 20260418_112455）

按 `four_sea_states_20260418_112455` 的同配置，又复跑了一轮常规四工况批次，用来回答一个更具体的问题：当前这版“`Tp_spec` 稳定约束 + `zc_window_sec=900s`”在把周期修准之后，是否牺牲了有义波高主线指标。

#### 12.19.1 执行记录

| 字段 | old 批次 | new 批次 |
|---|---|---|
| 脚本 | `src/chapter10_tutorials/scripts/run_wave_4sea_30min_eval.sh` | `src/chapter10_tutorials/scripts/run_wave_4sea_30min_eval.sh` |
| 每工况时长 | 1200 s（20 min） | 1200 s（20 min） |
| RViz | false | false |
| 输出目录 | `/home/ouc/catkin_ws/wave_eval/four_sea_states_20260418_112455` | `/home/ouc/catkin_ws/wave_eval/four_sea_states_20260419_174450` |
| summary.csv | `/home/ouc/catkin_ws/wave_eval/four_sea_states_20260418_112455/summary.csv` | `/home/ouc/catkin_ws/wave_eval/four_sea_states_20260419_174450/summary.csv` |

两轮共同点：

- 四个海况的生成端分量完全一致。
- 评估口径完全一致：`eval_mode=sig`、`est_topic=/wave/params_sig`、`sig_truth_mode=spectral`。
- 都是不含周期正式入统的“常规 eval”批次，因此 `summary.csv` 中 `t_*` 字段都为 `0`。

两轮已知差异：

- 新批次的重建端上下文中已经明确记录 `zc_window_sec=900.0`；旧批次 context 中该项尚未下沉到记录字段。
- 新批次运行时的 ZC 诊断 CSV 已包含 `fused_tp_zc_s`、`fused_tp_spec_s` 两列，说明代码状态已经是 12.17/12.18 验证过的新版。

#### 12.19.2 `summary.csv` 逐项对比

| 工况 | old rows | new rows | rows 变化 | old H RMSE (m) | new H RMSE (m) | H RMSE 变化 | old pass_rate | new pass_rate | pass_rate 变化 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| low | 1202 | 985 | -217 | 0.120211 | 0.120273 | +0.000062 | 0.005882 | 0.008621 | +0.002739 |
| mid | 1198 | 1017 | -181 | 0.364003 | 0.371792 | +0.007789 | 0.018007 | 0.017812 | -0.000195 |
| high | 1202 | 967 | -235 | 0.758786 | 0.763268 | +0.004482 | 0.000000 | 0.000000 | 0.000000 |
| severe | 1202 | 1003 | -199 | 1.072149 | 1.080285 | +0.008136 | 0.000000 | 0.000000 | 0.000000 |

按批处理脚本当前实现，`summary.csv` 不是对整份 `samples.csv` 重新统计，而是直接读取每个工况 `stats.csv` 的最后一行作为最终结果。因此这张表代表的是“本工况结束时最后一帧滚动统计值”，不是原始样本全量重算值。

从这个正式汇总口径看：

- low 基本持平，变化只有 `+0.000062 m`。
- mid / high / severe 的 `H RMSE` 确实都比 4 月 18 日那轮略差，增量分别约 `+0.0078 / +0.0045 / +0.0081 m`。
- 但这些增量量级都不大，属于“轻微回退”，不是海况级别的失稳。

#### 12.19.3 `samples.csv` 原始样本口径复算

如果直接对两轮 `*_samples.csv` 全量重算原始 `h_err_m`，结果反而是 new 略优于 old：

| 工况 | old sample RMSE (m) | new sample RMSE (m) | old sample MAE (m) | new sample MAE (m) | 误差符号 |
|---|---:|---:|---:|---:|---|
| low | 0.116091 | 0.114149 | 0.113849 | 0.111506 | 两轮均全为负偏 |
| mid | 0.337217 | 0.331855 | 0.329322 | 0.324393 | 约 99% 为负偏 |
| high | 0.732195 | 0.730402 | 0.726767 | 0.725031 | 两轮均全为负偏 |
| severe | 1.028032 | 1.019559 | 1.020513 | 1.011498 | 两轮均全为负偏 |

这说明必须把两种口径分开看：

- 如果按批处理正式汇总口径（`summary.csv`）判断，当前这轮 H 指标略差。
- 如果按原始样本口径（`samples.csv`）重算，当前这轮 H 指标并没有变差，反而略好。

也就是说，“有义波高不如之前准”这句话只在 `summary.csv` 的最终滚动统计口径下成立，在原始样本口径下并不成立。

#### 12.19.4 为什么两种口径会给出不同结论

关键原因是：新一轮在相同 20 分钟跨度内，评估写入更稀疏了。

按 `samples.csv` 时间轴统计：

| 工况 | old sample rows | new sample rows | old mean dt (s) | new mean dt (s) |
|---|---:|---:|---:|---:|
| low | 851 | 738 | 1.419 | 1.637 |
| mid | 837 | 765 | 1.443 | 1.574 |
| high | 850 | 717 | 1.419 | 1.678 |
| severe | 836 | 716 | 1.442 | 1.684 |

两轮的时间跨度都仍覆盖完整 20 分钟，但新批次的有效样本明显更稀，这会带来两个后果：

1. `stats.csv` 的最后一行更容易受“结束前那一段窗口内样本密度”影响。
2. `summary.csv` 直接取 `stats.csv` 末行，因此对采样稀疏度更敏感，而不是只反映算法本身的原始误差水平。

因此，本轮 H 指标的“轻微变差”更接近“最终滚动汇总值变差”，不能直接等价成“整轮原始样本都更差”。

这里必须补一句范围说明：12.19.2 到 12.19.4 讨论的都是常规批次 `summary/stats/samples` 口径，也就是 `/wave/params_sig` 这一条主评估链路，不能把这几段结论直接外推成“`/wave/params_zc` 也没变差”。

#### 12.19.5 `Tp_spec` 为什么可以判定比以前更准

这里要区分“这轮常规批次能直接证明什么”和“当前代码状态已经由哪一轮正式验证过”。

1. 仅从 `four_sea_states_20260418_112455` 这轮旧常规批次本身，无法直接做严格的周期数值对比。
	- 原因是旧批次 `summary.csv` 不统计周期误差，旧版 `zc_probe.csv` 末尾也还没有 `fused_tp_spec_s` 字段。
	- 所以它不能单独提供一个与 new 批次完全同维度的 `Tp_spec` 基准表。

2. 但当前代码状态的 `Tp_spec` 已经在 12.18 的正式 `period_eval` 中完成验证。
	- `four_sea_states_period_20260419_094506` 给出的 `T RMSE` 为：low `0.009629 s`、mid `0.027036 s`、high `0.007717 s`、severe `0.638751 s`。
	- 其中 low 工况已经从 12.16 的错误长峰 `14.286274 s` 修复到约 `5.49 s`，mid / high 也稳定贴近 `8.0 s / 10.0 s` 真值。

3. 新这轮常规批次的 `zc_probe.csv` 末段诊断值与 12.18 的正式结论是一致的。
	- low：`fused_tp_spec_s=5.487943`
	- mid：`fused_tp_spec_s=8.031075`
	- high：`fused_tp_spec_s=9.996062`
	- severe：`fused_tp_spec_s=11.844834`

因此，`Tp_spec` 现在“比以前更准”这个判断是成立的，但它不是靠这轮常规 eval 的 `summary.csv` 直接证明的，而是要结合 12.18 的正式周期批次和本轮 `zc_probe` 诊断值一起判断。

#### 12.19.6 `/wave/params_zc` 的直接对比结论

如果把焦点单独收窄到 `/wave/params_zc`，那么结论和上面的 SIG 汇总口径不同：ZC 融合出来的 H 在 new 批次里确实比 old 批次更低，而且 mid / high / severe 的下降比较明显。

下表使用两轮 `*_zc_probe.csv` 的有限有效行直接统计，比较的是 `fused_h13_m` 与 `fused_hm0_spec_m`：

| 工况 | old 末段 H1/3 | new 末段 H1/3 | 末段变化 | old 末段 Hm0 | new 末段 Hm0 | 末段变化 |
|---|---:|---:|---:|---:|---:|---:|
| low | 0.326378 | 0.299541 | -0.026837 | 0.383165 | 0.296714 | -0.086451 |
| mid | 0.774383 | 0.639432 | -0.134951 | 0.807567 | 0.673722 | -0.133844 |
| high | 1.221801 | 1.065330 | -0.156471 | 1.331591 | 1.148681 | -0.182911 |
| severe | 1.607173 | 1.448815 | -0.158358 | 1.727580 | 1.571252 | -0.156328 |

如果看整个有限有效区间的均值，趋势仍然一致：

| 工况 | H1/3 均值变化 | Hm0 均值变化 |
|---|---:|---:|
| low | -0.005223 | -0.043415 |
| mid | -0.055348 | -0.070044 |
| high | -0.058570 | -0.087091 |
| severe | -0.050934 | -0.081173 |

这说明：

1. 你指出的问题是对的，`/wave/params_zc` 这条链路的 H 确实变差了。
2. 这个“变差”不是只出现在最后一个点，整个有效区间的融合均值也整体下移。
3. 因为常规批次正式评估仍然挂在 `/wave/params_sig` 上，所以如果只看 `summary.csv`，会把真正的 ZC 回退掩盖掉。
4. 当前更准确的表述应该是：`Tp_spec` 变准了，但 `/wave/params_zc` 的 H1/3 / Hm0 同时也被压低了。

从现有数据看，ZC H 回退和 ZC 周期修复是同一时期出现的，但还不能只凭这两轮就把因果直接锁死到“`Tp_spec` 稳定约束本身”上；更谨慎的说法是：当前 ZC 版本相对 20260418_112455，周期明显改善，而 H 融合量出现了系统性下移。

#### 12.19.7 当前更合理的综合结论

1. 当前版本的首要收益仍然是周期主口径已经修正到位，`Tp_spec` 可以作为正式主口径继续保留。
2. 但如果单看 `/wave/params_zc`，H 侧并不是“没变”，而是确实出现了系统性下移。
3. 因此现在不能再用“当前版本整体更好”这种过于笼统的说法，必须拆开说成：`Tp_spec` 更准了，`/wave/params_zc` 的 H 更低了，`/wave/params_sig` 则基本没明显变化。
4. 后续若要继续压 H 误差，优先排查方向应放在 ZC 自身这条链路：
	- 探针筛选、有效波数门限、融合权重是否在长窗口下把 H 系统性压低；
	- `Tp_spec` 稳定约束引入后，是否通过共享筛选/门控间接改变了参与融合的探针集合；
	- 是否需要把 `/wave/params_zc` 也纳入一条正式四工况 H 统计批次，而不是只靠 `zc_probe.csv` 做离线对照。

### 12.20 ZC H 回退的代码级定位与首版修正（20260420）

针对 12.19 中确认的“`/wave/params_zc` 的 H 确实变低了”这一问题，进一步沿代码链路把责任拆成三类排查：

1. 探针筛选是否变严，导致有效探针减少。
2. `samples * n_waves` 权重是否把低 H 探针过度放大。
3. H 与 Tp 是否共用同一套自适应融合/门控逻辑，导致周期稳定性策略反向污染 H。

#### 12.20.1 代码级排查结论

当前 ZC 主链路位于 [src/wave_reconstruction_method_zc.py](src/wave_reconstruction_method_zc.py) 中，其流程可概括为：

1. `_compute_probe_metrics()`：按单探针计算 `hs_h13 / tp / tp_spec / hm0_spec / n_waves`
2. `_adaptive_min_waves()`：根据 `tp` 与 `hm0_spec` 自适应设置最小有效波数
3. `probe_metrics = [...] if n_waves >= min_waves`：先做共享门控
4. `_adaptive_fuse_probe_metrics()`：再对 `H1/3 / Tp_zc / Tp_spec / Hm0 / n_waves` 统一做一次自适应融合

从 old/new 两轮 `zc_probe.csv` 对比得到的直接证据是：

- `valid_probes` 均值几乎不变，四个海况都仍接近 5。
- new 批次的 `n_waves` 反而整体更高，不是“波数不够导致发布失败”。

因此，“探针筛选数量明显减少”不是这次 H 下移的主因。

更可疑的点在于 `_adaptive_fuse_probe_metrics()`：

- 它对 `H1/3 / Tp_zc / Tp_spec / Hm0` 共用同一套 `adaptive` 决策。
- 当探针间离散度较小时，会走 `weighted_mean`。
- 这个 `weighted_mean` 的权重定义是 `samples * n_waves`。

这套权重对周期稳定性是合理的，因为长窗口、波数多的探针通常更利于稳定取峰；但对 H 并不一定合理。窗口拉长之后，如果某些探针恰好给出更低的 `hs_h13 / hm0_spec`，它们又拥有更大的 `n_waves`，就会在统一加权融合里把 H 整体往下拖。

所以本轮更合理的定位是：

1. 不是“有效探针数量不够”。
2. 更像是“共享融合 + `samples*n_waves` 权重”把 H 拖低了。
3. 也就是说，主因更接近“权重/共享融合逻辑”，而不是“硬探针筛选数量”。

#### 12.20.2 首版修正策略

本次修正严格遵循一个约束：

- 不碰 `Tp_spec` 的稳定约束，不改多探针谱峰候选，也不改历史连续性逻辑。

只改 H 融合层，具体为：

1. 保留原有 `probe_metrics` 生成与 `Tp_spec` 融合流程。
2. 新增 `_adaptive_fuse_height_metrics()`，只负责 `hs_h13` 与 `hm0_spec` 的独立稳健融合。
3. H 侧不再使用 `samples * n_waves` 权重。
4. H 侧优先使用 `trimmed_mean / median` 这类稳健统计，而不是为周期设计的加权均值。
5. Tp 侧仍保持 `_adaptive_fuse_probe_metrics()` 与 `_spectral_peak_period_multi()` 原样不动。

这版改动的直接目的不是“一步到位把 H 拉到最优”，而是先把 H 从“周期稳定性共享权重”中解耦，避免继续被 `n_waves` 主导。

代码入口：

- [src/chapter10_tutorials/src/wave_reconstruction_method_zc.py](src/chapter10_tutorials/src/wave_reconstruction_method_zc.py)

#### 12.20.3 低海况 5min smoke 结果

为避免直接进入 20 分钟四工况正式批次，先做了一轮低海况 5 分钟 short smoke：

| 字段 | 内容 |
|---|---|
| 执行时间 | 2026-04-20 11:53:53 ~ 11:58:53 |
| 脚本 | `src/chapter10_tutorials/scripts/run_wave_low_period_eval.sh` |
| 时长 | 300 s |
| 输出目录 | `/home/ouc/catkin_ws/wave_eval/low_period_eval_20260420_115353` |

与 2026-04-19 的 low-only 正式批次末段相比，本轮 short smoke 的尾部结果为：

| 指标 | 20260419_090505 low-only 正式批次 | 20260420_115353 5min smoke |
|---|---:|---:|
| 末段 fused `H1/3` (m) | 0.318007 | 0.401161 |
| 末段 fused `Hm0` (m) | 0.336476 | 0.359974 |
| 末段 fused `Tp_spec` (s) | 5.485324 | 5.463078 |
| 末段 fused `Tp_zc` (s) | 10.789844 | 10.174269 |

有效段均值也呈同样方向：

| 指标 | 20260419_090505 均值 | 20260420_115353 均值 |
|---|---:|---:|
| `H1/3` mean (m) | 0.370694 | 0.417076 |
| `Hm0` mean (m) | 0.377926 | 0.404010 |
| `Tp_spec` mean (s) | 5.496350 | 5.502849 |

这轮 smoke 只能说明两点：

1. `Tp_spec` 没被这次 H 融合改动带坏，仍然稳定在 `5.5 s` 附近。
2. 低海况下 `/wave/params_zc` 的 H 已经朝“回升”方向动了。

但它还不能替代正式结论，因为：

- 这里只跑了 low。
- 这里只跑了 5 分钟，不是 20 分钟正式窗口。
- 尚未对 mid / high / severe 做同版验证。

#### 12.20.4 当前状态

到这一步可以先给出一个阶段性判断：

1. ZC H 回退的主因更接近“共享融合权重”而不是“有效探针数减少”。
2. 第一版修正已经把 H 融合从周期共享权重里解耦。
3. low-only short smoke 显示方向正确：H 回升，而 `Tp_spec` 仍稳定。
4. 下一步需要做正式四工况验证，确认 mid / high / severe 也没有副作用，并重新比较 `/wave/params_zc` 的 H 指标是否真正回到或超过 `20260418_112455` 水平。

### 12.21 H 融合解耦后的正式四工况 `period_eval` 复验（20260421_150401）

在完成 12.20 的“H 融合与周期融合解耦”后，直接跑了一轮正式四工况 `period_eval`，目标是同时验证：

1. `Tp_spec` 是否仍保持稳定，不被 H 侧改动带坏。
2. `/wave/params_zc` 的 H 在 mid / high / severe 是否也像 low 一样回升。

#### 12.21.1 执行记录

| 字段 | 内容 |
|---|---|
| 执行时间 | 2026-04-21 15:04:01 ~ 16:25:05 |
| 脚本 | `src/chapter10_tutorials/scripts/run_wave_4sea_30min_period_eval.sh` |
| 每工况时长 | 1200 s（20 min） |
| RViz | false |
| 输出目录 | `/home/ouc/catkin_ws/wave_eval/four_sea_states_period_20260421_150401` |
| summary.csv | `/home/ouc/catkin_ws/wave_eval/four_sea_states_period_20260421_150401/summary.csv` |

执行命令：

```bash
cd /home/ouc/catkin_ws
source .venv/bin/activate
source devel/setup.bash

./src/chapter10_tutorials/scripts/run_wave_4sea_30min_period_eval.sh 1200 false
```

#### 12.21.2 与上一轮正式批次对比

对比基准为 12.18 的正式批次 `four_sea_states_period_20260419_094506`。

| 工况 | H RMSE 变化 (new-old) | T RMSE 变化 (new-old) | 结论 |
|---|---:|---:|---|
| low | -0.012186 | -0.004670 | H 改善，Tp 仍稳 |
| mid | -0.166272 | +0.007645 | H 明显改善，Tp 仅小幅变差 |
| high | +0.081105 | +0.000509 | H 变差，Tp 基本持平 |
| severe | +0.102188 | -0.001031 | H 变差，Tp 基本持平 |

新批次 `summary.csv` 的绝对结果为：

| 工况 | H RMSE (m) | T RMSE (s) | pass_rate |
|---|---:|---:|---:|
| low | 0.161276 | 0.004959 | 0.064516 |
| mid | 0.240686 | 0.034680 | 0.060734 |
| high | 0.278998 | 0.008226 | 0.122535 |
| severe | 0.284590 | 0.637720 | 0.050070 |

#### 12.21.3 `zc_probe.csv` 末段与均值对比

为了避免只看 summary，还直接对比了两轮 `*_period_zc_probe.csv` 的末段融合值与有效段均值。

末段融合值：

| 工况 | old 末段 H1/3 | new 末段 H1/3 | old 末段 Hm0 | new 末段 Hm0 | old 末段 Tp_spec | new 末段 Tp_spec |
|---|---:|---:|---:|---:|---:|---:|
| low | 0.286595 | 0.299002 | 0.246507 | 0.297711 | 5.490701 | 5.486009 |
| mid | 0.477309 | 0.642497 | 0.428949 | 0.675493 | 8.032060 | 7.964776 |
| high | 1.175833 | 1.089194 | 1.299014 | 1.170725 | 9.994170 | 10.009950 |
| severe | 1.580111 | 1.467978 | 1.704989 | 1.602973 | 11.851845 | 11.843064 |

有效段均值：

| 工况 | old mean H1/3 | new mean H1/3 | old mean Hm0 | new mean Hm0 | old mean Tp_spec | new mean Tp_spec |
|---|---:|---:|---:|---:|---:|---:|
| low | 0.354979 | 0.361291 | 0.257648 | 0.345698 | 5.497321 | 5.496024 |
| mid | 0.672839 | 0.732593 | 0.556446 | 0.730744 | 7.996772 | 7.994105 |
| high | 1.239610 | 1.202681 | 1.277245 | 1.251400 | 10.001760 | 10.003148 |
| severe | 1.684447 | 1.616603 | 1.743584 | 1.660458 | 11.816703 | 11.816127 |

这张表和 `summary.csv` 的结论是一致的：

1. low 的 H 确实回升了。
2. mid 的 H 明显回升了，而且是末段和均值同时回升。
3. high / severe 的 H 还没有回升，仍然低于 20260419_094506 那轮。
4. 四个海况的 `Tp_spec` 都基本保持原有精度，没有出现被 H 改动带坏的迹象。

#### 12.21.4 本轮结论

这轮正式复验可以得出比较明确的结论：

1. “H 融合与 Tp 融合解耦”这个方向是对的，因为 low / mid 已经明显受益，而 `Tp_spec` 基本保持稳定。
2. 这版修正还不够完整，因为 high / severe 的 `/wave/params_zc` H 仍然偏低，没有一起被拉回。
3. 因此当前状态应表述为：
	- `Tp_spec` 安全；
	- low / mid 的 H 改善；
	- high / severe 的 H 仍需继续单独压。

#### 12.21.5 后续方向

high / severe 仍偏低，说明问题不只来自“`samples*n_waves` 权重过强”，还可能包括：

1. 长窗口高海况下，`trimmed_mean / median` 本身仍偏向较低探针。
2. `probe_metrics` 的共享 `min_waves` 门控虽然没有减少探针数，但可能改变了高海况参与融合探针的组成。
3. `hm0_spec` 与 `hs_h13` 在高海况下的单探针离散结构，可能已经不是“简单去权重”能解决的，需要把 H 侧进一步拆成更偏上包络的融合策略。

也就是说，当前这版已经证明“Tp 不会被 H 修正拖坏”，但 H 侧还需要下一轮针对高海况继续优化。

### 12.22 high / severe 单探针分布分析与“偏上包络”H 融合（20260421）

在 12.21 之后，继续把问题收窄到一个更具体的判断：

- high / severe 里，当前 `trimmed_mean / median` 基线融合是不是仍然偏向低值探针。

由于旧版 `zc_probe.csv` 只记录融合结果，不包含单探针 `hs_h13 / hm0_spec`，本轮先补了 probe 级诊断，再跑一轮 300 s/工况的短时 `period_eval`，专门抓单探针分布。

#### 12.22.1 代码改动

1. 在 [src/chapter10_tutorials/src/wave_reconstruction_method_zc.py](src/chapter10_tutorials/src/wave_reconstruction_method_zc.py) 中新增：
	- `_sorted_probe_values()`：把单探针值按升序展开，便于直接看分布形状。
	- `_upper_envelope_mean()`：取上分位探针的均值，作为高海况 H 上包络候选。
	- `_apply_high_sea_height_envelope()`：只对 `H1/3 / Hm0` 施加高海况偏上包络修正，不碰 `Tp_spec`。

2. 在 [src/chapter10_tutorials/src/wave_reconstruction.py](src/chapter10_tutorials/src/wave_reconstruction.py) 中扩展了 `zc_probe_diagnostics`，新增记录：
	- `base_h13_m / base_hm0_spec_m`
	- `upper_env_h13_m / upper_env_hm0_spec_m`
	- `h_env_alpha`
	- `probe_h13_sorted_0..4 / probe_hm0_sorted_0..4`

3. 在 [src/chapter10_tutorials/src/wave_reconstruction_csv_logger.py](src/chapter10_tutorials/src/wave_reconstruction_csv_logger.py) 中同步扩展 `*_zc_probe.csv` 输出头和写入逻辑。

4. 在 [src/chapter10_tutorials/launch/wave_reconstruction.launch](src/chapter10_tutorials/launch/wave_reconstruction.launch) 中新增高海况 H 上包络参数：
	- `zc_h_upper_env_enable`
	- `zc_h_upper_env_hm0_thresh`
	- `zc_h_upper_env_hm0_severe_thresh`
	- `zc_h_upper_env_top_ratio`
	- `zc_h_upper_env_blend_high`
	- `zc_h_upper_env_blend_severe`

默认策略为：

- `hm0` 中位值达到 `1.0` 以上时，H 融合开始向上包络均值偏移；
- 达到 `1.45` 以上时，按更强的 `alpha` 向上包络靠拢；
- 整个过程只作用于 `H1/3 / Hm0`，`Tp_spec` 主链路完全不动。

#### 12.22.2 短时四工况采样记录

| 字段 | 内容 |
|---|---|
| 执行时间 | 2026-04-21 20:31:33 ~ 20:51:33 |
| 脚本 | `src/chapter10_tutorials/scripts/run_wave_4sea_30min_period_eval.sh` |
| 每工况时长 | 300 s |
| 输出目录 | `/home/ouc/catkin_ws/wave_eval/four_sea_states_period_20260421_203133` |

#### 12.22.3 high 工况分布判断

high 工况 `zc_probe.csv` 的代表性片段显示：

- 末段 `probe_h13_sorted = [1.266766, 1.294191, 1.294841, 1.297375, 1.319673]`
- 对应 `base_h13 = 1.294569`
- 对应 `upper_env_h13 = 1.303963`
- `alpha = 0.55`
- 最终 `fused_h13 = 1.299736`

这说明：

1. 基线融合值 `1.294569` 基本贴在中低值探针区间。
2. 高值探针群大约落在 `1.297 ~ 1.320` 区间。
3. 上包络均值确实比基线更靠近高值探针群，而不是由单个离群最大值主导。

全段统计上，high 工况有：

- `mean_upper_gap = upper_env_h13 - base_h13 ≈ 0.013049`
- `mean_fused_lift = fused_h13 - base_h13 ≈ 0.007827`

因此可以判断：high 工况里，原始基线融合确实偏低，而不是“探针本身都低”。

#### 12.22.4 severe 工况分布判断

severe 工况的偏低更明显。代表性片段显示：

- 末段 `probe_h13_sorted = [1.661665, 1.661938, 1.675284, 1.689833, 1.807083]`
- 对应 `base_h13 = 1.699161`
- 对应 `upper_env_h13 = 1.724067`
- `alpha = 0.85`
- 最终 `fused_h13 = 1.720331`

这里可以直接看到：

1. 基线融合值更接近低到中间探针群。
2. 高值探针并不是孤立尖峰，而是构成了明显更高的一侧包络。
3. severe 工况用更高的 `alpha` 向上包络偏移是合理的，因为严重海况下“取偏上包络”比“取中位附近”更符合当前 H 保真目标。

全段统计上，severe 工况有：

- `mean_upper_gap ≈ 0.031032`
- `mean_fused_lift ≈ 0.026455`

这已经足够说明 severe 下原先的基线融合有系统性偏低，而不是偶发个别帧异常。

#### 12.22.5 本轮结论

这一轮 probe 级分布分析已经能比较明确地回答原问题：

1. 是的，high / severe 下原先的 `trimmed_mean / median` 基线融合仍然偏在低值探针一侧。
2. 这种偏低不是“只差一个最大值”，而是单探针分布本身存在明显上侧包络，而基线融合没有充分利用它。
3. 因此对高海况 H 采用“偏上包络”的融合策略是有依据的。
4. 这版策略目前仍然只作用在 `H1/3 / Hm0`，`Tp_spec` 逻辑没有被改动。

#### 12.22.6 当前状态

到这一步，H 侧的策略已经从：

- 共享权重融合

推进为：

- H / Tp 融合解耦
- 高海况 H 额外施加偏上包络

下一步如果要做正式验收，应该再跑一轮 1200 s 的正式四工况 `period_eval`，看这版高海况偏上包络是否能把 high / severe 的 `/wave/params_zc` H 也一起拉回，同时确认 `Tp_spec` 仍不受影响。

### 12.23 高海况“偏上包络”H 融合的正式四工况验收（20260422_100551）

基于 12.22 的高海况偏上包络策略，继续跑一轮正式四工况 `period_eval`，这轮只验证两件事：

1. `high / severe` 的 `/wave/params_zc` H 是否相对 12.21 明显回升。
2. `Tp_spec` 是否继续保持稳定，不被 H 侧修正带坏。

#### 12.23.1 执行记录

| 字段 | 内容 |
|---|---|
| 执行时间 | 2026-04-22 10:05:51 ~ 11:26:58 |
| 脚本 | `src/chapter10_tutorials/scripts/run_wave_4sea_30min_period_eval.sh` |
| 每工况时长 | 1200 s（20 min） |
| RViz | false |
| 输出目录 | `/home/ouc/catkin_ws/wave_eval/four_sea_states_period_20260422_100551` |
| summary.csv | `/home/ouc/catkin_ws/wave_eval/four_sea_states_period_20260422_100551/summary.csv` |

执行命令：

```bash
cd /home/ouc/catkin_ws
source .venv/bin/activate
source devel/setup.bash

./src/chapter10_tutorials/scripts/run_wave_4sea_30min_period_eval.sh 1200 false
```

#### 12.23.2 与 12.21 正式批次对比

对比基准为 12.21 的 `four_sea_states_period_20260421_150401`，即“只做 H/Tp 解耦、尚未加高海况偏上包络”的正式批次。

| 工况 | H RMSE 变化 (new-old) | T RMSE 变化 (new-old) | 结论 |
|---|---:|---:|---|
| low | -0.041060 | +0.003444 | H 继续改善，Tp 小幅变差但仍处低位 |
| mid | -0.117689 | -0.004137 | H 明显改善，Tp 同时改善 |
| high | -0.097740 | -0.002551 | H 明显回升，Tp 同时改善 |
| severe | -0.096050 | +0.000064 | H 明显回升，Tp 基本不变 |

新批次 `summary.csv` 的绝对结果为：

| 工况 | H RMSE (m) | T RMSE (s) | pass_rate |
|---|---:|---:|---:|
| low | 0.120216 | 0.008403 | 0.057221 |
| mid | 0.122997 | 0.030543 | 0.282401 |
| high | 0.181258 | 0.005676 | 0.277624 |
| severe | 0.188541 | 0.637784 | 0.078189 |

这张表已经足够说明：高海况偏上包络确实把 `high / severe` 的 `/wave/params_zc` H 从 12.21 那轮的低位明显拉回，而 `Tp_spec` 没有被副作用带坏。

#### 12.23.3 与 12.18 旧正式基线对比

如果把对比基线换回 12.18 的 `four_sea_states_period_20260419_094506`，这轮结果可以进一步分成两个层次看：

| 工况 | H RMSE 变化 (20260422-20260419) | T RMSE 变化 (20260422-20260419) | 结论 |
|---|---:|---:|---|
| low | -0.053247 | -0.001226 | H 更好，Tp 更好 |
| mid | -0.283960 | +0.003507 | H 大幅更好，Tp 仍在可接受范围 |
| high | -0.016635 | -0.002041 | H 已超过旧正式基线，Tp 更好 |
| severe | +0.006138 | -0.000966 | H 基本回到旧基线附近，Tp 基本持平略好 |

也就是说：

1. `high` 这次已经不只是“比 12.21 回升”，而是已经优于 12.18 的旧正式批次。
2. `severe` 也已经从 12.21 的明显偏低恢复到接近 12.18 的水平；`summary.csv` 上仍有约 `0.006 m` 的残余差距，但量级已经很小。
3. `Tp_spec` 在 `high / severe` 上没有出现被 H 策略拖坏的现象，反而保持了与旧正式基线基本持平甚至略优的表现。

#### 12.23.4 probe 级补充观察

新批次高海况 `zc_probe.csv` 中，新增的 H 侧诊断列都正常落盘，包括：

- `fused_h13_m / fused_hm0_spec_m / fused_tp_spec_s`
- `base_h13_m / upper_env_h13_m`
- `h_env_alpha`
- `probe_h13_sorted_0..4 / probe_hm0_sorted_0..4`

结合 12.22 的短时分布分析，这说明本轮正式结果并不是偶然噪声，而是高海况 H 融合策略在正式长窗下确实起效：

1. `high` 侧 `alpha=0.55` 的偏上包络修正已经足够把 H 拉回。
2. `severe` 侧 `alpha=0.85` 的更强上包络修正也确实把 H 从 12.21 的低位显著抬回。
3. 整个过程中 `Tp_spec` 主链路没有改动，正式结果也验证了这一点。

#### 12.23.5 本轮结论

这轮正式 1200 s 四工况验收可以给出比较明确的结论：

1. 高海况“偏上包络”H 融合是有效的，`high / severe` 的 `/wave/params_zc` H 已明显回升。
2. `high` 已经超过 12.18 旧正式基线；`severe` 已经基本回到旧正式基线附近，只剩很小残差。
3. `Tp_spec` 继续保持稳定，没有出现被 H 侧修正带坏的副作用。
4. 因此当前这版可以视为：
	- `Tp_spec` 安全；
	- low / mid / high 均已受益；
	- severe 也已大幅恢复，剩余差距很小。

如果后续还要继续压 `severe` 的最后这点 H 残差，应该优先微调 severe 档的 H 包络策略，而不是回头动 `Tp_spec` 主链路。

### 12.24 连续 alpha + gap 门控 + 平滑/限幅后的短测与正式复验（20260423）

在 12.23 之后，把高海况 H 包络从“high/severe 二档硬切换”改成了：

1. `hm0_med -> alpha` 连续映射；
2. 基于 `upper_env - base` 相对 gap 的分布门控；
3. `alpha` 一阶平滑；
4. `H <= min(upper_env, base*(1+r_max), short_history_cap)` 的硬上限。

这轮验证目标不是再证明 `Tp_spec` 安全，而是专门回答两个更细的问题：

1. 短窗下，这版连续 alpha 会不会把 `high / severe` 的 H 又压回去。
2. 如果短窗看起来正常，正式 1200 s 长窗下 `Tp_spec` 是否仍稳定，以及 `severe` 残差有没有变大。

#### 12.24.1 300 s 四工况短测（20260423_112014）

| 字段 | 内容 |
|---|---|
| 脚本 | `src/chapter10_tutorials/scripts/run_wave_4sea_30min_period_eval.sh` |
| 每工况时长 | 300 s |
| 输出目录 | `/home/ouc/catkin_ws/wave_eval/four_sea_states_period_20260423_112014` |
| summary.csv | `/home/ouc/catkin_ws/wave_eval/four_sea_states_period_20260423_112014/summary.csv` |

短测 `summary.csv` 结果为：

| 工况 | H RMSE (m) | T RMSE (s) | pass_rate |
|---|---:|---:|---:|
| low | 0.022752 | 0.039311 | 0.508475 |
| mid | 0.031005 | 0.081293 | 0.793814 |
| high | 0.058106 | 0.124974 | 0.684783 |
| severe | 0.071668 | 0.642674 | 0.224719 |

同时统计 `high / severe` 的 `zc_probe.csv` 有效段均值：

| 工况 | 有效段样本数 | mean H1/3 | mean Hm0 | mean Tp_spec | mean alpha |
|---|---:|---:|---:|---:|---:|
| high | 97 | 1.390609 | 1.345305 | 10.010010 | 0.014841 |
| severe | 95 | 1.746960 | 1.785610 | 11.827827 | 0.004747 |

短测结论是：

1. `high / severe` 的 H 没有出现明显被压回去的迹象；短窗下仍然处在合理区间。
2. 但 `mean_alpha` 已经明显小于 12.23 那版固定 `0.55 / 0.85` 的量级，说明新的 gap 门控和平滑已经把抬升力度压得很保守。
3. 因此短测只能说明“没有立刻坏掉”，还不能说明正式长窗下依然保留了 12.23 的高海况收益。

#### 12.24.2 1200 s 正式四工况复验（20260423_114137）

| 字段 | 内容 |
|---|---|
| 脚本 | `src/chapter10_tutorials/scripts/run_wave_4sea_30min_period_eval.sh` |
| 每工况时长 | 1200 s |
| 输出目录 | `/home/ouc/catkin_ws/wave_eval/four_sea_states_period_20260423_114137` |
| summary.csv | `/home/ouc/catkin_ws/wave_eval/four_sea_states_period_20260423_114137/summary.csv` |

新正式批次 `summary.csv` 的绝对结果为：

| 工况 | H RMSE (m) | T RMSE (s) | pass_rate |
|---|---:|---:|---:|
| low | 0.135181 | 0.004786 | 0.085492 |
| mid | 0.136661 | 0.032484 | 0.195567 |
| high | 0.197293 | 0.007422 | 0.144180 |
| severe | 0.194567 | 0.636748 | 0.080688 |

#### 12.24.3 与 12.23 正式最佳批次对比

对比基准为 12.23 的 `four_sea_states_period_20260422_100551`。

| 工况 | H RMSE 变化 (new-old) | T RMSE 变化 (new-old) | 结论 |
|---|---:|---:|---|
| low | +0.014965 | -0.003617 | H 变差，Tp 更好 |
| mid | +0.013665 | +0.001940 | H 略变差，Tp 略变差 |
| high | +0.016035 | +0.001746 | H 回退，Tp 仍稳 |
| severe | +0.006027 | -0.001036 | H 回退，Tp 更好 |

同时统计新正式批次 `high / severe` 的 `zc_probe.csv` 有效段均值：

| 工况 | 有效段样本数 | mean H1/3 | mean Hm0 | mean Tp_spec | mean alpha |
|---|---:|---:|---:|---:|---:|
| high | 875 | 1.258188 | 1.313265 | 10.003515 | 0.000040 |
| severe | 896 | 1.687702 | 1.739626 | 11.813101 | 0.000000 |

这张表说明：

1. `Tp_spec` 没有坏，`high / severe` 的周期误差仍然稳定。
2. 但新的连续 alpha 在正式长窗下几乎被门控完全关掉了，`mean_alpha` 已经接近 0。
3. 结果上，高海况 H 不再保留 12.23 那轮的“明显拉回”收益，而是回退到了更接近“未抬升”基线的状态。

#### 12.24.4 与 12.18 旧正式基线对比

如果对比 12.18 的 `four_sea_states_period_20260419_094506`，可以更清楚地看到这次回退的落点：

| 工况 | H RMSE 变化 (20260423-20260419) | T RMSE 变化 (20260423-20260419) | 结论 |
|---|---:|---:|---|
| low | -0.038282 | -0.004843 | H 更好，Tp 更好 |
| mid | -0.270296 | +0.005448 | H 仍大幅更好，Tp 略变差 |
| high | -0.000600 | -0.000295 | H 基本退回旧正式基线 |
| severe | +0.012165 | -0.002002 | H 比旧正式基线更差，Tp 更好 |

这里最关键的是：

1. `high` 基本把 12.23 那轮的额外收益吐回去了，只剩与旧正式基线持平。
2. `severe` 不仅比 12.23 变差，而且比 12.18 旧正式基线还多出了约 `0.012 m` 的 H 残差。
3. 这说明当前这组连续 alpha 默认参数是“过保守”的，不是方向错，而是 gate/smooth/cap 联合作用太强，把高海况抬升几乎全关掉了。

#### 12.24.5 本轮结论

这轮复验可以得出一个比较明确的工程判断：

1. 连续 alpha + gap 门控 + 平滑/限幅 这个方向本身是合理的，因为它没有伤到 `Tp_spec`。
2. 但当前默认参数并不合适，正式长窗下 `alpha` 基本被压到 0，导致 `high / severe` 的 H 回退。
3. 因此这版实现目前不能直接替代 12.23 的固定 `0.55 / 0.85` 方案作为新的正式候选。
4. 下一步应优先调的是：
	- 降低 `gap_ratio_thresh`；
	- 降低 `alpha_smooth` 的保守程度或改为更快的跟随；
	- 放宽 `history_cap_margin` / `max_lift_ratio`；
	- 必要时让 `high` 与 `severe` 的 gate 参数分离，而不是只分离 `alpha` 上限。

### 12.25 只针对 severe 放宽 gate/cap 的正式 1200 s 复验（20260423_172147）

在 12.24 之后，继续按更激进的定向调参思路做了一轮只针对 `severe` 的参数拆分：

1. `high` 继续沿用当前连续 alpha 的默认 gate/cap；
2. 仅对 `severe` 放宽 `gap_ratio_thresh / gap_ratio_full / max_lift_ratio / history_cap_margin`；
3. 目标是只把 `severe` 的 H 抬回来，同时不动 `high` 的现状与 `Tp_spec` 主链路。

#### 12.25.1 执行记录

| 字段 | 内容 |
|---|---|
| 脚本 | `src/chapter10_tutorials/scripts/run_wave_4sea_30min_period_eval.sh` |
| 每工况时长 | 1200 s |
| 输出目录 | `/home/ouc/catkin_ws/wave_eval/four_sea_states_period_20260423_172147` |
| summary.csv | `/home/ouc/catkin_ws/wave_eval/four_sea_states_period_20260423_172147/summary.csv` |

新批次 `summary.csv` 的绝对结果为：

| 工况 | H RMSE (m) | T RMSE (s) | pass_rate |
|---|---:|---:|---:|
| low | 0.156962 | 0.004621 | 0.041005 |
| mid | 0.203033 | 0.032127 | 0.077852 |
| high | 0.243667 | 0.009442 | 0.157395 |
| severe | 0.257616 | 0.638955 | 0.049465 |

#### 12.25.2 与 12.23 正式最佳批次对比

对比基准为 12.23 的 `four_sea_states_period_20260422_100551`。

| 工况 | H RMSE 变化 (new-old) | T RMSE 变化 (new-old) | 结论 |
|---|---:|---:|---|
| low | +0.036746 | -0.003782 | H 变差，Tp 更好 |
| mid | +0.080036 | +0.001583 | H 明显变差，Tp 基本持平 |
| high | +0.062409 | +0.003766 | H 明显变差，Tp 仍稳 |
| severe | +0.069075 | +0.001170 | H 明显变差，Tp 基本持平 |

这说明这轮不是“只把 severe 调坏”，而是整体 H 表现都比 12.23 退化了，其中 `high / severe` 的退化最明显。

#### 12.25.3 与 12.18 旧正式基线对比

如果对比 12.18 的 `four_sea_states_period_20260419_094506`，结果会更直接：

| 工况 | H RMSE 变化 (20260423_172147-20260419) | T RMSE 变化 | 结论 |
|---|---:|---:|---|
| low | -0.016500 | -0.005008 | H 仍优于旧基线，Tp 更好 |
| mid | -0.203924 | +0.005091 | H 仍优于旧基线，Tp 略变差 |
| high | +0.045774 | +0.001725 | H 已劣于旧正式基线 |
| severe | +0.075213 | +0.000204 | H 明显劣于旧正式基线 |

这里最关键的是：

1. `high` 不仅没有受益，反而比旧正式基线更差。
2. `severe` 也没有因为 sever-only 放宽而被拉回，反而比旧正式基线多出约 `0.075 m` 的 H 残差。
3. `Tp_spec` 继续稳定，没有出现周期链路被副作用带坏的问题。

#### 12.25.4 `zc_probe.csv` 补充观察

统计新批次 `high / severe` 的 `zc_probe.csv` 有效段均值，有：

| 工况 | 有效段样本数 | mean H1/3 | mean Hm0 | mean Tp_spec | mean alpha |
|---|---:|---:|---:|---:|---:|
| high | 795 | 1.236544 | 1.277885 | 10.004875 | 0.001989 |
| severe | 786 | 1.629306 | 1.676356 | 11.816769 | 0.106645 |

这里有两个值得注意的点：

1. `high` 的 `alpha` 仍然几乎为 0，说明 high 侧依旧基本处于“未抬升”状态。
2. `severe` 的 `alpha` 虽然已经明显打开到约 `0.107`，但最终 H 仍然明显偏低，说明单独放宽 severe gate/cap 并没有解决当前正式长窗下的核心问题。

也就是说，问题已经不只是“severe gate 太严”，而是这轮参数组合在正式长窗下整体没有形成正确的 H 抬升结果。

#### 12.25.5 本轮结论

这轮“只针对 severe 放宽 gate/cap”的正式 1200 s 复验可以直接下结论：

1. 这条参数拆分分支失败，不适合作为新的正式候选。
2. `Tp_spec` 仍稳定，这点继续说明 H 侧试验没有伤到周期主链路。
3. 但 H 侧无论对 12.23 正式最佳批次，还是对 12.18 旧正式基线，都出现了明显回退，尤其 `high / severe` 最严重。
4. 因此下一步不应该继续沿着这组 severe-only gate/cap 参数硬推，而应优先回退到 12.23 或 12.24 之前的更稳定版本，再重新做更小步长的参数扫描。

### 12.26 回退到 12.23 基线后的 300 s 小步长扫描（20260423_210943 起）

在确认 continuous-alpha 与 severe-only 两条分支都不适合作为正式候选后，代码已回退到 12.23 的固定 `alpha=0.55 / 0.85` 基线，并围绕这组参数做一轮只改一个旋钮的 `300 s` 四工况短测扫描。

本轮目的不是直接替换 12.23，而是回答一个更具体的问题：

1. 在不碰 `Tp_spec` 主链路的前提下，`top_ratio / blend_high / blend_severe` 三个量里，哪个最值得继续细扫。
2. 是否存在一个“单参数小步长”就能同时改善 `high / severe` 的候选，可以直接推进到正式 `1200 s`。

#### 12.26.1 执行记录

| 扫描名 | 参数覆盖 | 输出目录 |
|---|---|---|
| base | `top_ratio=0.60, blend_high=0.55, blend_severe=0.85` | `/home/ouc/catkin_ws/wave_eval/four_sea_states_period_20260423_210943` |
| tr065 | `top_ratio=0.65, blend_high=0.55, blend_severe=0.85` | `/home/ouc/catkin_ws/wave_eval/four_sea_states_period_20260423_213024` |
| bh060 | `top_ratio=0.60, blend_high=0.60, blend_severe=0.85` | `/home/ouc/catkin_ws/wave_eval/four_sea_states_period_20260423_215111` |
| bs090 | `top_ratio=0.60, blend_high=0.55, blend_severe=0.90` | `/home/ouc/catkin_ws/wave_eval/four_sea_states_period_20260423_221159` |

聚合文件：`/home/ouc/catkin_ws/wave_eval/scan_300s_20260423_210943/scan_summary.csv`

#### 12.26.2 `high / severe` 摘录

| 扫描名 | 工况 | H RMSE (m) | T RMSE (s) | pass_rate | 备注 |
|---|---|---:|---:|---:|---|
| base | high | 0.083447 | 0.124991 | 0.525773 | 12.23 回退基线 |
| base | severe | 0.088600 | 0.636773 | 0.200000 |  |
| tr065 | high | 0.100215 | 0.121442 | 0.406593 | high 变差 |
| tr065 | severe | 0.076272 | 0.630593 | 0.247423 | severe 明显改善 |
| bh060 | high | 0.090253 | 0.126482 | 0.500000 | high 略差 |
| bh060 | severe | 0.081508 | 0.640823 | 0.197802 | severe 小幅改善 |
| bs090 | high | 0.085061 | 0.124198 | 0.548387 | high 近似持平略好 |
| bs090 | severe | 0.097480 | 0.639040 | 0.147368 | severe 明显变差 |

补充说明：

1. `base` 的 low 工况这轮 `stats_rows=0`，因此 low 不参与本轮扫描决策；本轮只用 `high / severe` 评估单参数方向。
2. 四组 `high / severe` 的 `T RMSE` 都仍维持在与 12.23 同量级，说明这轮 H 侧参数扫描没有把 `Tp_spec` 主链路带坏。

#### 12.26.3 扫描结论

这轮短测没有出现“单参数改动后对 `high / severe` 同时严格优于 base”的支配解。

逐项看，结论很清楚：

1. `top_ratio` 是当前最敏感的 tradeoff 旋钮。
	- 从 `0.60 -> 0.65` 后，`severe` 的 `H RMSE` 从 `0.0886` 降到 `0.0763`，改善最明显。
	- 但同时 `high` 的 `H RMSE` 从 `0.0834` 升到 `0.1002`，退化也最明显。
	- 这说明 `top_ratio` 确实在控制“更偏上包络”与“high 侧过抬/不稳”之间的主 tradeoff。

2. `blend_high=0.60` 不值得继续推。
	- `severe` 只有小幅改善（`0.0886 -> 0.0815`），但 `high` 仍变差（`0.0834 -> 0.0903`）。
	- 同时 `mid` 的 `H RMSE` 也从 `0.0343` 跳到 `0.0605`，副作用比收益更明显。

3. `blend_severe=0.90` 也不值得继续推。
	- `high` 基本与 base 持平，甚至 `pass_rate` 略高。
	- 但 `severe` 反而从 `0.0886` 恶化到 `0.0975`，方向与目标相反。

#### 12.26.4 当前判断

基于这轮 `300 s` 小步长扫描，可以把下一步收敛为：

1. 暂不把 `tr065 / bh060 / bs090` 中任何一个直接推进到正式 `1200 s`。
	- 原因不是它们“完全无效”，而是都没有同时守住 `high` 与 `severe`。

2. 正式候选仍保持 12.23 的固定 `0.60 / 0.55 / 0.85` 基线。

3. 如果还要继续短测，最值得细扫的是 `top_ratio`，但应改成更小步长，例如 `0.62 / 0.63`，而不是继续推 `blend_high` 或 `blend_severe`。
	- 也就是说，当前最有信息量的方向不是“把 alpha 再抬高”，而是细调“上包络取多少个高值探针”。
