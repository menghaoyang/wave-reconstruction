# run_sig_irregular_hs_pct_batch.sh 说明

## 作用
用于不规则波场景的 SIG 指标批量评估，统计 Hs、A、tide、探针数量等指标，并生成背景说明文档。

## 启动方式
```bash
bash /home/ouc/catkin_ws/src/chapter10_tutorials/scripts/run_sig_irregular_hs_pct_batch.sh 600
```

## 依赖
- ROS 工作区已构建。
- 运行时可用 `rostopic`、`roslaunch`。
- `.venv` 中可用 Python。

## 主要参数
- `run_sec`：运行时长。
- `METHOD` / `RECONSTRUCTION_METHOD`：重建方法入口，默认 `fft`。
- `SIG_ENABLE`、`ZC_ENABLE`、`GEN_ENABLE`：控制各分支开关。
- `CSV_PREFIX`：自定义输出前缀。

## 输出
- `wave_eval/sig_cmp_irregular_hs_pct_<timestamp>/`
- 每个 case 的 `sig_params.csv`、`timing.csv`、`stats.csv`、背景说明 `sea_state_background.md`
- 总表 `sig_summary.csv`
