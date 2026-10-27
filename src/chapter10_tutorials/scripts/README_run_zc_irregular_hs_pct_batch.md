# run_zc_irregular_hs_pct_batch.sh 说明

## 作用
用于不规则波场景的 ZC 指标批量评估，统计 Hs、Tz 及通过率等指标，并生成背景说明文档。

## 启动方式
```bash
bash /home/ouc/catkin_ws/src/chapter10_tutorials/scripts/run_zc_irregular_hs_pct_batch.sh 1200
```

## 依赖
- ROS 工作区已构建。
- `.venv` 中可用 Python。
- 运行时可用 `rostopic`、`roslaunch`。

## 主要参数
- `run_sec`：运行时长。
- `METHOD` / `RECONSTRUCTION_METHOD`：重建方法入口。
- `SIG_ENABLE`、`ZC_ENABLE`、`GEN_ENABLE`：分支开关。
- `CSV_PREFIX`：输出前缀。

## 输出
- `wave_eval/zc_cmp_irregular_hs_pct_<timestamp>/`
- 每个 case 的 `zc_summary.csv`、背景说明 `sea_state_background.md`
