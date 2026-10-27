# run_sig_irregular_realtime_batch.sh 说明

## 作用
用于实时不规则波 SIG 评估，按多个海况 case 连续运行，并在运行过程中记录 `/wave/params_sig`。

## 启动方式
```bash
bash /home/ouc/catkin_ws/src/chapter10_tutorials/scripts/run_sig_irregular_realtime_batch.sh 1200
```

## 依赖
- ROS 工作区可用。
- 能够启动 `wave_reconstruction_eval.launch`。

## 主要参数
- `run_sec`：每个 case 的运行时间。
- `METHOD` / `RECONSTRUCTION_METHOD`：重建方法入口。
- `SIG_ENABLE`、`ZC_ENABLE`、`GEN_ENABLE`：分支开关。
- `CSV_PREFIX`：覆盖输出前缀。

## 输出
- `wave_eval/` 下的统计 CSV 和总览图。
- 每个 case 的 launch 日志写入 `/tmp/<prefix>_launch.log`。
