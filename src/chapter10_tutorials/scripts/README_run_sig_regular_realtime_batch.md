# run_sig_regular_realtime_batch.sh 说明

## 作用
用于规则波实时 SIG 评估，默认以固定单分量或简单规则波参数运行。

## 启动方式
```bash
bash /home/ouc/catkin_ws/src/chapter10_tutorials/scripts/run_sig_regular_realtime_batch.sh 240
```

## 依赖
- ROS 工作区已构建。
- `wave_reconstruction_eval.launch` 可正常启动。

## 主要参数
- `run_sec`：每个 case 的运行时长。
- `METHOD` / `RECONSTRUCTION_METHOD`：重建方法入口。
- `SIG_ENABLE`、`ZC_ENABLE`、`GEN_ENABLE`：分支开关。
- `CSV_PREFIX`：统一输出前缀。

## 输出
- `wave_eval/` 下的统计和图像结果。
- 每个 case 的 launch 日志写入 `/tmp/<prefix>_launch.log`。
