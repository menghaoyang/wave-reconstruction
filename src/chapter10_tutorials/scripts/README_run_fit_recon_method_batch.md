# run_fit_recon_method_batch.sh 说明

## 作用
用于规则波或单场景下的重建方法对比，按 case + method 组合依次运行，并汇总误差与时序统计。

## 启动方式
```bash
bash /home/ouc/catkin_ws/src/chapter10_tutorials/scripts/run_fit_recon_method_batch.sh 600
```

## 依赖
- 已完成 `catkin_make` 的工作区。
- 可用的 ROS 环境（`source /home/ouc/catkin_ws/devel/setup.bash`）。
- Python 虚拟环境中可用的绘图脚本依赖。

## 主要参数
- 位置参数 `run_sec`：每个方法运行时长，默认 `600` 秒。
- 环境变量 `FIT_ONLY_MODE`：是否仅保留拟合路径。
- `SIG_ENABLE`、`ZC_ENABLE`：控制 SIG/ZC 分支。
- `GEN_ENABLE`：是否启用生成端。
- `ENABLE_EVAL_NODE`、`ENABLE_CSV_LOGGER`、`ENABLE_EVAL_PLOTS`：控制评估、CSV 和绘图。

## 输出
- `wave_eval/fit_cmp_<timestamp>/`
- 每个 case/method 的 `launch.log`、`reconstruction_error.csv`、`timing.csv`
- 汇总文件 `fit_speed_summary_all.csv`

## 说明
该脚本通过 `common_launch_runner.sh` 统一等待 master、回收进程和查找统计文件。
