# run_sig_livox_bag_15min.sh 说明

## 作用
用于 Livox bag 回放下的 SIG 评估，重点检查 `/wave/params_sig` 的稳定性，适合 15 分钟级运行。

## 启动方式
```bash
bash /home/ouc/catkin_ws/src/chapter10_tutorials/scripts/run_sig_livox_bag_15min.sh 900 /home/ouc/catkin_ws/livox_split_1.bag
```

## 依赖
- 指定 bag 文件存在。
- ROS 工作区与 Python 环境可用。

## 主要参数
- `run_sec`：运行时长，默认 `900` 秒。
- `bag_file`：输入 bag。
- `BAG_RATE`：播放倍率。
- `BAG_START_SEC`：bag 起始时间。
- `ROS_PORT`：独立 master 端口。
- `PROC_X_MIN` / `PROC_X_MAX`：裁剪范围。

## 输出
- `wave_eval/sig_cmp_livox_bag_<timestamp>/`
- `sig_params.csv`、`timing.csv`、`stats.csv`、`context.txt`
- 总表 `sig_summary.csv`
