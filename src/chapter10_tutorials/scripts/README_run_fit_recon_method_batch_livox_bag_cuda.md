# run_fit_recon_method_batch_livox_bag_cuda.sh 说明

## 作用
用于 Livox bag 回放场景下的重建方法批量对比，适合离线验证不同算法在同一 bag 上的表现。

## 启动方式
```bash
bash /home/ouc/catkin_ws/src/chapter10_tutorials/scripts/run_fit_recon_method_batch_livox_bag_cuda.sh 600 /home/ouc/catkin_ws/livox_split_1.bag
```

## 依赖
- 指定的 `.bag` 文件存在。
- `.venv` 中已安装 `torch`，并且 CUDA 可用。
- ROS 环境可用。

## 主要参数
- `run_sec`：每个方法的运行时长。
- `bag_file`：输入 bag 路径。
- `BAG_RATE`：播放倍率，默认 `1.0`。
- `BAG_START_SEC`：从 bag 的哪一秒开始播放。
- `METHOD_FILTER`：过滤方法列表。

## 输出
- `wave_eval/fit_cmp_livox_bag_cuda_<timestamp>/`
- 各方法对应的 launch、bag、误差、时序、帧比较日志。
- 汇总文件 `fit_speed_summary_all.csv`。
