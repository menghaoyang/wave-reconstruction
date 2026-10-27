# run_fit_recon_method_batch_irregular_cuda.sh 说明

## 作用
用于不规则波随机采样场景下的重建方法批量对比，重点评估 CUDA 版本 `neural`/`neural_cuda` 相关路径。

## 启动方式
```bash
bash /home/ouc/catkin_ws/src/chapter10_tutorials/scripts/run_fit_recon_method_batch_irregular_cuda.sh 600
```

## 依赖
- ROS 工作区已构建。
- `.venv` 中已安装 `torch`，并且 CUDA 可用。
- `capture_wave_frame_comparison.py` 和 `plot_fit_recon_method_results.py` 可执行。

## 主要参数
- `run_sec`：单次运行时长。
- `FRAME_COMPARE_ENABLE`：是否截取帧比较结果。
- `FRAME_COMPARE_SAVE_PNG`：是否保存 PNG。
- `RVIZ_COMPARE_ENABLE`：是否启动 RViz 观察。
- `METHOD_FILTER`：按方法过滤执行，比如 `fft,mls`。

## 输出
- `wave_eval/fit_cmp_irregular_cuda_<timestamp>/`
- 每个 case/method 的 launch 日志、误差 CSV、时序 CSV、帧比较图和 RViz 日志。
- 汇总文件 `fit_speed_summary_all.csv`。
