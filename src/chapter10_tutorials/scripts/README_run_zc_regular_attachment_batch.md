# run_zc_regular_attachment_batch.sh 说明

## 作用
用于规则波附件场景下的 ZC 批量评估，支持不同 `eval_sig_est_height_mode` 的对比。

## 启动方式
```bash
bash /home/ouc/catkin_ws/src/chapter10_tutorials/scripts/run_zc_regular_attachment_batch.sh 240
```

## 依赖
- ROS 工作区可用。
- `wave_reconstruction_eval.launch` 可启动并产出 `/wave/params_zc`。

## 主要参数
- `run_sec`：运行时长，默认 240 秒。
- `EVAL_SIG_EST_HEIGHT_MODE`：评估高度模式，默认 `hm0_spec`。
- `FIRST_ROW_WAIT_SEC`：等待首行统计的时间上限。
- `METHOD` / `RECONSTRUCTION_METHOD`：重建方法入口。
- `SIG_ENABLE`、`ZC_ENABLE`、`GEN_ENABLE`：分支开关。

## 输出
- `wave_eval/zc_cmp_regular_attachment_<timestamp>/`
- 每个 case 的统计 CSV、launch 日志、绘图结果。
