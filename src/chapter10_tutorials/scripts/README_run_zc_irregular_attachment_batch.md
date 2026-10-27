# run_zc_irregular_attachment_batch.sh 说明

## 作用
用于不规则波附件场景下的 ZC 批量评估，重点观察长周期、强海况下的零上跨稳定性。

## 启动方式
```bash
bash /home/ouc/catkin_ws/src/chapter10_tutorials/scripts/run_zc_irregular_attachment_batch.sh 1200
```

## 依赖
- ROS 工作区可用。
- `wave_reconstruction_eval.launch` 可启动。
- 需要较长等待时间以获得首个统计行。

## 主要参数
- `run_sec`：运行时长，默认 1200 秒。
- `FIRST_ROW_WAIT_SEC`：等待首行统计数据的最长秒数。
- `METHOD` / `RECONSTRUCTION_METHOD`：重建方法入口。
- `SIG_ENABLE`、`ZC_ENABLE`、`GEN_ENABLE`：分支开关。
- `CSV_PREFIX`：输出前缀。

## 输出
- `wave_eval/zc_cmp_irregular_attachment_<timestamp>/`
- 每个 case 的 `stats.csv`、背景文档、launch 日志。
- 总表 `zc_summary.csv`
