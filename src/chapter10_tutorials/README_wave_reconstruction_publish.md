# wave_reconstruction_publish 模块说明

## 作用
统一构建并发布 `Float32MultiArray` 消息，减少主节点样板代码。

## 核心函数/类
- `build_msgs(...)`：按需构建 params/spectrum/error/grid_stats/debug 消息字典
- `MessagePublisher`：封装发布器并提供：
  - `publish_basic(direction_deg, wave_height, wave_period, spectrum, grid_stats)`
  - `publish_error(rmse, mae, median, count)`
  - `publish_debug(...)`

## 输出消息
- `/wave/params`
- `/wave/direction_spectrum`
- `/wave/reconstruction_error`
- `/wave/grid_stats`
- `/wave/debug_stats`

## 代码位置
- `src/chapter10_tutorials/src/wave_reconstruction_publish.py`
