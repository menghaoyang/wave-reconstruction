# wave_reconstruction_visual 模块说明

## 作用
封装 RViz 可视化与单一正弦模型发布：
- 重构面三角网格 Marker
- 重构点云（稀疏）
- 单一正弦模型参数与模型点云

## 核心类
- `Visualizer`
  - `set_header(header)`：缓存 header（时间戳/坐标系）
  - `publish_surface_marker(grid, x_centers, y_centers)`
  - `publish_reconstructed_cloud(grid, x_centers, y_centers)`
  - `publish_wave_model(wave_height, peak_kx_cpm, peak_ky_cpm)`
  - `publish_wave_model_cloud(peak_kx_cpm, peak_ky_cpm, wave_height, x_centers, y_centers, grid_lp, stamp)`

## 话题
- `/wave/reconstructed_marker`
- `/wave/reconstructed_cloud`
- `/wave/model_params`
- `/wave/model_cloud`

## 依赖
- `visualization_msgs/Marker`、`MarkerArray`
- `sensor_msgs/PointCloud2`

## 代码位置
- `src/chapter10_tutorials/src/wave_reconstruction_visual.py`
