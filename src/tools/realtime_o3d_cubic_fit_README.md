# realtime_o3d_cubic_fit.py 指南

## 概述
`tools/realtime_o3d_cubic_fit.py` 基于 Open3D 实时播放 LiDAR 波浪点云并生成二次/三次多项式曲面。脚本可以：
- 自动检测 CUDA/CuPy/NVRTC 环境，优先启用 GPU；缺失时自动回退到 CPU；
- 同时开启两扇窗口：左侧原始点云、右侧拟合网格；
- 提供播放/暂停、帧步进、视角自适应等交互；
- 可裁剪最稠密的空间区域并估计波向（FFT 谱）与波长。

## 快速启动
```powershell
# 使用默认 CSV、自动稠密区域、640×640 网格、保留全部点
& "D:/python 3.9.4/python.exe" tools/realtime_o3d_cubic_fit.py --region all --fit-degree 3 --grid-res 640 --display-downsample 0 --fit-sample 0 --target-fps 4

# 稠密 5m×5m + GPU 优先 + 12 FPS
& "D:/python 3.9.4/python.exe" tools/realtime_o3d_cubic_fit.py --region dense --grid-size-m 5 --use-gpu --target-fps 12

# 仅渲染前 300 帧，每帧最多显示 6000 点
& "D:/python 3.9.4/python.exe" tools/realtime_o3d_cubic_fit.py --limit-frames 300 --display-downsample 6000 --fit-sample 10000
```

## 界面与快捷键
- **Space**：播放/暂停（默认播放）。
- **← / →**：逐帧后退/前进，两个窗口同步更新。
- **F / f**：重新自适应视角（fit-to-geometry）。
- Open3D 自带鼠标缩放/旋转交互。

## CLI 参数概览
| 参数 | 说明 | 默认 |
| --- | --- | --- |
| `--csv` | CSV 路径；若省略则在工作区自动搜寻 | 自动检测 |
| `--limit-frames` | 限制加载的帧数 | 100000 |
| `--display-downsample` | 每帧显示的最大点数（0 表示全量） | 0 |
| `--fit-sample` | 每帧用于拟合的最大点数（0 表示全量） | 0 |
| `--region` | `dense` 只看最稠密窗口，`all` 使用全域 | `dense` |
| `--grid-size-m` | 稠密窗口边长 | 5.0 |
| `--grid-res` | 网格分辨率（每轴点数） | 1000 |
| `--fit-degree` | 2=二次，3=三次（默认） | 3 |
| `--ridge` | 拟合时的 L2 正则 | 0.0 |
| `--rotate-y-deg` | 绕 Y 轴顺时针旋转度数 | 20 |
| `--use-gpu` | 强制使用 GPU（若 CuPy 可用） | False |
| `--cpu-only` | 禁用 GPU，强制 CPU | False |
| `--target-fps` | 播放帧率 | 10.0 |

## CUDA/CuPy 检测
脚本开头调用 `detect_cuda_env()`：
1. 检测 `cupy` 是否可导入、版本号与 `nvrtc` 是否可用。
2. 通过 `nvidia-smi` 获取驱动与 CUDA 版本，并给出推荐的 CuPy 轮子（如 `cupy-cuda12x`）。
3. 若指定 `--use-gpu` 但缺失 NVRTC，则提示安装 CUDA Toolkit 并自动回退 CPU。

## 数据处理细节
- **排序/索引**：读取 CSV 后按帧排序，构建 `frames_unique/start_idx/end_idx`，以 O(1) 代价切换帧。
- **旋转**：和其他工具保持一致，默认绕 Y 轴顺时针 20°。
- **稠密窗口**：`densest_bbox()` 通过 2D 直方图积分图寻找最拥挤区域，并记录全局/局部 Z 范围以平衡颜色映射。
- **拟合**：`fit_surface()` 优先尝试 GPU（CuPy `lstsq` 或 `solve`），失败后降级 CPU。
- **波向估计**：`compute_wave_direction()` 对拟合网格执行 2D FFT，返回波向角、波长及谱能量，结果会在控制台输出，例如：`wave_dir=128.4deg lambda~3.12m`。

## 性能调优
1. **降采样**：优先限制 `--display-downsample`，保持视觉流畅；若拟合仍慢，再限制 `--fit-sample`。
2. **网格密度**：`--grid-res` 增加会成倍提升三角面数，建议逐步从 400→640→1000。
3. **帧率**：降低 `--target-fps` 可以给拟合更多时间；为完全逐帧分析可设为 0.1 并手动用箭头切换。
4. **GPU**：确保安装与 CUDA 版本匹配的 CuPy，例如 `pip install cupy-cuda12x`，并在 PATH 中包含 `nvrtc64_xx.dll`（CUDA Toolkit）。

## 常见问题
- **窗口报 "Can't find filter element"**：已在脚本中将 Open3D 日志降到 Error，可忽略。
- **CuPy 导入失败**：检查 `pip list`，或在 README 根目录执行 `pip install cupy-cuda11x`（根据 `detect_cuda_env` 提示选择）。
- **黑屏**：若 GPU 驱动过旧或 Open3D 不兼容，请更新 NVIDIA 驱动或使用 `--cpu-only`。
- **fps 不稳定**：增大 `--interval-ms`（等效于降低 `--target-fps`），同时减小 `--display-downsample`。

## 工作流建议
1. 使用 `plot_pointcloud_by_frame.py` 快速预览帧并记下关注的帧范围。
2. 在本脚本中设置 `--limit-frames` 来聚焦那段时间窗口。
3. 若需要某帧的静态高质量图像，再切换至 `reconstruct_quadratic_first_frame.py` 进行高阶拟合与 PNG 输出。

## 拓展
- 可在 `set_frame()` 中加入更多指标（如点数统计、RMSE）并显示到窗口标题。
- 若需保存实时结果，可结合 Open3D 的截图 API（`viewer.capture_screen_image()`）或系统录屏。
