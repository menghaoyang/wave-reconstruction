# reconstruct_quadratic_first_frame.py 指南

## 目标
该脚本用于选定 CSV 中的某一帧，对其稠密区域或全域点云进行多项式表面拟合（默认二次，可拓展至更高阶），并以单窗口或多窗口方式展示原始点云与拟合结果，同时支持高分辨率 PNG 导出、窗口最大化/全屏、自动旋转等功能。

## 核心流程
1. **选帧**：
   - 通过 `--frame-value` 指定具体帧号，或用 `--frame-rank` 选择按文件顺序出现的第 N 个独特帧。
   - 默认会自动搜索 CSV（脚本所在目录的上一层）并选第 2 个出现的帧。
2. **提取/旋转**：读取目标帧后，可用 `--rotate-y-deg`（默认 20°）将 (x,z) 绕 Y 轴顺时针旋转，使坐标与其他工具保持一致。
3. **区域选择**：
   - `--region dense`（默认）在点云范围内寻找最密集的 `--grid-size-m` × `--grid-size-m` 区域；
   - `--region all` 则使用整帧数据。
4. **拟合**：
   - `--poly-degree` 控制多项式总阶数（≥2），内部通过 `_poly_terms_xy` 构建设计矩阵，可选 `--ridge` 添加 L2 正则以抑制高阶振荡。
5. **渲染**：
   - `--combined` 在一张图展示原始点云 + 二次拟合 + 目标高阶拟合；
   - 默认为多窗口模式，分别展示原始点云、二次拟合、目标高阶拟合；所有窗口均尝试最大化/全屏。
6. **导出**：
   - `--save` 指定单图保存路径或目录（根据 `--combined` 模式）;
   - `--save-size-px` 允许以像素维度重设输出尺寸，例如 3840x2160；
   - `--no-show` 可跳过 `plt.show()`，实现批量离线渲染。

## 常用命令
```powershell
# 全局 4 次拟合 + 220×220 网格 + 4K 输出（不弹窗）
& "D:/python 3.9.4/python.exe" tools/reconstruct_quadratic_first_frame.py `
  --region all --poly-degree 4 --grid-res 220 --rotate-y-deg 20 `
  --save-size-px 3840x2160 --save reconstruct_fine_all_deg4.png --no-show

# 稠密 5m×5m 区域，比较二次和三次拟合
& "D:/python 3.9.4/python.exe" tools/reconstruct_quadratic_first_frame.py `
  --region dense --grid-size-m 5 --poly-degree 3 --frame-rank 1

# 仅测试窗口/后端是否可用
& "D:/python 3.9.4/python.exe" tools/reconstruct_quadratic_first_frame.py --test-window --backend TkAgg
```

## 重要参数
| 参数 | 说明 | 默认 |
| --- | --- | --- |
| `--csv` | CSV 路径；若省略则自动搜索 `1_point_*.csv` | 自动检测 |
| `--frame-value` | 指定帧号（整数）；优先级高于 `--frame-rank` | None |
| `--frame-rank` | 第 N 个独特帧（按文件顺序） | 2 |
| `--region` | `dense` / `all` | `dense` |
| `--grid-size-m` | 稠密区域边长 | 3.0 |
| `--poly-degree` | 拟合多项式阶数（≥2） | 3 |
| `--ridge` | L2 正则强度 | 0.0 |
| `--grid-res` | 绘制表面时的网格密度 | 120 |
| `--combined` | 单窗口模式 | False |
| `--rotate-y-deg` | Y 轴顺时针旋转角度 | 20 |
| `--save-dpi` | PNG 存储 DPI | 200 |
| `--save-size-px` | 保存尺寸（例如 1920x1080） | None |
| `--maximize/--fullscreen` | 控制窗口尺寸 | `--maximize` 默认 True |
| `--no-show` | 阻止 `plt.show()`（适合批处理） | False |

## 输出约定
- **单窗口模式 (`--combined`)**：保存为 `reconstruct_frame_<frame>_<region>.png` 或 `--save` 指定的路径。
- **多窗口模式**：输出 `_orig`, `_deg2`, `_degN` 等后缀的多张 PNG。
- 所有图像默认写入 CSV 同级目录，除非 `--save` 明确给出路径或目录。

## 调优建议
1. **高阶拟合稳定性**：对于 4 次及以上多项式，可适当增大 `--ridge` 或 `--grid-size-m`，避免局部噪声导致振荡。
2. **旋转角度**：若与其他脚本保持一致，建议沿用默认 20°；如需对比原始坐标，可设为 0。
3. **稠密区域不足**：若 `dense` 模式提示“不足的点”，可增大 `--grid-size-m` 或切换到 `--region all`。
4. **大数据性能**：利用 `--frame-value` 直接锁定感兴趣帧，避免按秩扫描大量独特帧。

## 常见问题
- **找不到 CSV**：脚本会搜索 `tools/..` 及其父目录；若数据另存，请显式传 `--csv`。
- **窗口不显示**：确保 Tk/Qt/Wx 其中之一可用，或设置 `--backend TkAgg` 并安装 tkinter。
- **PNG 尺寸不符**：`--save-size-px` 需要同时指定 `--save`；若为多窗口模式，保存路径会自动拆分。
- **无帧数据**：可能是列索引或分隔符 (`--sep`) 设置错误，或 CSV 第一帧为空。

## 典型工作流
1. 使用 `plot_pointcloud_by_frame.py` 浏览帧并确定目标帧号。
2. 在本脚本中设置 `--frame-value`、`--region`、`--poly-degree` 等参数，生成高分辨率 PNG。
3. 若需要连续动态效果，可转至 `realtime_o3d_cubic_fit.py` 进行实时演示。
