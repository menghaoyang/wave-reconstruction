import argparse
import os
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Optional, List, Tuple, Dict

import numpy as np
import pandas as pd
import matplotlib as mpl

try:
    import torch
    import torch.nn as nn
    import torch.optim as optim
    HAS_TORCH = True
except ImportError:
    HAS_TORCH = False

# --- Matplotlib backend bootstrapping -------------------------------------------------
# We configure the backend ahead of importing pyplot so that interactive windows work
# reliably even when the user does not pass --backend explicitly.
def _get_cli_backend() -> Optional[str]:
    for i, a in enumerate(sys.argv):
        if a == '--backend' and i + 1 < len(sys.argv):
            return sys.argv[i + 1]
        if a.startswith('--backend='):
            return a.split('=', 1)[1]
    return None


def _configure_backend(cli_backend: Optional[str]) -> str:
    # If user specified, try that first
    if cli_backend:
        try:
            mpl.use(cli_backend, force=True)
            return cli_backend
        except Exception:
            pass
    # Try common interactive backends
    for cand in ("TkAgg", "Qt5Agg", "WXAgg"):
        try:
            mpl.use(cand, force=True)
            return cand
        except Exception:
            continue
    # Fall back to whatever default is configured
    return mpl.get_backend()


_selected_backend = _configure_backend(_get_cli_backend())

import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.animation import FuncAnimation  # noqa: E402
from matplotlib.widgets import Slider  # noqa: E402
try:
    import plotly.graph_objects as go  # type: ignore
except Exception:
    go = None  # type: ignore

try:
    import open3d as o3d  # type: ignore
except Exception:
    o3d = None  # type: ignore

# Default dataset heuristics so the user can simply run the script without
# specifying --csv each time.
DEFAULT_CSV_NAME = "1_point_2025-07-20_15-48-49.csv"
DEFAULT_CSV_PATH = (Path(__file__).resolve().parent.parent / DEFAULT_CSV_NAME)

# A fixed clockwise rotation keeps the visual orientation consistent with the reference view.
# User requested 20 degrees counter-clockwise (which is -20 degrees clockwise).
FIXED_ROTATE_Y_DEG = 25

try:
    from mpl_toolkits.mplot3d import Axes3D  # noqa: F401 - needed for 3D
except Exception:
    Axes3D = None  # type: ignore


def read_csv_frames(
    csv_path: Path,
    has_header: bool = False,
    frame_col: int = 3,
    x_col: int = 4,
    y_col: int = 5,
    z_col: int = 6,
    sep: str = ",",
    limit_frames: Optional[int] = None,
    downsample_per_frame: Optional[int] = None,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """
    Read CSV and return (frames_unique, frame_index, x, y, z).

    - Columns are 1-based indexes by convention (per user description).
    - If has_header is False, header=None; otherwise the first row is header.
    - For large files, this function loads selected columns only.
    """
    if not csv_path.exists():
        raise FileNotFoundError(f"CSV not found: {csv_path}")

    # Configure pandas to load only the necessary numeric columns while tolerating
    # malformed entries (they are cleaned up later).
    header = 0 if has_header else None
    # Convert 1-based to 0-based indices for pandas usecols
    usecols = [frame_col - 1, x_col - 1, y_col - 1, z_col - 1]

    df = pd.read_csv(
        csv_path,
        header=header,
        usecols=usecols,
        dtype=str,  # read as string first for robust coercion
        sep=sep,
        engine="c",
        low_memory=True,
    )

    # Rename columns for consistency
    df.columns = ["frame", "x", "y", "z"]

    # Convert to numeric, coerce errors to NaN then drop
    for col in ("frame", "x", "y", "z"):
        df[col] = pd.to_numeric(df[col].str.strip(), errors='coerce')
    before = len(df)
    df = df.dropna(subset=["frame", "x", "y", "z"]).reset_index(drop=True)
    after = len(df)
    if after < before:
        print(f"[warn] Dropped {before - after} rows with non-numeric values")

    # Frame numbers might be float after coercion; convert to int safely
    df["frame"] = df["frame"].round().astype(int)

    # Downsample per frame if requested
    if downsample_per_frame is not None and downsample_per_frame > 0:
        df = (
            df.groupby("frame", sort=True)
            .apply(
                lambda g: g.sample(n=min(len(g), downsample_per_frame), random_state=0),
                include_groups=False,
            )
            .reset_index(level=0)
            .reset_index(drop=True)
        )

    # Limit number of frames if requested
    if limit_frames is not None and limit_frames > 0:
        frames_unique = np.sort(df["frame"].unique())
        keep = set(frames_unique[:limit_frames])
        df = df[df["frame"].isin(keep)]

    frames = df["frame"].to_numpy()
    x = df["x"].to_numpy()
    y = df["y"].to_numpy()
    z = df["z"].to_numpy()

    frames_unique = np.unique(frames)
    # Build an index pointer array for quick slicing per frame. Sorting guarantees that
    # every frame occupies a contiguous block, enabling O(1) slicing during playback.
    order = np.argsort(frames, kind="mergesort")
    frames_sorted = frames[order]
    x_sorted = x[order]
    y_sorted = y[order]
    z_sorted = z[order]

    # Indices where each new frame starts
    unique_vals, start_idx = np.unique(frames_sorted, return_index=True)
    # Add end sentinel for easy slicing
    end_idx = np.r_[start_idx[1:], [len(frames_sorted)]]

    return unique_vals, start_idx, end_idx, x_sorted, y_sorted, z_sorted


def _rotate_y_axis(x: np.ndarray, z: np.ndarray, degrees: float) -> Tuple[np.ndarray, np.ndarray]:
    """Rotate (x,z) coordinates about the Y-axis by the given degrees (clockwise when looking down +y)."""
    if abs(degrees) < 1e-6:
        return x, z
    rad = np.deg2rad(degrees)
    c = float(np.cos(rad))
    s = float(np.sin(rad))
    xr = x * c + z * s
    zr = -x * s + z * c
    return xr, zr


@dataclass
class ReconConfig:
    method: str
    grid_resolution: int
    gaussian_kernel: int
    gaussian_sigma: float
    mls_radius: float
    mls_regularization: float
    mls_batch_size: int
    fft_cutoff: float
    max_frames: int
    domain_percentile: float
    output_path: Optional[Path]
    mesh_dir: Optional[Path]
    plotly_html: Optional[Path]
    poisson_depth: int
    poisson_scale: float
    poisson_density_quantile: float
    poisson_normal_radius: float
    poisson_normal_nn: int
    poisson_ray_margin: float
    neural_hidden: int
    neural_layers: int
    neural_epochs: int
    neural_batch: int
    neural_lr: float
    neural_l2: float
    neural_train_points: int


@dataclass
class ReconResult:
    frame: int
    surface: np.ndarray
    rmse: float


def _compute_domain(x: np.ndarray, y: np.ndarray, percentile: float) -> Tuple[float, float, float, float]:
    lo = max(0.0, min(percentile, 49.0))
    hi = 100.0 - lo
    xmin = float(np.nanpercentile(x, lo))
    xmax = float(np.nanpercentile(x, hi))
    ymin = float(np.nanpercentile(y, lo))
    ymax = float(np.nanpercentile(y, hi))
    if xmax - xmin < 1e-6:
        xmax = xmin + 1.0
    if ymax - ymin < 1e-6:
        ymax = ymin + 1.0
    return xmin, xmax, ymin, ymax


def _build_grid(xmin: float, xmax: float, ymin: float, ymax: float, resolution: int) -> Tuple[np.ndarray, np.ndarray]:
    resolution = max(8, resolution)
    xs = np.linspace(xmin, xmax, resolution)
    ys = np.linspace(ymin, ymax, resolution)
    gx, gy = np.meshgrid(xs, ys, indexing='ij')
    return gx, gy


def _grid_average_height(
    x: np.ndarray,
    y: np.ndarray,
    z: np.ndarray,
    xmin: float,
    xmax: float,
    ymin: float,
    ymax: float,
    resolution: int,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    x_edges = np.linspace(xmin, xmax, resolution + 1)
    y_edges = np.linspace(ymin, ymax, resolution + 1)
    sums, _, _ = np.histogram2d(x, y, bins=[x_edges, y_edges], weights=z)
    counts, _, _ = np.histogram2d(x, y, bins=[x_edges, y_edges])
    with np.errstate(invalid='ignore'):
        grid = np.divide(sums, counts, out=np.full_like(sums, np.nan), where=counts > 0)
    x_centers = 0.5 * (x_edges[:-1] + x_edges[1:])
    y_centers = 0.5 * (y_edges[:-1] + y_edges[1:])
    gx, gy = np.meshgrid(x_centers, y_centers, indexing='ij')
    return gx, gy, grid


def _gaussian_kernel(size: int, sigma: float) -> np.ndarray:
    size = max(3, size | 1)
    sigma = max(1e-3, sigma)
    ax = np.linspace(-(size - 1) / 2.0, (size - 1) / 2.0, size)
    kernel = np.exp(-0.5 * (ax / sigma) ** 2)
    kernel = np.outer(kernel, kernel)
    kernel /= kernel.sum()
    return kernel


def _convolve2d(data: np.ndarray, kernel: np.ndarray) -> np.ndarray:
    pad_x = kernel.shape[0] // 2
    pad_y = kernel.shape[1] // 2
    padded = np.pad(data, ((pad_x, pad_x), (pad_y, pad_y)), mode='reflect')
    out = np.empty_like(data, dtype=float)
    for i in range(out.shape[0]):
        for j in range(out.shape[1]):
            window = padded[i:i + kernel.shape[0], j:j + kernel.shape[1]]
            out[i, j] = float(np.sum(window * kernel))
    return out


def _smooth_grid(grid: np.ndarray, kernel: np.ndarray) -> np.ndarray:
    mask = ~np.isnan(grid)
    if not mask.any():
        return np.zeros_like(grid)
    filled = np.where(mask, grid, 0.0)
    convolved = _convolve2d(filled, kernel)
    weight = _convolve2d(mask.astype(float), kernel)
    with np.errstate(invalid='ignore'):
        smoothed = np.divide(convolved, weight, out=np.full_like(convolved, np.nan), where=weight > 1e-6)
    fallback = np.nanmean(grid)
    return np.where(np.isnan(smoothed), fallback, smoothed)


def _poisson_surface(
    x: np.ndarray,
    y: np.ndarray,
    z: np.ndarray,
    grid_x: np.ndarray,
    grid_y: np.ndarray,
    xmin: float,
    xmax: float,
    ymin: float,
    ymax: float,
    config: ReconConfig,
) -> np.ndarray:
    """
    使用泊松表面重建算法从点云数据创建连续表面。
    
    泊松重建是一种基于隐式函数的表面重建方法，它通过求解泊松方程来重建
    一个近似于输入点云的表面。该方法能够创建封闭、水密的表面，适合于
    波浪表面的重建。
    
    参数:
        x, y, z: 点云坐标数组
        grid_x, grid_y: 网格坐标
        xmin, xmax, ymin, ymax: 数据边界
        config: 包含泊松重建参数的配置对象
        
    返回:
        表面高度值数组，形状与grid_x相同
    """
    if o3d is None:
        raise RuntimeError('open3d is not installed; pip install open3d to enable Poisson reconstruction.')
    if x.size == 0:
        return np.zeros_like(grid_x)

    # 将点云数据转换为Open3D点云对象
    pts = np.stack([x, y, z], axis=1)
    pcd = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(pts))
    try:
        # 估计点云法向量，这是泊松重建的关键步骤
        # 使用混合搜索策略，结合半径和最近邻数量
        pcd.estimate_normals(
            search_param=o3d.geometry.KDTreeSearchParamHybrid(
                radius=max(config.poisson_normal_radius, 1e-3),
                max_nn=max(4, config.poisson_normal_nn),
            )
        )
        # 执行泊松表面重建
        # depth参数控制重建的分辨率，值越高细节越丰富
        # scale参数控制重建的尺度，影响表面平滑度
        mesh, densities = o3d.geometry.TriangleMesh.create_from_point_cloud_poisson(
            pcd,
            depth=max(4, config.poisson_depth),
            scale=max(1.0, config.poisson_scale),
            linear_fit=True,
        )
    except Exception as exc:
        raise RuntimeError(f'open3d Poisson solver failed: {exc}') from exc

    densities = np.asarray(densities)
    if densities.size:
        quant = float(np.clip(config.poisson_density_quantile, 0.0, 0.5))
        threshold = np.quantile(densities, quant)
        mesh.remove_vertices_by_mask(densities < threshold)
    mesh.remove_duplicated_vertices()
    mesh.remove_degenerate_triangles()
    mesh.remove_unreferenced_vertices()
    bbox = o3d.geometry.AxisAlignedBoundingBox(
        min_bound=(xmin, ymin, float(np.nanmin(z) - config.poisson_ray_margin)),
        max_bound=(xmax, ymax, float(np.nanmax(z) + config.poisson_ray_margin)),
    )
    mesh = mesh.crop(bbox)
    if len(mesh.triangles) == 0:
        raise RuntimeError('Poisson reconstruction produced an empty mesh after cropping.')
    if not hasattr(o3d, 't'):
        raise RuntimeError('open3d.t module is unavailable; upgrade open3d>=0.16 for raycasting support.')

    try:
        tmesh = o3d.t.geometry.TriangleMesh.from_legacy(mesh)
        scene = o3d.t.geometry.RaycastingScene()
        _ = scene.add_triangles(tmesh)
    except Exception as exc:
        raise RuntimeError(f'Failed to initialize open3d raycasting scene: {exc}') from exc

    z_top = float(np.nanmax(z) + config.poisson_ray_margin)
    origins = np.stack([grid_x.ravel(), grid_y.ravel(), np.full(grid_x.size, z_top)], axis=1).astype(np.float32)
    directions = np.tile(np.array([0.0, 0.0, -1.0], dtype=np.float32), (origins.shape[0], 1))
    heights = np.full(origins.shape[0], np.nan, dtype=float)
    rays = np.concatenate([origins, directions], axis=1)
    step = max(1024, config.grid_resolution)
    for start in range(0, rays.shape[0], step):
        batch = rays[start:start + step]
        res = scene.cast_rays(o3d.core.Tensor(batch))
        t_hit = np.asarray(res['t_hit']).reshape(-1)
        mask = np.isfinite(t_hit)
        if mask.any():
            orig_batch = origins[start:start + step]
            dir_batch = directions[start:start + step]
            idx = np.nonzero(mask)[0]
            heights[start + idx] = orig_batch[idx, 2] + dir_batch[idx, 2] * t_hit[idx]
    surface = heights.reshape(grid_x.shape)
    if np.isnan(surface).all():
        raise RuntimeError('No Poisson intersections found across the reconstruction grid.')
    fill_val = float(np.nanmean(surface)) if np.isfinite(np.nanmean(surface)) else float(np.nanmean(z))
    surface = np.where(np.isnan(surface), fill_val, surface)
    return surface


def _normalize_xy(x: np.ndarray, y: np.ndarray, xmin: float, xmax: float, ymin: float, ymax: float) -> np.ndarray:
    dx = max(xmax - xmin, 1e-6)
    dy = max(ymax - ymin, 1e-6)
    nx = ((x - xmin) / dx) * 2.0 - 1.0
    ny = ((y - ymin) / dy) * 2.0 - 1.0
    return np.stack([nx, ny], axis=1).astype(np.float32)


class _TinyMLP:
    def __init__(self, in_dim: int, hidden_dim: int, hidden_layers: int, rng: np.random.Generator):
        hidden_layers = max(1, hidden_layers)
        dims = [in_dim] + [hidden_dim] * hidden_layers + [1]
        self.weights: List[np.ndarray] = []
        self.biases: List[np.ndarray] = []
        for i in range(len(dims) - 1):
            limit = np.sqrt(6.0 / (dims[i] + dims[i + 1]))
            w = rng.uniform(-limit, limit, size=(dims[i], dims[i + 1])).astype(np.float32)
            b = np.zeros(dims[i + 1], dtype=np.float32)
            self.weights.append(w)
            self.biases.append(b)

    def forward_with_cache(self, x: np.ndarray) -> Tuple[np.ndarray, List[np.ndarray], List[np.ndarray]]:
        h_values = [x]
        z_values: List[np.ndarray] = []
        h = x
        for idx in range(len(self.weights) - 1):
            z = h @ self.weights[idx] + self.biases[idx]
            z_values.append(z)
            h = np.tanh(z)
            h_values.append(h)
        out = h @ self.weights[-1] + self.biases[-1]
        return out, h_values, z_values

    def predict(self, x: np.ndarray) -> np.ndarray:
        h = x
        for idx in range(len(self.weights) - 1):
            h = np.tanh(h @ self.weights[idx] + self.biases[idx])
        out = h @ self.weights[-1] + self.biases[-1]
        return out.ravel()


def _train_mlp(
    model: _TinyMLP,
    coords: np.ndarray,
    targets: np.ndarray,
    epochs: int,
    batch_size: int,
    lr: float,
    l2: float,
    rng: np.random.Generator,
) -> None:
    n = coords.shape[0]
    if n == 0:
        return
    batch_size = max(32, min(batch_size, n))
    lr = float(max(lr, 1e-5))
    l2 = max(l2, 0.0)
    for _ in range(max(1, epochs)):
        perm = rng.permutation(n)
        coords_shuff = coords[perm]
        targets_shuff = targets[perm]
        for start in range(0, n, batch_size):
            xb = coords_shuff[start:start + batch_size]
            yb = targets_shuff[start:start + batch_size][:, None]
            out, h_vals, z_vals = model.forward_with_cache(xb)
            if not np.isfinite(out).all():
                continue
            diff = out - yb
            if not np.isfinite(diff).all():
                continue
            delta = (2.0 / xb.shape[0]) * diff
            grads_w: List[np.ndarray] = [np.zeros_like(w) for w in model.weights]
            grads_b: List[np.ndarray] = [np.zeros_like(b) for b in model.biases]
            grads_w[-1] = h_vals[-1].T @ delta + l2 * model.weights[-1]
            grads_b[-1] = delta.sum(axis=0)
            back = delta
            for layer in reversed(range(len(model.weights) - 1)):
                deriv = 1.0 - np.tanh(z_vals[layer]) ** 2
                back = (back @ model.weights[layer + 1].T) * deriv
                grads_w[layer] = h_vals[layer].T @ back + l2 * model.weights[layer]
                grads_b[layer] = back.sum(axis=0)
            for layer in range(len(model.weights)):
                model.weights[layer] -= lr * grads_w[layer]
                model.biases[layer] -= lr * grads_b[layer]


def _neural_surface_torch(
    x: np.ndarray,
    y: np.ndarray,
    z: np.ndarray,
    grid_x: np.ndarray,
    grid_y: np.ndarray,
    xmin: float,
    xmax: float,
    ymin: float,
    ymax: float,
    config: ReconConfig,
) -> np.ndarray:
    """PyTorch implementation of neural surface reconstruction with CUDA support."""
    device = torch.device('cuda' if torch.cuda.is_available() else 'cpu')
    
    # Normalize inputs
    coords = _normalize_xy(x, y, xmin, xmax, ymin, ymax)
    targets = z.astype(np.float32)
    
    # Subsample if needed
    if coords.shape[0] > config.neural_train_points:
        rng = np.random.default_rng(0)
        idx = rng.choice(coords.shape[0], size=config.neural_train_points, replace=False)
        coords = coords[idx]
        targets = targets[idx]
        
    # Convert to tensors
    X_train = torch.from_numpy(coords).float().to(device)
    y_train = torch.from_numpy(targets).float().unsqueeze(1).to(device)
    
    # Build model
    layers = []
    in_dim = 2
    hidden_dim = max(8, config.neural_hidden)
    num_layers = max(1, config.neural_layers)
    
    for _ in range(num_layers):
        layers.append(nn.Linear(in_dim, hidden_dim))
        layers.append(nn.Tanh())
        in_dim = hidden_dim
    layers.append(nn.Linear(in_dim, 1))
    
    model = nn.Sequential(*layers).to(device)
    
    # Optimizer
    optimizer = optim.Adam(model.parameters(), lr=config.neural_lr, weight_decay=config.neural_l2)
    criterion = nn.MSELoss()
    
    # Training loop
    batch_size = max(32, config.neural_batch)
    num_samples = X_train.shape[0]
    num_batches = (num_samples + batch_size - 1) // batch_size
    
    model.train()
    for epoch in range(config.neural_epochs):
        # Shuffle
        perm = torch.randperm(num_samples, device=device)
        X_shuff = X_train[perm]
        y_shuff = y_train[perm]
        
        for i in range(num_batches):
            start = i * batch_size
            end = min(start + batch_size, num_samples)
            xb = X_shuff[start:end]
            yb = y_shuff[start:end]
            
            optimizer.zero_grad()
            pred = model(xb)
            loss = criterion(pred, yb)
            loss.backward()
            optimizer.step()
            
    # Predict on grid
    model.eval()
    grid_coords = _normalize_xy(grid_x.ravel(), grid_y.ravel(), xmin, xmax, ymin, ymax)
    X_grid = torch.from_numpy(grid_coords).float().to(device)
    
    with torch.no_grad():
        # Process grid in chunks to avoid OOM
        preds = []
        chunk_size = 100000
        for i in range(0, X_grid.shape[0], chunk_size):
            chunk = X_grid[i:i+chunk_size]
            pred_chunk = model(chunk)
            preds.append(pred_chunk.cpu().numpy())
            
    return np.concatenate(preds).reshape(grid_x.shape)


def _neural_surface(
    x: np.ndarray,
    y: np.ndarray,
    z: np.ndarray,
    grid_x: np.ndarray,
    grid_y: np.ndarray,
    xmin: float,
    xmax: float,
    ymin: float,
    ymax: float,
    config: ReconConfig,
) -> np.ndarray:
    """
    使用神经网络从点云数据创建平滑表面。
    
    该方法训练一个小型多层感知机(MLP)来学习点云到表面的映射关系。
    神经网络能够学习复杂的非线性关系，适合于重建具有复杂几何特征的
    波浪表面。这种方法特别适合于处理噪声较大或分布不均匀的点云数据。
    
    参数:
        x, y, z: 点云坐标数组
        grid_x, grid_y: 网格坐标
        xmin, xmax, ymin, ymax: 数据边界
        config: 包含神经网络参数的配置对象
        
    返回:
        表面高度值数组，形状与grid_x相同
    """
    if x.size == 0:
        return np.zeros_like(grid_x)

    # Use PyTorch implementation if available and CUDA is present
    if HAS_TORCH and torch.cuda.is_available():
        return _neural_surface_torch(x, y, z, grid_x, grid_y, xmin, xmax, ymin, ymax, config)

    # 创建随机数生成器，确保结果可重现
    rng = np.random.default_rng(0)
    # 将点云坐标归一化到[-1,1]范围
    coords = _normalize_xy(x, y, xmin, xmax, ymin, ymax)
    targets = z.astype(np.float32)
    # 如果点云数量超过训练点数限制，进行随机采样
    if coords.shape[0] > config.neural_train_points:
        idx = rng.choice(coords.shape[0], size=config.neural_train_points, replace=False)
        coords = coords[idx]
        targets = targets[idx]
    # 创建小型MLP模型
    model = _TinyMLP(2, max(8, config.neural_hidden), max(1, config.neural_layers), rng)
    # 训练模型
    _train_mlp(
        model,
        coords,
        targets,
        epochs=config.neural_epochs,
        batch_size=max(32, config.neural_batch),
        lr=config.neural_lr,
        l2=config.neural_l2,
        rng=rng,
    )
    # 归一化网格坐标
    grid_coords = _normalize_xy(grid_x.ravel(), grid_y.ravel(), xmin, xmax, ymin, ymax)
    # 使用训练好的模型预测网格点高度
    preds = model.predict(grid_coords)
    return preds.reshape(grid_x.shape)


def _mls_surface(
    x: np.ndarray,
    y: np.ndarray,
    z: np.ndarray,
    grid_x: np.ndarray,
    grid_y: np.ndarray,
    radius: float,
    regularization: float,
    batch_size: int,
) -> np.ndarray:
    """
    使用移动最小二乘(MLS)方法从点云数据创建平滑表面。
    
    MLS是一种局部加权拟合方法，对于每个网格点，它会考虑周围一定半径内的
    点云数据，并根据距离分配权重，然后计算加权平均高度。这种方法能够创建
    平滑的表面，同时保留点云的主要特征。
    
    参数:
        x, y, z: 点云坐标数组
        grid_x, grid_y: 网格坐标
        radius: 影响半径，控制每个网格点考虑的邻域大小
        regularization: 正则化参数，防止除以零
        batch_size: 批处理大小，控制内存使用
        
    返回:
        表面高度值数组，形状与grid_x相同
    """
    # 将点云投影到XY平面
    pts = np.stack([x, y], axis=1)
    # 将网格点展平为二维点集
    grid_pts = np.stack([grid_x.ravel(), grid_y.ravel()], axis=1)
    # 高斯核的标准差，用于计算权重
    sigma = max(radius * 0.5, 1e-3)
    # 初始化输出数组
    out = np.empty(grid_pts.shape[0], dtype=float)
    # 处理半径为0的特殊情况
    if radius <= 0:
        radius_sq = np.inf
    else:
        radius_sq = radius ** 2
    n = pts.shape[0]
    if n == 0:
        out.fill(np.nan)
    else:
        # 分批处理网格点以控制内存使用
        for start in range(0, grid_pts.shape[0], batch_size):
            batch = grid_pts[start:start + batch_size]
            # 计算点云到当前批网格点的距离
            diff = pts[:, None, :] - batch[None, :, :]
            dist2 = np.sum(diff * diff, axis=2)
            # 使用高斯核计算权重
            weights = np.exp(-0.5 * dist2 / (sigma ** 2))
            # 如果指定了有限半径，将超出半径的权重设为0
            if np.isfinite(radius_sq):
                weights[dist2 > radius_sq] = 0.0
            # 计算加权平均高度
            numer = (weights * z[:, None]).sum(axis=0)
            denom = weights.sum(axis=0) + regularization
            out[start:start + batch_size] = np.where(denom > 1e-9, numer / denom, np.nan)
    # 恢复网格形状
    return out.reshape(grid_x.shape)


def _fill_nans_with_mean(grid: np.ndarray) -> np.ndarray:
    filled = grid.copy()
    mean_val = float(np.nanmean(grid)) if np.isfinite(np.nanmean(grid)) else 0.0
    filled[np.isnan(filled)] = mean_val
    return filled


def _detrend_plane(grid_x: np.ndarray, grid_y: np.ndarray, heights: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    A = np.stack([grid_x.ravel(), grid_y.ravel(), np.ones(grid_x.size)], axis=1)
    b = heights.ravel()
    coeffs, *_ = np.linalg.lstsq(A, b, rcond=None)
    plane = (coeffs[0] * grid_x) + (coeffs[1] * grid_y) + coeffs[2]
    residual = heights - plane
    return residual, plane


def _spectral_surface(base_grid: np.ndarray, grid_x: np.ndarray, grid_y: np.ndarray, cutoff: float) -> np.ndarray:
    """
    使用频域滤波方法从基础网格创建平滑表面。
    
    该方法通过二维傅里叶变换将表面转换到频域，然后应用低通滤波器
    去除高频噪声，保留主要的波浪模式。这种方法特别适合于处理
    包含噪声的波浪数据，能够提取出主要的波浪特征。
    
    参数:
        base_grid: 基础网格高度值
        grid_x, grid_y: 网格坐标
        cutoff: 频率截止值(0-0.5)，控制保留的频率范围
        
    返回:
        滤波后的表面高度值数组，形状与base_grid相同
    """
    # 确保截止值在有效范围内
    cutoff = float(np.clip(cutoff, 0.01, 0.49))
    # 填充NaN值，使用平均值填充
    filled = _fill_nans_with_mean(base_grid)
    # 移除平面趋势，保留波动部分
    residual, plane = _detrend_plane(grid_x, grid_y, filled)
    # 应用二维傅里叶变换
    fft = np.fft.fft2(residual)
    # 计算频率坐标
    kx = np.fft.fftfreq(residual.shape[0])
    ky = np.fft.fftfreq(residual.shape[1])
    # 创建低通滤波器掩码
    mask = np.outer(np.abs(kx) <= cutoff, np.abs(ky) <= cutoff)
    # 应用滤波器并逆变换回空间域
    filtered = np.real(np.fft.ifft2(fft * mask))
    # 添加回平面趋势
    return filtered + plane


def _sample_surface(grid_x: np.ndarray, grid_y: np.ndarray, surface: np.ndarray, x: np.ndarray, y: np.ndarray) -> np.ndarray:
    xmin = grid_x[0, 0]
    xmax = grid_x[-1, 0]
    ymin = grid_y[0, 0]
    ymax = grid_y[0, -1]
    dx = (xmax - xmin) / max(1, grid_x.shape[0] - 1)
    dy = (ymax - ymin) / max(1, grid_y.shape[1] - 1)
    ix = (x - xmin) / dx
    iy = (y - ymin) / dy
    ix0 = np.floor(ix).astype(int)
    iy0 = np.floor(iy).astype(int)
    ix1 = ix0 + 1
    iy1 = iy0 + 1
    ix0 = np.clip(ix0, 0, grid_x.shape[0] - 1)
    iy0 = np.clip(iy0, 0, grid_x.shape[1] - 1)
    ix1 = np.clip(ix1, 0, grid_x.shape[0] - 1)
    iy1 = np.clip(iy1, 0, grid_x.shape[1] - 1)
    sx = ix - ix0
    sy = iy - iy0
    z00 = surface[ix0, iy0]
    z10 = surface[ix1, iy0]
    z01 = surface[ix0, iy1]
    z11 = surface[ix1, iy1]
    z0 = z00 * (1 - sx) + z10 * sx
    z1 = z01 * (1 - sx) + z11 * sx
    return z0 * (1 - sy) + z1 * sy


def _reconstruct_frame(
    method: str,
    x: np.ndarray,
    y: np.ndarray,
    z: np.ndarray,
    xmin: float,
    xmax: float,
    ymin: float,
    ymax: float,
    config: ReconConfig,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    grid_x, grid_y, base_grid = _grid_average_height(x, y, z, xmin, xmax, ymin, ymax, config.grid_resolution)
    if method == 'grid':
        kernel = _gaussian_kernel(config.gaussian_kernel, config.gaussian_sigma)
        height = _smooth_grid(base_grid, kernel)
    elif method == 'mls':
        height = _mls_surface(x, y, z, grid_x, grid_y, config.mls_radius, config.mls_regularization, config.mls_batch_size)
    elif method == 'fft':
        kernel = _gaussian_kernel(config.gaussian_kernel, config.gaussian_sigma)
        coarse = _smooth_grid(base_grid, kernel)
        height = _spectral_surface(coarse, grid_x, grid_y, config.fft_cutoff)
    elif method == 'poisson':
        kernel = _gaussian_kernel(config.gaussian_kernel, config.gaussian_sigma)
        try:
            height = _poisson_surface(x, y, z, grid_x, grid_y, xmin, xmax, ymin, ymax, config)
        except Exception as exc:
            print(f"[recon] Poisson reconstruction failed ({exc}); falling back to smoothed grid.")
            height = _smooth_grid(base_grid, kernel)
    elif method == 'neural':
        try:
            height = _neural_surface(x, y, z, grid_x, grid_y, xmin, xmax, ymin, ymax, config)
        except Exception as exc:
            print(f"[recon] Neural implicit fitting failed ({exc}); falling back to MLS surface.")
            height = _mls_surface(x, y, z, grid_x, grid_y, config.mls_radius, config.mls_regularization, config.mls_batch_size)
    else:
        raise ValueError(f"Unknown reconstruction method: {method}")
    return grid_x, grid_y, height


def _point_to_surface_rmse(grid_x: np.ndarray, grid_y: np.ndarray, surface: np.ndarray, x: np.ndarray, y: np.ndarray, z: np.ndarray) -> float:
    samples = _sample_surface(grid_x, grid_y, surface, x, y)
    mask = np.isfinite(samples)
    if not np.any(mask):
        return float('nan')
    diff = samples[mask] - z[mask]
    return float(np.sqrt(np.mean(diff ** 2)))


def reconstruct_frames(
    frames_unique: np.ndarray,
    start_idx: np.ndarray,
    end_idx: np.ndarray,
    x: np.ndarray,
    y: np.ndarray,
    z: np.ndarray,
    config: ReconConfig,
) -> Tuple[List[ReconResult], np.ndarray, np.ndarray]:
    xmin, xmax, ymin, ymax = _compute_domain(x, y, config.domain_percentile)
    recon_results: List[ReconResult] = []
    grid_x = grid_y = None
    for idx, frame_id in enumerate(frames_unique):
        if idx >= config.max_frames:
            break
        s, e = start_idx[idx], end_idx[idx]
        xf = x[s:e]
        yf = y[s:e]
        zf = z[s:e]
        grid_x, grid_y, surface = _reconstruct_frame(config.method, xf, yf, zf, xmin, xmax, ymin, ymax, config)
        rmse = _point_to_surface_rmse(grid_x, grid_y, surface, xf, yf, zf)
        recon_results.append(ReconResult(frame=int(frame_id), surface=surface, rmse=rmse))
        print(f"[recon] frame={frame_id} method={config.method} rmse={rmse:.4f}")
    if grid_x is None or grid_y is None:
        grid_x, grid_y = _build_grid(xmin, xmax, ymin, ymax, config.grid_resolution)
    return recon_results, grid_x, grid_y


def animate_frames(
    frames_unique: np.ndarray,
    start_idx: np.ndarray,
    end_idx: np.ndarray,
    x: np.ndarray,
    y: np.ndarray,
    z: np.ndarray,
    plot_3d: bool = True,
    interval_ms: int = 100,
    limits: Optional[Tuple[Tuple[float, float], Tuple[float, float], Tuple[float, float]]] = None,
    recon_results: Optional[List[ReconResult]] = None,
    recon_grid_x: Optional[np.ndarray] = None,
    recon_grid_y: Optional[np.ndarray] = None,
):
    """
    Create an interactive animation of the point cloud per frame.
    Left/Right arrow keys step through frames. Space toggles play/pause.
    A slider allows scrubbing.
    """
    if plot_3d and Axes3D is None:
        print("mpl_toolkits.mplot3d not available; falling back to 2D plot.")
        plot_3d = False

    fig = plt.figure(figsize=(8, 6))
    if plot_3d:
        ax = fig.add_subplot(111, projection="3d")
    else:
        ax = fig.add_subplot(111)

    # Reserve bottom space for slider
    plt.subplots_adjust(bottom=0.15)

    # Initial frame
    i = 0
    def get_data(idx: int):
        s, e = start_idx[idx], end_idx[idx]
        return x[s:e], y[s:e], z[s:e]

    xi, yi, zi = get_data(i)

    if plot_3d:
        scat = ax.scatter(xi, yi, zi, s=2, c=zi, cmap="viridis", vmin=np.nanmin(z), vmax=np.nanmax(z))
        ax.set_xlabel("X")
        ax.set_ylabel("Y")
        ax.set_zlabel("Z")
    else:
        scat = ax.scatter(xi, yi, s=2, c=zi, cmap="viridis")
        ax.set_xlabel("X")
        ax.set_ylabel("Y")

    title = ax.set_title(f"Frame: {int(frames_unique[i])}  (index {i+1}/{len(frames_unique)})")

    surface_lookup: Dict[int, np.ndarray] = {}
    surface_artist = None
    if plot_3d and recon_results and recon_grid_x is not None and recon_grid_y is not None:
        surface_lookup = {int(res.frame): res.surface for res in recon_results}
    elif recon_results:
        print('[info] Reconstruction overlay requires 3D plotting; surface overlay disabled.')

    def draw_surface(idx: int):
        nonlocal surface_artist
        if not surface_lookup:
            return
        frame_id = int(frames_unique[idx])
        surface = surface_lookup.get(frame_id)
        if surface is None:
            if surface_artist is not None:
                surface_artist.remove()
                surface_artist = None
            return
        if surface_artist is not None:
            surface_artist.remove()
        surface_artist = ax.plot_surface(
            recon_grid_x,
            recon_grid_y,
            surface,
            cmap='inferno',
            alpha=0.55,
            linewidth=0,
            antialiased=False,
        )

    if surface_lookup:
        draw_surface(i)

    # Set limits if provided, else auto from data ranges
    if limits is not None:
        (xmin, xmax), (ymin, ymax), (zmin, zmax) = limits
    else:
        xmin = np.nanpercentile(x, 1)
        xmax = np.nanpercentile(x, 99)
        ymin = np.nanpercentile(y, 1)
        ymax = np.nanpercentile(y, 99)
        zmin = np.nanpercentile(z, 1)
        zmax = np.nanpercentile(z, 99)

        # Figure/axes scaffolding ------------------------------------------------------
    ax.set_xlim((xmin, xmax))
    ax.set_ylim((ymin, ymax))
    if plot_3d:
        ax.set_zlim((zmin, zmax))

    # Slider
    ax_slider = plt.axes([0.15, 0.05, 0.7, 0.03])
    slider = Slider(ax_slider, 'Frame', 0, len(frames_unique) - 1, valinit=0, valstep=1)

        # Helper for slicing the sorted arrays for a frame index
    playing = {"state": True}

    def update_idx(idx: int):
        xi, yi, zi = get_data(idx)
        if plot_3d:
            # In 3D there is no set_offsets; redraw data via _offsets3d
            scat._offsets3d = (xi, yi, zi)
            scat.set_array(zi)
        else:
            offs = np.column_stack([xi, yi])
            scat.set_offsets(offs)
            scat.set_array(zi)
        title.set_text(f"Frame: {int(frames_unique[idx])}  (index {idx+1}/{len(frames_unique)})")
        draw_surface(idx)
        fig.canvas.draw_idle()

    def on_key(event):
        if event.key == ' ':
            playing["state"] = not playing["state"]
        elif event.key in ('left', 'right'):
            cur = int(slider.val)
            if event.key == 'left':
                cur = max(0, cur - 1)
            else:
                cur = min(len(frames_unique) - 1, cur + 1)
            slider.set_val(cur)

    fig.canvas.mpl_connect('key_press_event', on_key)

    def on_changed(val):
        update_idx(int(val))

    slider.on_changed(on_changed)

    def step(frame_num):
        if playing["state"]:
            cur = (int(slider.val) + 1) % len(frames_unique)
            slider.set_val(cur)
        return scat,

    anim = FuncAnimation(fig, step, interval=interval_ms, blit=False, cache_frame_data=False)

    # Try to bring window to front for TkAgg
    try:
        import matplotlib as _mpl_inner
        if _mpl_inner.get_backend().lower().startswith('tk'):
            mgr = plt.get_current_fig_manager()
            w = getattr(mgr, 'window', None)
            if w is not None:
                try:
                    w.attributes('-topmost', True)
                    w.after(500, lambda: w.attributes('-topmost', False))
                except Exception:
                    pass
    except Exception:
        pass
    return fig, anim


def _build_frame_index(frames_sorted: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Build frames_unique, start_idx, end_idx arrays for sorted frame vector."""
    unique_vals, start_idx = np.unique(frames_sorted, return_index=True)
    end_idx = np.r_[start_idx[1:], [len(frames_sorted)]]
    return unique_vals, start_idx, end_idx


def _find_densest_bbox(
    x: np.ndarray,
    y: np.ndarray,
    frames_sorted: Optional[np.ndarray] = None,
    frames_unique: Optional[np.ndarray] = None,
    scan_frames: Optional[int] = None,
    grid_size: float = 10.0,
    bin_size: float = 0.5,
) -> Tuple[float, float]:
    """Find bottom-left (x0,y0) of densest grid_size x grid_size box using 2D histogram + integral image.

    If frames_sorted and frames_unique are provided, only the first scan_frames frames are used to detect density.
    Otherwise, use all provided points in x,y.
    """
    mask = np.ones_like(x, dtype=bool)
    if frames_sorted is not None and frames_unique is not None and scan_frames is not None and scan_frames > 0:
        # Build a mask selecting only first scan_frames frames
        # frames_sorted corresponds to x,y sorted in same order
        first_frames = set(frames_unique[: min(scan_frames, len(frames_unique))].tolist())
        # We need the unsorted frames aligned with x,y used here; in our pipeline x,y are sorted with frames
        # Assume frames_sorted is aligned with x,y arguments
        mask = np.isin(frames_sorted, list(first_frames))

    xs = x[mask]
    ys = y[mask]
    if xs.size == 0:
        # Fallback to whole data
        xs = x
        ys = y
    if xs.size == 0:
        return 0.0, 0.0

    xmin, xmax = np.nanmin(xs), np.nanmax(xs)
    ymin, ymax = np.nanmin(ys), np.nanmax(ys)
    if not np.isfinite(xmin) or not np.isfinite(xmax) or not np.isfinite(ymin) or not np.isfinite(ymax):
        return 0.0, 0.0

    # Create bins
    nx = max(1, int(np.ceil((xmax - xmin) / bin_size)))
    ny = max(1, int(np.ceil((ymax - ymin) / bin_size)))
    xedges = np.linspace(xmin, xmin + nx * bin_size, nx + 1)
    yedges = np.linspace(ymin, ymin + ny * bin_size, ny + 1)

    H, _, _ = np.histogram2d(xs, ys, bins=[xedges, yedges])

    wx = max(1, int(round(grid_size / bin_size)))
    wy = max(1, int(round(grid_size / bin_size)))

    # Integral image for fast box sums
    S = H.cumsum(axis=0).cumsum(axis=1)
    best_sum = -1.0
    best_ix, best_iy = 0, 0
    for ix in range(nx - wx + 1):
        x2 = ix + wx - 1
        for iy in range(ny - wy + 1):
            y2 = iy + wy - 1
            total = S[x2, y2]
            if ix > 0:
                total -= S[ix - 1, y2]
            if iy > 0:
                total -= S[x2, iy - 1]
            if ix > 0 and iy > 0:
                total += S[ix - 1, iy - 1]
            if total > best_sum:
                best_sum = total
                best_ix, best_iy = ix, iy

    x0 = xedges[best_ix]
    y0 = yedges[best_iy]
    return float(x0), float(y0)


def save_animation(anim: FuncAnimation, out_path: Path) -> None:
    try:
        anim.save(out_path, writer='ffmpeg', dpi=150)
        print(f"Saved animation to: {out_path}")
    except Exception as e:
        print(f"Failed to save MP4 via ffmpeg: {e}")
        print("Tip: Install ffmpeg or save PNG frames instead.")


def save_plotly_html(
    frames_unique: np.ndarray,
    start_idx: np.ndarray,
    end_idx: np.ndarray,
    x: np.ndarray,
    y: np.ndarray,
    z: np.ndarray,
    out_html: Path,
    max_points_per_frame: int = 1000,
    limits: Optional[Tuple[Tuple[float, float], Tuple[float, float], Tuple[float, float]]] = None,
    auto_open: bool = False,
    recon_results: Optional[List[ReconResult]] = None,
    recon_grid_x: Optional[np.ndarray] = None,
    recon_grid_y: Optional[np.ndarray] = None,
):
    if go is None:
        raise RuntimeError("plotly is not installed. Install with: pip install plotly")

    # The Plotly export mirrors the Matplotlib animation but stores a much lighter
    # per-frame subset so browsers can keep up.
    # Build initial data from first frame
    def get_xyz(idx: int):
        s, e = start_idx[idx], end_idx[idx]
        xi, yi, zi = x[s:e], y[s:e], z[s:e]
        if len(xi) > max_points_per_frame:
            sel = np.linspace(0, len(xi) - 1, max_points_per_frame, dtype=int)
            xi, yi, zi = xi[sel], yi[sel], zi[sel]
        return xi, yi, zi

    xi, yi, zi = get_xyz(0)
    traces = [go.Scatter3d(x=xi, y=yi, z=zi, mode='markers', marker=dict(size=2, color=zi, colorscale='Viridis'), name='Points')]

    # Add initial surface if available
    surface_lookup = {}
    has_recon = (recon_results is not None and recon_grid_x is not None and recon_grid_y is not None)
    
    # Compute global z limits for surface color scaling to ensure consistency across frames
    surf_cmin, surf_cmax = None, None
    if has_recon and recon_results:
        all_surfaces = [r.surface for r in recon_results] # type: ignore
        if all_surfaces:
            # Use nanmin/nanmax to ignore NaNs in surfaces
            valid_vals = np.concatenate([s.ravel() for s in all_surfaces])
            if np.any(np.isfinite(valid_vals)):
                surf_cmin = float(np.nanmin(valid_vals))
                surf_cmax = float(np.nanmax(valid_vals))

    if has_recon:
        surface_lookup = {int(r.frame): r.surface for r in recon_results} # type: ignore
        
        # Always add a surface trace if reconstruction is enabled, even if frame 0 is missing
        # Use frame 0 data if available, else use NaNs or first available surface as placeholder
        initial_surface = surface_lookup.get(int(frames_unique[0]))
        if initial_surface is None:
            # Fallback: create a dummy surface with NaNs matching grid shape
            initial_surface = np.full_like(recon_grid_x, np.nan) # type: ignore
            
        traces.append(go.Surface(
            x=recon_grid_x, 
            y=recon_grid_y, 
            z=initial_surface, 
            colorscale='Inferno', 
            opacity=0.6, 
            showscale=False, 
            name='Surface',
            cmin=surf_cmin,
            cmax=surf_cmax
        ))

    fig = go.Figure(data=traces)

    # Create frames
    plotly_frames = []
    for i in range(len(frames_unique)):
        frame_id = int(frames_unique[i])
        xi, yi, zi = get_xyz(i)
        frame_data = [go.Scatter3d(x=xi, y=yi, z=zi, mode='markers', marker=dict(size=2, color=zi, colorscale='Viridis'))]
        
        if has_recon:
            surf = surface_lookup.get(frame_id)
            if surf is None:
                surf = np.full_like(recon_grid_x, np.nan) # type: ignore
            frame_data.append(go.Surface(
                x=recon_grid_x, 
                y=recon_grid_y, 
                z=surf, 
                colorscale='Inferno', 
                opacity=0.6, 
                showscale=False,
                cmin=surf_cmin,
                cmax=surf_cmax
            ))
            
        plotly_frames.append(
            go.Frame(
                data=frame_data,
                name=str(frame_id)
            )
        )

    fig.frames = plotly_frames

    # Slider and buttons
    steps = []
    for i, fval in enumerate(frames_unique):
        step = dict(
            method="animate",
            args=[[str(fval)], {"mode": "immediate", "frame": {"duration": 50, "redraw": True}, "transition": {"duration": 0}}],
            label=str(int(fval))
        )
        steps.append(step)

    sliders = [dict(
        active=0,
        currentvalue={"prefix": "Frame: "},
        pad={"t": 30},
        steps=steps
    )]

    layout_kwargs = dict(
        scene=dict(xaxis_title='X', yaxis_title='Y', zaxis_title='Z'),
        updatemenus=[
            dict(
                type="buttons",
                buttons=[
                    dict(label="Play", method="animate", args=[None, {"frame": {"duration": 50, "redraw": True}, "fromcurrent": True}]),
                    dict(label="Pause", method="animate", args=[[None], {"frame": {"duration": 0}, "mode": "immediate"}])
                ],
                direction="left",
                pad={"r": 10, "t": 70},
                showactive=False,
                x=0.1,
                xanchor="right",
                y=0,
                yanchor="top"
            )
        ],
        sliders=sliders,
        title="Point Cloud by Frame (Plotly 3D)"
    )
    if limits is not None:
        (xmin, xmax), (ymin, ymax), (zmin, zmax) = limits
        layout_kwargs["scene"].update(dict(
            xaxis=dict(range=[xmin, xmax]),
            yaxis=dict(range=[ymin, ymax]),
            zaxis=dict(range=[zmin, zmax]),
        ))

    fig.update_layout(**layout_kwargs)

    out_html.parent.mkdir(parents=True, exist_ok=True)
    fig.write_html(str(out_html), include_plotlyjs='cdn', auto_open=auto_open)
    print(f"Saved interactive HTML to: {out_html}")


def save_recon_npz(results: List[ReconResult], grid_x: np.ndarray, grid_y: np.ndarray, path: Path) -> None:
    if not results:
        print('[recon] No reconstruction results to save.')
        return
    frames = np.array([r.frame for r in results], dtype=int)
    heights = np.stack([r.surface for r in results], axis=0)
    rmses = np.array([r.rmse for r in results], dtype=float)
    path.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(path, frames=frames, grid_x=grid_x, grid_y=grid_y, heights=heights, rmse=rmses)
    print(f"[recon] Saved NPZ to {path}")


def export_recon_mesh_csv(results: List[ReconResult], grid_x: np.ndarray, grid_y: np.ndarray, directory: Path) -> None:
    directory.mkdir(parents=True, exist_ok=True)
    template = pd.DataFrame({'x': grid_x.ravel(), 'y': grid_y.ravel()})
    for res in results:
        df = template.copy()
        df['z'] = res.surface.ravel()
        out_path = directory / f"frame_{res.frame:05d}.csv"
        df.to_csv(out_path, index=False)
    print(f"[recon] Exported {len(results)} mesh CSV files to {directory}")


def save_recon_plotly(results: List[ReconResult], grid_x: np.ndarray, grid_y: np.ndarray, out_html: Path) -> None:
    if go is None:
        print('[recon] plotly not installed; skipping reconstruction HTML export.')
        return
    if not results:
        print('[recon] No reconstruction results to visualize.')
        return
    surfaces = []
    for res in results:
        surfaces.append(
            go.Frame(
                data=[go.Surface(x=grid_x, y=grid_y, z=res.surface, colorscale='Viridis')],
                name=str(res.frame),
            )
        )
    fig = go.Figure()
    fig.add_trace(go.Surface(x=grid_x, y=grid_y, z=results[0].surface, colorscale='Viridis', showscale=True))
    fig.frames = surfaces
    steps = []
    for res in results:
        steps.append(dict(method='animate', args=[[str(res.frame)]], label=str(res.frame)))
    fig.update_layout(
        title='Reconstructed Wave Surface',
        scene=dict(xaxis_title='X', yaxis_title='Y', zaxis_title='Z'),
        sliders=[dict(active=0, currentvalue={'prefix': 'Frame: '}, steps=steps)],
    )
    out_html.parent.mkdir(parents=True, exist_ok=True)
    fig.write_html(str(out_html), include_plotlyjs='cdn', auto_open=False)
    print(f"[recon] Saved Plotly surface animation to {out_html}")


def finalize_recon_outputs(
    results: Optional[List[ReconResult]],
    grid_x: Optional[np.ndarray],
    grid_y: Optional[np.ndarray],
    output_path: Optional[Path],
    mesh_dir: Optional[Path],
    plotly_html: Optional[Path],
) -> None:
    if not results or grid_x is None or grid_y is None:
        return
    if output_path is not None:
        save_recon_npz(results, grid_x, grid_y, output_path)
    if mesh_dir is not None:
        export_recon_mesh_csv(results, grid_x, grid_y, mesh_dir)
    if plotly_html is not None:
        save_recon_plotly(results, grid_x, grid_y, plotly_html)


def main():
    default_csv = DEFAULT_CSV_PATH if DEFAULT_CSV_PATH.exists() else None
    p = argparse.ArgumentParser(description="Plot LiDAR point cloud by frame from CSV.")
    csv_help = 'Path to CSV file'
    if default_csv:
        csv_help += f" (default: {default_csv})"
    else:
        csv_help += ' (required unless --demo is used)'
    p.add_argument('--csv', type=Path, required=False, default=default_csv, help=csv_help)
    p.add_argument('--has-header', action='store_true', default=True, help='Set if the CSV has a header row (default: True)')
    p.add_argument('--frame-col', type=int, default=3, help='1-based index of frame column (default: 3)')
    p.add_argument('--x-col', type=int, default=4, help='1-based index of x column (default: 4)')
    p.add_argument('--y-col', type=int, default=5, help='1-based index of y column (default: 5)')
    p.add_argument('--z-col', type=int, default=6, help='1-based index of z column (default: 6)')
    p.add_argument('--sep', type=str, default=',', help='CSV delimiter (default: ,)')
    p.add_argument('--limit-frames', type=int, default=1000, help='Limit number of frames (default: 120)')
    p.add_argument('--downsample-per-frame', type=int, default=10000, help='Max points per frame to plot (default: 10000)')
    p.add_argument('--no-3d', action='store_true', help='Use 2D scatter (x,y) with color mapped to z')
    p.add_argument('--no-show', action='store_true', help='Do not show the interactive Matplotlib window')
    p.add_argument('--interval-ms', type=int, default=100, help='Animation interval in ms (default: 100)')
    p.add_argument('--save-mp4', type=Path, default=None, help='Path to save MP4 animation (requires ffmpeg)')
    p.add_argument('--save-png', type=Path, default=None, help='Path to save a static snapshot of the first frame (e.g. out/frame0.png)')

    p.add_argument('--save-html', type=Path, default=Path('out/pointcloud_neural.html'), help='Path to save interactive Plotly HTML (browser)')

    p.add_argument('--html-downsample-per-frame', type=int, default=80000, help='Max points per frame in HTML (default: 80000)')
    p.add_argument('--fast-html', action='store_true', default=True, help='Fast HTML export by chunked reading without loading full CSV (default: True)')
    # Reconstruction options
    p.add_argument('--reconstruct', choices=['none', 'grid', 'mls', 'fft', 'poisson', 'neural'], default='neural', help='Reconstruct wave surface per frame with selected method (default: none)')

    p.add_argument('--recon-grid-resolution', type=int, default=128, help='Grid resolution used for reconstruction (default: 128)')
    p.add_argument('--recon-gaussian-kernel', type=int, default=5, help='Kernel size for baseline smoothing (odd integer, default: 5)')
    p.add_argument('--recon-gaussian-sigma', type=float, default=1.2, help='Gaussian sigma for baseline smoothing (default: 1.2)')
    p.add_argument('--recon-mls-radius', type=float, default=1.5, help='Influence radius for MLS/RBF interpolation (default: 1.5)')
    p.add_argument('--recon-mls-regularization', type=float, default=1e-3, help='Regularization term for MLS to avoid division by zero (default: 1e-3)')
    p.add_argument('--recon-mls-batch', type=int, default=2048, help='Number of grid nodes processed per MLS batch (default: 2048)')
    p.add_argument('--recon-fft-cutoff', type=float, default=0.35, help='Frequency cutoff (0-0.5) for spectral reconstruction (default: 0.35)')
    p.add_argument('--recon-max-frames', type=int, default=60, help='Maximum frames to reconstruct (default: 10)')
    p.add_argument('--recon-domain-percentile', type=float, default=1.0, help='Domain percentile padding for reconstruction grid (default: 1.0)')
    p.add_argument('--recon-output', type=Path, default=None, help='Optional NPZ file to store reconstructed surfaces')
    p.add_argument('--recon-mesh-dir', type=Path, default=None, help='Directory to export reconstructed meshes as CSV grids')

    p.add_argument('--recon-plotly-html', type=Path, default=Path('out/recon_surface_mls.html'), help='Path to save Plotly surface animation for reconstruction results')

    p.add_argument('--recon-poisson-depth', type=int, default=8, help='Octree depth passed to open3d Poisson solver (default: 8)')
    p.add_argument('--recon-poisson-scale', type=float, default=1.2, help='Poisson scale parameter (default: 1.2)')
    p.add_argument('--recon-poisson-density', type=float, default=0.05, help='Density quantile (0-0.5) for trimming low-confidence vertices (default: 0.05)')
    p.add_argument('--recon-poisson-normal-radius', type=float, default=1.0, help='Radius for normal estimation before Poisson (default: 1.0)')
    p.add_argument('--recon-poisson-normal-nn', type=int, default=32, help='Max NN for Poisson normal estimation (default: 32)')
    p.add_argument('--recon-poisson-ray-margin', type=float, default=1.0, help='Vertical padding when raycasting Poisson mesh (default: 1.0)')
    p.add_argument('--recon-neural-hidden', type=int, default=64, help='Hidden layer width for neural implicit fitting (default: 64)')
    p.add_argument('--recon-neural-layers', type=int, default=3, help='Number of hidden layers for neural implicit fitting (default: 3)')
    p.add_argument('--recon-neural-epochs', type=int, default=800, help='Training epochs for neural implicit fitting (default: 800)')
    p.add_argument('--recon-neural-batch', type=int, default=2048, help='Mini-batch size for neural implicit training (default: 2048)')
    p.add_argument('--recon-neural-lr', type=float, default=1e-3, help='Learning rate for neural implicit optimizer (default: 1e-3)')
    p.add_argument('--recon-neural-l2', type=float, default=1e-4, help='L2 regularization applied during neural implicit training (default: 1e-4)')
    p.add_argument('--recon-neural-train-points', type=int, default=6000, help='Maximum training samples drawn for neural implicit fitting (default: 6000)')
    # Dense grid options
    p.add_argument('--focus-dense-grid', action='store_true', default=True, help='Auto-select densest grid region and plot only that area (default: False)')
    p.add_argument('--grid-size-m', type=float, default=20.0, help='Dense grid side length in meters when focusing (default: 10.0)')
    p.add_argument('--grid-bin-m', type=float, default=0.5, help='Histogram bin size for density search (default: 0.5 m)')
    p.add_argument('--dense-scan-frames', type=int, default=60, help='How many initial frames to scan for density (default: 60)')
    p.add_argument('--demo', action='store_true', help='Run a small demo with synthetic data')
    p.add_argument('--backend', type=str, default=None, help='Matplotlib backend (e.g., TkAgg, Qt5Agg, WXAgg)')

    args = p.parse_args()

    print(f"[info] Matplotlib backend: {_selected_backend}")
    print(f"[info] Applying fixed Y-axis rotation: {FIXED_ROTATE_Y_DEG:.1f}° clockwise")

    recon_config: Optional[ReconConfig] = None
    if args.reconstruct != 'none':
        recon_config = ReconConfig(
            method=args.reconstruct,
            grid_resolution=args.recon_grid_resolution,
            gaussian_kernel=args.recon_gaussian_kernel,
            gaussian_sigma=args.recon_gaussian_sigma,
            mls_radius=args.recon_mls_radius,
            mls_regularization=args.recon_mls_regularization,
            mls_batch_size=max(64, args.recon_mls_batch),
            fft_cutoff=args.recon_fft_cutoff,
            max_frames=args.recon_max_frames,
            domain_percentile=args.recon_domain_percentile,
            output_path=args.recon_output,
            mesh_dir=args.recon_mesh_dir,
            plotly_html=args.recon_plotly_html,
            poisson_depth=args.recon_poisson_depth,
            poisson_scale=args.recon_poisson_scale,
            poisson_density_quantile=args.recon_poisson_density,
            poisson_normal_radius=args.recon_poisson_normal_radius,
            poisson_normal_nn=args.recon_poisson_normal_nn,
            poisson_ray_margin=args.recon_poisson_ray_margin,
            neural_hidden=args.recon_neural_hidden,
            neural_layers=args.recon_neural_layers,
            neural_epochs=args.recon_neural_epochs,
            neural_batch=args.recon_neural_batch,
            neural_lr=args.recon_neural_lr,
            neural_l2=args.recon_neural_l2,
            neural_train_points=args.recon_neural_train_points,
        )

    if args.demo:
        # Create synthetic wave-like data
        rng = np.random.default_rng(0)
        frames = []
        xs = []
        ys = []
        zs = []
        for f in range(50):
            n = 2000
            # Generate points in a 20x20m area
            x = rng.uniform(0, 20, n)
            y = rng.uniform(0, 20, n)
            
            # Wave parameters
            k = 0.5  # wavenumber
            w = 0.2  # angular frequency
            t = f    # time
            
            # Simple propagating wave: z = A * sin(kx - wt) + noise
            z_wave = 1.0 * np.sin(k * x - w * t) + 0.5 * np.cos(0.3 * y)
            z = z_wave + 0.05 * rng.standard_normal(n)
            
            frames.append(np.full(n, f))
            xs.append(x); ys.append(y); zs.append(z)
        frames = np.concatenate(frames)
        x = np.concatenate(xs)
        y = np.concatenate(ys)
        z = np.concatenate(zs)
        order = np.argsort(frames, kind='mergesort')
        frames_sorted = frames[order].astype(int)
        x_sorted = x[order]; y_sorted = y[order]; z_sorted = z[order]
        unique_vals, start_idx = np.unique(frames_sorted, return_index=True)
        end_idx = np.r_[start_idx[1:], [len(frames_sorted)]]
        x_sorted, z_sorted = _rotate_y_axis(x_sorted, z_sorted, FIXED_ROTATE_Y_DEG)
        recon_results: Optional[List[ReconResult]] = None
        recon_grid_x: Optional[np.ndarray] = None
        recon_grid_y: Optional[np.ndarray] = None
        if recon_config is not None:
            t0 = time.time()
            recon_results, recon_grid_x, recon_grid_y = reconstruct_frames(
                unique_vals, start_idx, end_idx, x_sorted, y_sorted, z_sorted, recon_config
            )
            dt = time.time() - t0
            if recon_results:
                avg_rmse = float(np.nanmean([r.rmse for r in recon_results]))
                print(f"[recon] Total time: {dt:.2f}s | Average RMSE: {avg_rmse:.4f}")

            finalize_recon_outputs(
                recon_results,
                recon_grid_x,
                recon_grid_y,
                args.recon_output,
                args.recon_mesh_dir,
                args.recon_plotly_html,
            )
        fig, anim = animate_frames(
            unique_vals,
            start_idx,
            end_idx,
            x_sorted,
            y_sorted,
            z_sorted,
            plot_3d=(not args.no_3d),
            interval_ms=args.interval_ms,
            recon_results=recon_results,
            recon_grid_x=recon_grid_x,
            recon_grid_y=recon_grid_y,
        )
        if args.save_png is not None:
            args.save_png.parent.mkdir(parents=True, exist_ok=True)
            fig.savefig(args.save_png, dpi=300)
            print(f"Saved static snapshot to: {args.save_png}")

        if args.save_mp4 is not None:
            save_animation(anim, args.save_mp4)
        else:
            plt.show()
        return

    if args.csv is None:
        p.error("--csv is required unless --demo is used")

    # If only saving HTML and fast mode is enabled, use chunked pipeline
    # Note: We no longer auto-assign a default HTML path; only save HTML when explicitly requested.

    html_saved_fast = False

    if args.save_html is not None and args.fast_html:
        if go is None:
            print('[error] plotly is not installed; cannot save HTML. Install with: pip install plotly')
            return

        # Chunked parse: collect limited frames and limited points per frame
        header = 0 if args.has_header else None
        usecols = [args.frame_col - 1, args.x_col - 1, args.y_col - 1, args.z_col - 1]
        target_frames = args.limit_frames if args.limit_frames and args.limit_frames > 0 else 60
        target_per_frame = args.html_downsample_per_frame

        frames_order: List[int] = []
        frames_set = set()
        buckets: Dict[int, List[np.ndarray]] = {}
        # If focusing dense grid, pre-sample to determine bbox
        bbox = None  # (x0,x1,y0,y1)
        # fixed: remove stray invalid check; use args.focus_dense_grid below
        if args.focus_dense_grid:
            # Use a small sampled read to estimate dense bbox
            try:
                sample_frames, s_start, s_end, sx, sy, sz = read_csv_frames(
                    csv_path=args.csv,
                    has_header=args.has_header,
                    frame_col=args.frame_col,
                    x_col=args.x_col,
                    y_col=args.y_col,
                    z_col=args.z_col,
                    sep=args.sep,
                    limit_frames=min(args.dense_scan_frames, target_frames),
                    downsample_per_frame=min(2000, target_per_frame),
                )
                sx, sz = _rotate_y_axis(sx, sz, FIXED_ROTATE_Y_DEG)
                # Build frames_sorted for alignment
                # Reconstruct frames_sorted aligned with sx, sy (they are already sorted in read_csv_frames)
                # frames_sorted are the sorted frames corresponding to sx, sy
                # Our read_csv_frames returns frames_unique, start_idx, end_idx, x_sorted, y_sorted, z_sorted
                # To get frames_sorted array, rebuild by repeating frame values per segment
                fs_list = []
                for i in range(len(sample_frames)):
                    s, e = s_start[i], s_end[i]
                    fs_list.append(np.full(e - s, sample_frames[i], dtype=int))
                frames_sorted_sample = np.concatenate(fs_list) if fs_list else np.array([], dtype=int)

                x0, y0 = _find_densest_bbox(
                    sx, sy,
                    frames_sorted=frames_sorted_sample,
                    frames_unique=sample_frames,
                    scan_frames=min(args.dense_scan_frames, len(sample_frames)),
                    grid_size=args.grid_size_m,
                    bin_size=args.grid_bin_m,
                )
                bbox = (x0, x0 + args.grid_size_m, y0, y0 + args.grid_size_m)
                print(f"[info] Dense grid bbox: x=[{bbox[0]:.2f},{bbox[1]:.2f}], y=[{bbox[2]:.2f},{bbox[3]:.2f}]")
            except Exception as e:
                print(f"[warn] Dense grid detection failed: {e}; proceeding without focus.")
                bbox = None

        try:
            for chunk in pd.read_csv(
                args.csv,
                header=header,
                usecols=usecols,
                dtype=str,
                sep=args.sep,
                engine='c',
                chunksize=200_000,
                low_memory=True,
            ):
                chunk.columns = ["frame", "x", "y", "z"]
                # Coerce to numeric
                for col in ("frame", "x", "y", "z"):
                    chunk[col] = pd.to_numeric(chunk[col].astype(str).str.strip(), errors='coerce')
                chunk = chunk.dropna(subset=["frame", "x", "y", "z"])  # type: ignore
                if chunk.empty:
                    continue
                chunk["frame"] = chunk["frame"].round().astype(int)
                if abs(FIXED_ROTATE_Y_DEG) > 1e-6:
                    xr = chunk["x"].to_numpy(dtype=float)
                    zr = chunk["z"].to_numpy(dtype=float)
                    xr, zr = _rotate_y_axis(xr, zr, FIXED_ROTATE_Y_DEG)
                    chunk.loc[:, "x"] = xr
                    chunk.loc[:, "z"] = zr

                # Determine frame order of appearance in this chunk
                for f in pd.unique(chunk["frame"].to_numpy()):
                    if len(frames_order) >= target_frames:
                        break
                    if int(f) not in frames_set:
                        frames_set.add(int(f))
                        frames_order.append(int(f))

                # Keep rows for selected frames only
                chunk = chunk[chunk["frame"].isin(frames_set)]
                # Apply dense bbox if any
                if bbox is not None:
                    x0, x1, y0, y1 = bbox
                    chunk = chunk[(chunk["x"] >= x0) & (chunk["x"] <= x1) & (chunk["y"] >= y0) & (chunk["y"] <= y1)]
                if chunk.empty:
                    continue

                # Append limited points per frame
                for f, g in chunk.groupby("frame", sort=True):
                    f = int(f)
                    if f not in frames_set:
                        continue
                    arrs = buckets.setdefault(f, [])
                    # Remaining slots for this frame
                    cur = 0
                    for a in arrs:
                        cur += a.shape[0]
                    rem = max(0, target_per_frame - cur)
                    if rem <= 0:
                        continue
                    take = min(rem, len(g))
                    if take <= 0:
                        continue
                    # Uniform sample from this group
                    gi = g.sample(n=take, random_state=0)
                    arrs.append(gi[["x", "y", "z"]].to_numpy(dtype=float))

                # Stop early if all selected frames have enough points
                if len(frames_order) >= target_frames and all(
                    (sum(a.shape[0] for a in buckets.get(f, [])) >= target_per_frame) for f in frames_order
                ):
                    break

        except Exception as e:
            print(f"[error] Failed to build HTML data: {e}")
            return

        if not frames_order:
            print('[error] No frames collected; check CSV columns and --sep/--has-header settings.')
            return

        # Build arrays in frame order
        xs: List[np.ndarray] = []
        ys: List[np.ndarray] = []
        zs: List[np.ndarray] = []
        start_idx = []
        end_idx = []
        offset = 0
        for f in frames_order:
            pts = buckets.get(f, [])
            if pts:
                m = np.vstack(pts)
            else:
                m = np.empty((0, 3), dtype=float)
            xs.append(m[:, 0] if m.size else np.array([], dtype=float))
            ys.append(m[:, 1] if m.size else np.array([], dtype=float))
            zs.append(m[:, 2] if m.size else np.array([], dtype=float))
            start_idx.append(offset)
            offset += m.shape[0]
            end_idx.append(offset)

        x = np.concatenate(xs) if xs else np.array([], dtype=float)
        y = np.concatenate(ys) if ys else np.array([], dtype=float)
        z = np.concatenate(zs) if zs else np.array([], dtype=float)
        frames_unique = np.array(frames_order, dtype=int)
        start_idx = np.array(start_idx, dtype=int)
        end_idx = np.array(end_idx, dtype=int)

        # Compute fixed z limits from collected arrays for consistent axes
        # First, build concatenated arrays to pass to save_plotly_html
        # We will reconstruct contiguous arrays x,y,z from buckets in frames_order
        xs: List[np.ndarray] = []
        ys: List[np.ndarray] = []
        zs: List[np.ndarray] = []
        start_idx = []
        end_idx = []
        offset = 0
        for f in frames_order:
            pts = buckets.get(f, [])
            if pts:
                m = np.vstack(pts)
            else:
                m = np.empty((0, 3), dtype=float)
            xs.append(m[:, 0] if m.size else np.array([], dtype=float))
            ys.append(m[:, 1] if m.size else np.array([], dtype=float))
            zs.append(m[:, 2] if m.size else np.array([], dtype=float))
            start_idx.append(offset)
            offset += m.shape[0]
            end_idx.append(offset)

        x_all = np.concatenate(xs) if xs else np.array([], dtype=float)
        y_all = np.concatenate(ys) if ys else np.array([], dtype=float)
        z_all = np.concatenate(zs) if zs else np.array([], dtype=float)
        frames_unique_arr = np.array(frames_order, dtype=int)
        start_idx_arr = np.array(start_idx, dtype=int)
        end_idx_arr = np.array(end_idx, dtype=int)

        # Determine limits: if bbox given, fix x/y to bbox; z to percentiles of collected points
        limits = None
        if x_all.size > 0:
            if bbox is not None:
                x0, x1, y0, y1 = bbox
                zmin = float(np.nanpercentile(z_all, 1)) if z_all.size else 0.0
                zmax = float(np.nanpercentile(z_all, 99)) if z_all.size else 1.0
                limits = ((x0, x1), (y0, y1), (zmin, zmax))
            else:
                xmin = float(np.nanpercentile(x_all, 1))
                xmax = float(np.nanpercentile(x_all, 99))
                ymin = float(np.nanpercentile(y_all, 1))
                ymax = float(np.nanpercentile(y_all, 99))
                zmin = float(np.nanpercentile(z_all, 1))
                zmax = float(np.nanpercentile(z_all, 99))
                limits = ((xmin, xmax), (ymin, ymax), (zmin, zmax))

        save_plotly_html(
            frames_unique_arr, start_idx_arr, end_idx_arr, x_all, y_all, z_all,
            out_html=args.save_html,
            max_points_per_frame=args.html_downsample_per_frame,
            limits=limits,
            auto_open=True,
            # Fast HTML mode currently does not support reconstruction overlay
            # because reconstruction happens after full load.
            recon_results=None,
            recon_grid_x=None,
            recon_grid_y=None,
        )
        html_saved_fast = True

    frames_unique, start_idx, end_idx, x, y, z = read_csv_frames(
        csv_path=args.csv,
        has_header=args.has_header,
        frame_col=args.frame_col,
        x_col=args.x_col,
        y_col=args.y_col,
        z_col=args.z_col,
        sep=args.sep,
        limit_frames=args.limit_frames,
        downsample_per_frame=args.downsample_per_frame,
    )

    # Align sensor view by rotating around Y so the playback matches the preferred orientation.
    print(f"[debug] Before rotation: x_mean={x.mean():.4f}, z_mean={z.mean():.4f}, deg={FIXED_ROTATE_Y_DEG}")
    x, z = _rotate_y_axis(x, z, FIXED_ROTATE_Y_DEG)
    print(f"[debug] After rotation:  x_mean={x.mean():.4f}, z_mean={z.mean():.4f}")

    # If focus dense grid: find bbox from the loaded subset, then filter points and rebuild indices
    limits = None
    if args.focus_dense_grid and x.size > 0:
        # Recreate frames_sorted aligned
        fs_list = []
        for i in range(len(frames_unique)):
            s, e = start_idx[i], end_idx[i]
            fs_list.append(np.full(e - s, frames_unique[i], dtype=int))
        frames_sorted_full = np.concatenate(fs_list) if fs_list else np.array([], dtype=int)
        x0, y0 = _find_densest_bbox(
            x, y,
            frames_sorted=frames_sorted_full,
            frames_unique=frames_unique,
            scan_frames=min(args.dense_scan_frames, len(frames_unique)),
            grid_size=args.grid_size_m,
            bin_size=args.grid_bin_m,
        )
        x1, y1 = x0 + args.grid_size_m, y0 + args.grid_size_m
        m = (x >= x0) & (x <= x1) & (y >= y0) & (y <= y1)
        # Apply mask while preserving frame order
        x = x[m]; y = y[m]; z = z[m]
        frames_sorted_full = frames_sorted_full[m]
        # Rebuild indices
        order2 = np.argsort(frames_sorted_full, kind="mergesort")
        frames_sorted_full = frames_sorted_full[order2]
        x = x[order2]; y = y[order2]; z = z[order2]
        frames_unique, start_idx, end_idx = _build_frame_index(frames_sorted_full)
        # Fixed limits to the bbox and z-percentiles
        zmin = float(np.nanpercentile(z, 1)) if z.size else 0.0
        zmax = float(np.nanpercentile(z, 99)) if z.size else 1.0
        limits = ((x0, x1), (y0, y1), (zmin, zmax))
    elif x.size > 0:
        # If not focusing on dense grid, calculate global limits from all data
        # to ensure fixed axes in HTML/Animation
        xmin = float(np.nanpercentile(x, 1))
        xmax = float(np.nanpercentile(x, 99))
        ymin = float(np.nanpercentile(y, 1))
        ymax = float(np.nanpercentile(y, 99))
        zmin = float(np.nanpercentile(z, 1))
        zmax = float(np.nanpercentile(z, 99))
        limits = ((xmin, xmax), (ymin, ymax), (zmin, zmax))

    recon_results: Optional[List[ReconResult]] = None
    recon_grid_x: Optional[np.ndarray] = None
    recon_grid_y: Optional[np.ndarray] = None
    if recon_config is not None:
        t0 = time.time()
        recon_results, recon_grid_x, recon_grid_y = reconstruct_frames(
            frames_unique, start_idx, end_idx, x, y, z, recon_config
        )
        dt = time.time() - t0
        if recon_results:
            avg_rmse = float(np.nanmean([r.rmse for r in recon_results]))
            print(f"[recon] Total time: {dt:.2f}s | Average RMSE: {avg_rmse:.4f}")

        finalize_recon_outputs(
            recon_results,
            recon_grid_x,
            recon_grid_y,
            args.recon_output,
            args.recon_mesh_dir,
            args.recon_plotly_html,
        )

    fig, anim = animate_frames(
        frames_unique,
        start_idx,
        end_idx,
        x,
        y,
        z,
        plot_3d=(not args.no_3d),
        interval_ms=args.interval_ms,
        limits=limits,
        recon_results=recon_results,
        recon_grid_x=recon_grid_x,
        recon_grid_y=recon_grid_y,
    )

    html_already_saved = html_saved_fast
    # If we have reconstruction results, we must regenerate the HTML to include the surface overlay,
    # even if we already saved a "fast" version (which lacks the surface).
    if args.save_html is not None:
        if (not html_already_saved) or (recon_results is not None):
            save_plotly_html(
                frames_unique, start_idx, end_idx, x, y, z,
                out_html=args.save_html,
                max_points_per_frame=args.html_downsample_per_frame,
                recon_results=recon_results,
                recon_grid_x=recon_grid_x,
                recon_grid_y=recon_grid_y,
                limits=limits,
            )
            html_already_saved = True
    # if html_already_saved:
    #     return

    if args.save_png is not None:
        args.save_png.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(args.save_png, dpi=300)
        print(f"Saved static snapshot to: {args.save_png}")

    if args.save_mp4 is not None:
        save_animation(anim, args.save_mp4)
    elif not args.no_show:
        try:
            plt.show()
        except Exception as e:
            print(f"[warn] Failed to open interactive window (backend={_selected_backend}): {e}")
            print("[hint] Try specifying a different backend, e.g.: --backend TkAgg or --backend Qt5Agg")


if __name__ == '__main__':
    main()
