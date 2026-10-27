"""Realtime visualization and cubic surface fitting for LiDAR wave point clouds."""

import argparse
from pathlib import Path
from typing import Optional, Tuple, List

import numpy as np

# Optional GPU (CuPy) support so the solver can accelerate when CUDA is available.
try:
    import cupy as cp  # type: ignore
    _HAS_CUPY = True
except Exception:
    cp = None  # type: ignore
    _HAS_CUPY = False

import pandas as pd

o3d = None  # late import in main to avoid import errors during static checks

import subprocess
import shutil

# One-time warning flag for GPU->CPU fallback
_GPU_FALLBACK_WARNED = False


def _run_cmd(cmd: list) -> Tuple[int, str, str]:
    """Run a subprocess command and capture exit status/stdout/stderr."""
    try:
        p = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, shell=False)
        return p.returncode, p.stdout.strip(), p.stderr.strip()
    except Exception as e:
        return -1, "", str(e)


def detect_cuda_env() -> dict:
    """Collect CUDA environment information to inform GPU usage decisions."""
    info = {
        'cupy_available': _HAS_CUPY,
        'cupy_version': None,
        'cuda_runtime': None,
        'nvrtc_ok': None,
        'nvrtc_error': None,
        'nvidia_smi_found': False,
        'nvidia_smi_cuda': None,
        'driver_version': None,
        'compute_caps': None,
        'recommended_cupy': None,
    }
    try:
        if _HAS_CUPY:
            info['cupy_version'] = cp.__version__
            try:
                rv = cp.cuda.runtime.runtimeGetVersion()
                # e.g., 12040 -> 12.4
                major = rv // 1000
                minor = (rv % 1000) // 10
                info['cuda_runtime'] = f"{major}.{minor}"
            except Exception:
                pass
            # Probe NVRTC availability (required for JIT kernels on Windows)
            try:
                from cupy_backends.cuda.libs import nvrtc  # type: ignore
                _ = nvrtc.getVersion()
                info['nvrtc_ok'] = True
            except Exception as e:
                info['nvrtc_ok'] = False
                info['nvrtc_error'] = str(e)
    except Exception:
        pass

    # Try nvidia-smi
    smi = shutil.which('nvidia-smi')
    if smi:
        info['nvidia_smi_found'] = True
        code, out, err = _run_cmd([smi])
        if code == 0 and out:
            # Parse a line like: | NVIDIA-SMI 555.xx Driver Version: 555.xx CUDA Version: 12.4 |
            for line in out.splitlines():
                if 'CUDA Version' in line:
                    try:
                        # Extract the number after 'CUDA Version:'
                        cuda_str = line.split('CUDA Version:')[-1].split('|')[0].strip()
                        info['nvidia_smi_cuda'] = cuda_str
                    except Exception:
                        pass
                if 'Driver Version' in line:
                    try:
                        drv = line.split('Driver Version:')[-1].split('CUDA')[0].strip(' |')
                        info['driver_version'] = drv
                    except Exception:
                        pass
        # Compute capability (optional)
        code2, out2, _ = _run_cmd([smi, '--query-gpu=compute_cap', '--format=csv,noheader'])
        if code2 == 0 and out2:
            info['compute_caps'] = [s.strip() for s in out2.splitlines() if s.strip()]

    # Recommend CuPy wheel
    cuda_hint = info['cuda_runtime'] or info['nvidia_smi_cuda']
    if cuda_hint:
        try:
            major = int(float(cuda_hint))
            if major >= 12:
                info['recommended_cupy'] = 'cupy-cuda12x'
            elif major == 11:
                # Use latest 11.x build (e.g., 11.8 -> cupy-cuda118)
                if '11.8' in cuda_hint:
                    info['recommended_cupy'] = 'cupy-cuda118'
                elif '11.2' in cuda_hint:
                    info['recommended_cupy'] = 'cupy-cuda112'
                else:
                    info['recommended_cupy'] = 'cupy-cuda11x'
            else:
                info['recommended_cupy'] = None
        except Exception:
            pass
    return info


def read_csv_frames(
    csv_path: Path,
    has_header: bool = True,
    frame_col: int = 3,
    x_col: int = 4,
    y_col: int = 5,
    z_col: int = 6,
    sep: str = ",",
    limit_frames: Optional[int] = None,
    max_points_per_frame: Optional[int] = None,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Load point cloud columns and emit frame-wise indexing helpers for fast slicing."""
    if not csv_path.exists():
        raise FileNotFoundError(f"CSV not found: {csv_path}")

    header = 0 if has_header else None
    usecols = [frame_col - 1, x_col - 1, y_col - 1, z_col - 1]
    df = pd.read_csv(csv_path, header=header, usecols=usecols, dtype=str, sep=sep, engine="c", low_memory=True)
    df.columns = ["frame", "x", "y", "z"]
    for col in ("frame", "x", "y", "z"):
        df[col] = pd.to_numeric(df[col].astype(str).str.strip(), errors="coerce")
    df = df.dropna(subset=["frame", "x", "y", "z"]).reset_index(drop=True)
    df["frame"] = df["frame"].round().astype(int)

    # Optional: cap frames
    if limit_frames is not None and limit_frames > 0:
        frames_unique = np.sort(df["frame"].unique())
        keep = set(frames_unique[:limit_frames])
        df = df[df["frame"].isin(keep)]

    # Optional: downsample per-frame for display
    if max_points_per_frame is not None and max_points_per_frame > 0:
        df = (
            df.groupby("frame", sort=True)
            .apply(lambda g: g.sample(n=min(len(g), max_points_per_frame), random_state=0))
            .reset_index(drop=True)
        )

    frames = df["frame"].to_numpy()
    x = df["x"].to_numpy()
    y = df["y"].to_numpy()
    z = df["z"].to_numpy()

    # Sort once so frame slices are contiguous, making per-frame slicing O(1).
    order = np.argsort(frames, kind="mergesort")
    frames_sorted = frames[order]
    x_sorted = x[order]
    y_sorted = y[order]
    z_sorted = z[order]
    unique_vals, start_idx = np.unique(frames_sorted, return_index=True)
    end_idx = np.r_[start_idx[1:], [len(frames_sorted)]]
    return unique_vals, start_idx, end_idx, x_sorted, y_sorted, z_sorted


def densest_bbox(x: np.ndarray, y: np.ndarray, grid_size: float = 10.0, bin_size: float = 0.5) -> Tuple[float, float, float, float]:
    """Find the densest axis-aligned box by sliding a grid and using an integral image."""
    if x.size == 0:
        return 0.0, 0.0, 0.0, 0.0
    xmin, xmax = float(np.nanmin(x)), float(np.nanmax(x))
    ymin, ymax = float(np.nanmin(y)), float(np.nanmax(y))
    if not np.isfinite(xmin) or not np.isfinite(xmax) or not np.isfinite(ymin) or not np.isfinite(ymax):
        return 0.0, 0.0, 0.0, 0.0
    nx = max(1, int(np.ceil((xmax - xmin) / bin_size)))
    ny = max(1, int(np.ceil((ymax - ymin) / bin_size)))
    xedges = np.linspace(xmin, xmin + nx * bin_size, nx + 1)
    yedges = np.linspace(ymin, ymin + ny * bin_size, ny + 1)
    # 2D histogram counts points per bin; later summed via integral image for fast window sums.
    H, _, _ = np.histogram2d(x, y, bins=[xedges, yedges])
    wx = max(1, int(round(grid_size / bin_size)))
    wy = max(1, int(round(grid_size / bin_size)))
    S = H.cumsum(axis=0).cumsum(axis=1)
    best_sum = -1.0
    best_ix, best_iy = 0, 0
    # Slide a wx * wy window across the histogram and track the highest occupancy using the integral image.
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
    return float(x0), float(x0 + grid_size), float(y0), float(y0 + grid_size)


def _design_matrix_xy(x, y, degree: int = 3, xp=np):
    """Construct a polynomial design matrix up to the requested degree (2 or 3)."""
    cols = [xp.ones_like(x), x, y]
    if degree >= 2:
        cols.extend([x * x, x * y, y * y])
    if degree >= 3:
        cols.extend([x * x * x, (x * x) * y, x * (y * y), y * y * y])
    return xp.column_stack(cols)


def fit_surface(
    x: np.ndarray,
    y: np.ndarray,
    z: np.ndarray,
    ridge: float = 0.0,
    use_gpu: bool = False,
    degree: int = 3,
) -> np.ndarray:
    """Solve for polynomial coefficients (quadratic or cubic); prefers GPU when available."""
    global _GPU_FALLBACK_WARNED
    degree = 3 if degree >= 3 else 2
    if use_gpu and _HAS_CUPY:
        try:
            xp = cp
            xg = xp.asarray(x)
            yg = xp.asarray(y)
            zg = xp.asarray(z)
            X = _design_matrix_xy(xg, yg, degree=degree, xp=xp)
            if ridge and ridge > 0:
                XT = X.T
                A = XT @ X
                A += xp.eye(A.shape[0], dtype=A.dtype) * float(ridge)
                b = XT @ zg
                theta = xp.linalg.solve(A, b)
            else:
                theta, *_ = xp.linalg.lstsq(X, zg, rcond=None)
            return cp.asnumpy(theta)
        except Exception as e:
            if not _GPU_FALLBACK_WARNED:
                print(f"[warn] GPU fit failed ({e}); falling back to CPU.")
                _GPU_FALLBACK_WARNED = True

    # CPU path
    X = _design_matrix_xy(x, y, degree=degree, xp=np)
    if ridge and ridge > 0:
        XT = X.T
        A = XT @ X
        A += np.eye(A.shape[0]) * float(ridge)
        b = XT @ z
        theta = np.linalg.solve(A, b)
    else:
        theta, *_ = np.linalg.lstsq(X, z, rcond=None)
    return theta


def eval_surface(theta: np.ndarray, X: np.ndarray, Y: np.ndarray, degree: int = 3) -> np.ndarray:
    """Evaluate a fitted quadratic or cubic surface over the meshgrid."""
    degree = 3 if degree >= 3 else 2
    a0, a1, a2 = theta[0:3]
    Z = a0 + a1 * X + a2 * Y
    idx = 3
    if degree >= 2 and len(theta) >= idx + 3:
        a3, a4, a5 = theta[idx:idx + 3]
        Z += a3 * X * X + a4 * X * Y + a5 * Y * Y
        idx += 3
    if degree >= 3 and len(theta) >= idx + 4:
        a6, a7, a8, a9 = theta[idx:idx + 4]
        Z += a6 * X * X * X + a7 * (X * X) * Y + a8 * X * (Y * Y) + a9 * Y * Y * Y
    return Z


def grid_to_mesh(GX: np.ndarray, GY: np.ndarray, GZ: np.ndarray):
    """Triangulate a structured grid so it can be rendered as an Open3D mesh."""
    h, w = GZ.shape
    # Build vertices
    verts = np.column_stack([GX.reshape(-1), GY.reshape(-1), GZ.reshape(-1)])
    # Build faces: two triangles per cell
    faces = []
    for i in range(h - 1):
        for j in range(w - 1):
            v0 = i * w + j
            v1 = v0 + 1
            v2 = v0 + w
            v3 = v2 + 1
            faces.append([v0, v2, v1])
            faces.append([v1, v2, v3])
    mesh = o3d.geometry.TriangleMesh(
        vertices=o3d.utility.Vector3dVector(verts),
        triangles=o3d.utility.Vector3iVector(np.asarray(faces, dtype=np.int32)),
    )
    mesh.compute_vertex_normals()
    return mesh


def compute_wave_direction(gx: np.ndarray, gy: np.ndarray, gz: np.ndarray) -> Optional[Tuple[float, float, float]]:
    """Estimate dominant wave direction via directional spectrum and return (deg, wavelength, energy)."""
    if gz.size == 0 or gx.size < 2 or gy.size < 2:
        return None
    # Remove the mean surface height so the FFT focuses on oscillatory energy.
    dz = gz - np.nanmean(gz)
    if not np.isfinite(dz).all() or np.allclose(dz, 0.0, atol=1e-6):
        return None

    # Grid spacing drives the wavenumber axes used by the FFT.
    dx = float(abs(gx[1] - gx[0]))
    dy = float(abs(gy[1] - gy[0]))
    if dx <= 0.0 or dy <= 0.0:
        return None

    # 2-D FFT -> directional spectrum, shift so zero frequency lives in the center.
    spec = np.fft.fftshift(np.fft.fft2(dz))
    power = np.abs(spec) ** 2

    # Build wavenumber grids aligned with the shifted spectrum.
    kx = np.fft.fftshift(np.fft.fftfreq(gz.shape[1], d=dx))
    ky = np.fft.fftshift(np.fft.fftfreq(gz.shape[0], d=dy))
    KX, KY = np.meshgrid(kx, ky)
    K_mag = np.hypot(KX, KY)

    # Suppress the zero-frequency bin to avoid reporting no-wave.
    power[K_mag == 0.0] = 0.0
    peak_idx = np.unravel_index(int(np.argmax(power)), power.shape)
    peak_energy = float(power[peak_idx])
    if peak_energy <= 0.0:
        return None

    kx_dom = float(KX[peak_idx])
    ky_dom = float(KY[peak_idx])
    k_mag = float(K_mag[peak_idx])
    if k_mag <= 0.0:
        return None

    # Wave propagation direction inferred from wavenumber vector.
    angle_rad = np.arctan2(ky_dom, kx_dom)
    angle_deg = (np.degrees(angle_rad) + 360.0) % 360.0
    wavelength = (2.0 * np.pi) / k_mag
    return angle_deg, wavelength, peak_energy


def _guess_default_csv(root: Path) -> Optional[Path]:
    """Best-effort search for a CSV file to use when the CLI argument is omitted."""
    search_dirs = [root, root / "data", root / "datasets", root / "inputs"]
    patterns = ("*.csv", "**/*.csv")
    for directory in search_dirs:
        if not directory.exists():
            continue
        for pattern in patterns:
            matches = sorted(directory.glob(pattern))
            for candidate in matches:
                if candidate.is_file():
                    return candidate.resolve()
    return None


def main():
    """
    主函数，处理点云数据的读取、处理、拟合和可视化
    """
    global o3d
    try:
        import open3d as o3d  # type: ignore
    except Exception:
        raise SystemExit("[error] Open3D not installed. Install with: pip install open3d")
    # Reduce Open3D log noise (e.g., "Can't find filter element")
    try:
        o3d.utility.set_verbosity_level(o3d.utility.VerbosityLevel.Error)
    except Exception:
        pass
    # CLI handles data access, sampling, fitting options, and visualization cadence.
    p = argparse.ArgumentParser(description="Realtime cubic fit and rendering with Open3D (GPU-optional)")
    # 添加命令行参数
    p.add_argument('--csv', type=Path, default=None, help='Path to CSV file (default: auto-detect first *.csv)')
    p.add_argument('--has-header', action='store_true', default=True)
    p.add_argument('--frame-col', type=int, default=3)
    p.add_argument('--x-col', type=int, default=4)
    p.add_argument('--y-col', type=int, default=5)
    p.add_argument('--z-col', type=int, default=6)
    p.add_argument('--sep', type=str, default=',')
    p.add_argument('--limit-frames', type=int, default=100000)
    p.add_argument('--display-downsample', type=int, default=0, help='Points per frame to render (display); 0 disables downsampling')
    p.add_argument('--fit-sample', type=int, default=0, help='Max points used for cubic fitting per frame; 0 uses all available points')
    p.add_argument('--region', type=str, choices=['dense','all'], default='dense', help="'dense' uses the most crowded 2D window for fitting")
    p.add_argument('--grid-size-m', type=float, default=5, help='Side length of dense-region window (meters)')
    p.add_argument('--grid-res', type=int, default=1000, help='Surface grid resolution per axis')
    p.add_argument('--ridge', type=float, default=0.0)
    p.add_argument('--fit-degree', type=int, choices=[2, 3], default=3, help='Polynomial surface degree: 2=quadratic, 3=cubic')
    p.add_argument('--use-gpu', action='store_true', default=False, help='Force CUDA via CuPy if available (default: auto)')
    p.add_argument('--cpu-only', action='store_true', default=False, help='Disable GPU acceleration even if CuPy is present')
    p.add_argument('--target-fps', type=float, default=10.0)
    p.add_argument('--rotate-y-deg', type=float, default=20.0, help='Rotate all points clockwise around Y (degrees)')

    args = p.parse_args()

    # Clamp degree to supported range (quadratic or cubic).
    args.fit_degree = 3 if args.fit_degree >= 3 else 2

    # Detect CUDA/CuPy environment and print hints
    env = detect_cuda_env()
    print(f"[env] CuPy available: {env['cupy_available']}, CuPy version: {env['cupy_version']}")
    print(f"[env] CUDA runtime (via CuPy): {env['cuda_runtime']}, nvidia-smi CUDA: {env['nvidia_smi_cuda']}, driver: {env['driver_version']}")
    if not env['cupy_available']:
        if env['recommended_cupy']:
            print(f"[hint] Install GPU acceleration: pip install {env['recommended_cupy']}")
        else:
            print("[hint] Could not determine CUDA version. Ensure NVIDIA driver installed; optional: install CuPy matching your CUDA.")
    if args.cpu_only:
        args.use_gpu = False
    else:
        if args.use_gpu:
            args.use_gpu = True
        else:
            args.use_gpu = bool(env['cupy_available'])

    if args.use_gpu and env.get('nvrtc_ok') is False:
        print("[env] NVRTC missing or not found. GPU JIT will fail. We'll automatically fall back to CPU.")
        print("[env] Windows fix: Install NVIDIA CUDA Toolkit matching your CuPy runtime and add %CUDA_PATH%\\bin to PATH so nvrtc64_*.dll is discoverable.")
        args.use_gpu = False

    backend_label = "GPU" if args.use_gpu else "CPU"
    print(f"[info] Fitting backend: {backend_label}, surface degree={args.fit_degree}")

    # Auto-detect CSV input so users can launch the script with zero arguments.
    workspace_root = Path(__file__).resolve().parents[1]
    if args.csv is None:
        auto_csv = _guess_default_csv(workspace_root)
        if auto_csv is None:
            raise SystemExit("[error] Could not locate any CSV file automatically. Please specify --csv PATH.")
        print(f"[info] Using detected CSV: {auto_csv}")
        args.csv = auto_csv
    else:
        if not args.csv.is_absolute():
            args.csv = (Path.cwd() / args.csv).resolve()

    frames_unique, start_idx, end_idx, x, y, z = read_csv_frames(
        csv_path=args.csv,
        has_header=args.has_header,
        frame_col=args.frame_col,
        x_col=args.x_col,
        y_col=args.y_col,
        z_col=args.z_col,
        sep=args.sep,
        limit_frames=args.limit_frames,
        max_points_per_frame=None,  # keep full set for flexible sampling below
    )

    # Apply a global Y rotation so the viewer roughly matches the acquisition pose.
    rotate_rad = float(np.deg2rad(args.rotate_y_deg))
    rotate_cos = float(np.cos(rotate_rad))
    rotate_sin = float(np.sin(rotate_rad))
    apply_rotation = abs(args.rotate_y_deg) > 1e-6

    if apply_rotation:
        x_rot_all = x * rotate_cos + z * rotate_sin
        z_rot_all = -x * rotate_sin + z * rotate_cos
    else:
        x_rot_all = x.copy()
        z_rot_all = z.copy()

    y_all = y.copy()
    global_xmin = float(np.nanmin(x_rot_all)) if x_rot_all.size else -1.0
    global_xmax = float(np.nanmax(x_rot_all)) if x_rot_all.size else 1.0
    global_ymin = float(np.nanmin(y_all)) if y_all.size else -1.0
    global_ymax = float(np.nanmax(y_all)) if y_all.size else 1.0
    global_zmin = float(np.nanmin(z_rot_all)) if z_rot_all.size else -1.0
    global_zmax = float(np.nanmax(z_rot_all)) if z_rot_all.size else 1.0

    if global_xmin == global_xmax:
        global_xmin -= 0.5
        global_xmax += 0.5
    if global_ymin == global_ymax:
        global_ymin -= 0.5
        global_ymax += 0.5
    if global_zmin == global_zmax:
        global_zmin -= 0.5
        global_zmax += 0.5

    dense_bbox = None
    dense_mask_all = None
    dense_points_count = 0
    if args.region == 'dense' and x_rot_all.size:
        x0, x1, y0, y1 = densest_bbox(x_rot_all, y_all, grid_size=args.grid_size_m, bin_size=0.5)
        mask = (x_rot_all >= x0) & (x_rot_all <= x1) & (y_all >= y0) & (y_all <= y1)
        dense_points_count = int(np.count_nonzero(mask))
        if dense_points_count > 0:
            dense_bbox = (x0, x1, y0, y1)
            dense_mask_all = mask
            global_xmin, global_xmax = x0, x1
            global_ymin, global_ymax = y0, y1
            print(f"[info] Dense 5m window: x=[{x0:.2f},{x1:.2f}], y=[{y0:.2f},{y1:.2f}], points={dense_points_count}")
        else:
            print("[warn] Dense-region selection found no points; falling back to full domain.")

    color_range = (global_zmin, global_zmax)
    if dense_mask_all is not None:
        z_dense = z_rot_all[dense_mask_all]
        if z_dense.size:
            color_range = (float(np.nanmin(z_dense)), float(np.nanmax(z_dense)))

    print(f"[info] frames={len(frames_unique)}, total points={x.size}")
    if args.use_gpu and not _HAS_CUPY:
        print("[warn] --use-gpu specified but CuPy not available; falling back to CPU")

    def _fit_view(viewer, geoms) -> None:
        """Attempt to frame the current geometries in the given viewer."""
        try:
            ctr = viewer.get_view_control()
        except Exception:
            return
        # Prefer the built-in fit when available; it handles extreme aspect ratios.
        for geom in geoms:
            try:
                if hasattr(ctr, 'fit_to_geometry'):
                    ctr.fit_to_geometry(geom, True)
                    return
            except Exception:
                continue
        try:
            # Manual fallback: accumulate an AABB and configure the camera explicitly.
            bbox = None
            for geom in geoms:
                if not hasattr(geom, 'get_axis_aligned_bounding_box'):
                    continue
                bb = geom.get_axis_aligned_bounding_box()
                if bbox is None:
                    bbox = bb
                else:
                    bbox = bbox + bb
            if bbox is None:
                return
            center = bbox.get_center()
            extent = bbox.get_extent()
            diag = max(float(np.linalg.norm(extent)), 1e-6)
            front = np.array([0.3, -0.4, -0.85], dtype=float)
            front /= max(np.linalg.norm(front), 1e-6)
            up = np.array([0.0, 1.0, 0.0], dtype=float)
            ctr.set_lookat(center.tolist())
            ctr.set_front(front.tolist())
            ctr.set_up(up.tolist())
            ctr.set_zoom(2.0 / diag)
        except Exception:
            pass

    # Prepare geometries
    pcd = o3d.geometry.PointCloud()
    mesh = o3d.geometry.TriangleMesh()
    mesh.paint_uniform_color([0.1, 0.6, 0.9])

    # Visualizer setup (separate windows for raw points and fitted surface)
    vis_points = o3d.visualization.VisualizerWithKeyCallback()
    vis_points.create_window(
        window_name='Wave Point Cloud', width=960, height=720, left=50, top=50
    )

    vis_mesh = o3d.visualization.VisualizerWithKeyCallback()
    vis_mesh.create_window(
        window_name='Cubic Fit Surface', width=960, height=720, left=1080, top=50
    )

    viewers = [
        (vis_points, [pcd]),
        (vis_mesh, [mesh]),
    ]

    def _viewer_geoms(viewer_obj):
        for viewer, geoms in viewers:
            if viewer is viewer_obj:
                return geoms
        return []

    state = {
        'idx': 0,
        'playing': True,
    }

    def set_frame(i: int, skip_update: bool = False):
        """Populate geometry for frame index i and refresh the viewers if requested."""
        # Clamp incoming frame indices to the available range and slice the backing arrays.
        i = max(0, min(int(i), len(frames_unique) - 1))
        s, e = int(start_idx[i]), int(end_idx[i])
        xi = x[s:e]
        yi = y[s:e]
        zi = z[s:e]

        if apply_rotation and xi.size:
            xr = xi * rotate_cos + zi * rotate_sin
            zr = -xi * rotate_sin + zi * rotate_cos
            xi, zi = xr, zr

        # Region crop if dense
        if args.region == 'dense' and dense_bbox is not None and xi.size > 0:
            x0, x1, y0, y1 = dense_bbox
            m = (xi >= x0) & (xi <= x1) & (yi >= y0) & (yi <= y1)
            xi, yi, zi = xi[m], yi[m], zi[m]

        frame_point_count = int(zi.size)

        # Display downsample (keep raw cloud responsive by sampling evenly)
        if args.display_downsample and xi.size > args.display_downsample:
            sel = np.linspace(0, xi.size - 1, args.display_downsample, dtype=int)
            xd, yd, zd = xi[sel], yi[sel], zi[sel]
        else:
            xd, yd, zd = xi, yi, zi

        # Fit sample (optionally limit points fed into the regression)
        xf, yf, zf = xi, yi, zi
        if args.fit_sample and xi.size > args.fit_sample:
            sel = np.linspace(0, xi.size - 1, args.fit_sample, dtype=int)
            xf, yf, zf = xi[sel], yi[sel], zi[sel]

        fit_point_count = int(zf.size)
        # Build the status line with raw point counts so the console reflects workload.
        log_line = f"[frame {frames_unique[i]}] points={frame_point_count} fit_sample={fit_point_count}"

        # Centering for stability
        xm, ym = float(np.mean(xf)), float(np.mean(yf))
        xc, yc = xf - xm, yf - ym
        theta = fit_surface(xc, yc, zf, ridge=args.ridge, use_gpu=args.use_gpu, degree=args.fit_degree)

        # Build grid over display bounds
        if xd.size > 0:
            gx = np.linspace(global_xmin, global_xmax, max(10, int(args.grid_res)))
            gy = np.linspace(global_ymin, global_ymax, max(10, int(args.grid_res)))
        else:
            gx = np.linspace(global_xmin, global_xmax, max(10, int(args.grid_res)))
            gy = np.linspace(global_ymin, global_ymax, max(10, int(args.grid_res)))
        GX, GY = np.meshgrid(gx, gy)
        GZ = eval_surface(theta, GX - xm, GY - ym, degree=args.fit_degree)

        wave_dir = compute_wave_direction(gx, gy, GZ)
        if wave_dir is not None:
            ang_deg, wavelength, energy = wave_dir
            log_line += f" wave_dir={ang_deg:.1f}deg lambda~{wavelength:.2f}m energy={energy:.2e}"
        print(log_line)

        # Update point cloud
        pts = np.column_stack([xd, yd, zd])
        pcd.points = o3d.utility.Vector3dVector(pts)
        if zd.size > 0:
            # Normalize colors by z
            zmin, zmax = color_range
            colors = (np.clip((zd - zmin) / (zmax - zmin), 0, 1))
            colors = np.column_stack([colors, 1 - colors, 0.2 + 0.8 * colors])
            pcd.colors = o3d.utility.Vector3dVector(colors)

        # Update mesh (recreate fast)
        new_mesh = grid_to_mesh(GX, GY, GZ)
        zmin, zmax = color_range
        z_denom = max(1e-6, float(zmax - zmin))
        z_norm = np.clip((GZ.reshape(-1) - zmin) / z_denom, 0.0, 1.0)
        mesh_colors = np.column_stack([z_norm, 1.0 - z_norm, 0.2 + 0.8 * z_norm])
        mesh.vertices = new_mesh.vertices
        mesh.triangles = new_mesh.triangles
        mesh.vertex_normals = new_mesh.vertex_normals
        mesh.vertex_colors = o3d.utility.Vector3dVector(mesh_colors)

        if not skip_update:
            for viewer, geoms in viewers:
                for geom in geoms:
                    try:
                        viewer.update_geometry(geom)
                    except Exception:
                        pass
            for viewer, _ in viewers:
                try:
                    viewer.poll_events()
                    viewer.update_renderer()
                except Exception:
                    pass
    # Keyboard callbacks keep raw and fitted windows in sync while navigating frames.
    def cb_space(vis):
        state['playing'] = not state['playing']
        return True

    def cb_left(vis):
        state['idx'] = max(0, state['idx'] - 1)
        set_frame(state['idx'])
        return True

    def cb_right(vis):
        state['idx'] = min(len(frames_unique) - 1, state['idx'] + 1)
        set_frame(state['idx'])
        return True

    def cb_refit(vis):
        geoms = _viewer_geoms(vis)
        if geoms:
            _fit_view(vis, geoms)
        return True

    for viewer in (vis_points, vis_mesh):
        viewer.register_key_callback(ord(' '), cb_space)
        viewer.register_key_callback(262, cb_right)  # GLFW_KEY_RIGHT
        viewer.register_key_callback(263, cb_left)   # GLFW_KEY_LEFT
        viewer.register_key_callback(ord('f'), cb_refit)
        viewer.register_key_callback(ord('F'), cb_refit)

    import time
    # Convert desired FPS into a frame step interval (seconds per frame).
    dt = 1.0 / max(1e-6, float(args.target_fps))
    last = time.time()

    # Initialize first frame data BEFORE adding geometry to avoid empty-geometry warnings
    set_frame(state['idx'], skip_update=True)
    vis_points.add_geometry(pcd)
    vis_mesh.add_geometry(mesh)
    for viewer, geoms in viewers:
        for geom in geoms:
            try:
                viewer.update_geometry(geom)
            except Exception:
                pass
        try:
            viewer.poll_events()
            viewer.update_renderer()
        except Exception:
            pass
        _fit_view(viewer, geoms)

    while True:
        now = time.time()
        if state['playing'] and (now - last) >= dt:
            state['idx'] = (state['idx'] + 1) % len(frames_unique)
            set_frame(state['idx'])
            last = now
        else:
            # keep UI responsive
            for viewer, geoms in viewers:
                try:
                    viewer.poll_events()
                    viewer.update_renderer()
                except Exception:
                    pass
            time.sleep(0.001)


if __name__ == '__main__':
    main()
