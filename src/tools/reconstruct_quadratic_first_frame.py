import argparse
from pathlib import Path
from typing import Optional, Tuple, List

import os
import sys

import numpy as np
import pandas as pd
import matplotlib as mpl
import importlib

# Ensure using the specified Python interpreter if available
_TARGET_PY = Path(r"D:/python 3.9.4/python.exe")
try:
    if _TARGET_PY.exists():
        cur_py = Path(sys.executable).resolve()
        # If not already running under target interpreter, re-exec with it
        if cur_py != _TARGET_PY.resolve():
            os.execv(str(_TARGET_PY), [str(_TARGET_PY), str(Path(__file__).resolve()), *sys.argv[1:]])
except Exception:
    # If anything goes wrong, continue with current interpreter
    pass

# Allow forcing backend via CLI (pre-parse) or env, else try common interactive ones
def _can_use_tk() -> bool:
    try:
        importlib.import_module('tkinter')
        return True
    except Exception:
        return False


def _can_use_qt() -> bool:
    try:
        importlib.import_module('PyQt5')
        return True
    except Exception:
        pass
    try:
        importlib.import_module('PySide6')
        return True
    except Exception:
        pass
    try:
        importlib.import_module('PySide2')
        return True
    except Exception:
        pass
    try:
        importlib.import_module('PyQt6')
        return True
    except Exception:
        pass
    return False


def _can_use_wx() -> bool:
    try:
        importlib.import_module('wx')
        return True
    except Exception:
        return False


from typing import Optional as _Optional


def _detect_backend(requested: _Optional[str]) -> str:
    # Normalize
    req = (requested or '').strip()
    if req and req.lower() != 'auto':
        return req
    # Prefer Tk -> Qt -> WX -> Agg
    if _can_use_tk():
        return 'TkAgg'
    if _can_use_qt():
        return 'QtAgg'
    if _can_use_wx():
        return 'WXAgg'
    return 'Agg'


# Pre-parse CLI to honor --backend before importing pyplot
_cli_backend = None
try:
    argv = sys.argv[1:]
    if "--backend" in argv:
        i = argv.index("--backend")
        if i + 1 < len(argv):
            _cli_backend = argv[i + 1]
except Exception:
    _cli_backend = None

try:
    mpl.use(_detect_backend(_cli_backend))
except Exception:
    # As last resort, stick to Agg to avoid crashes
    try:
        mpl.use('Agg')
    except Exception:
        pass
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.tri import Triangulation  # noqa: E402
from mpl_toolkits.mplot3d import Axes3D  # noqa: F401,E402


def _maximize_or_fullscreen(fig: plt.Figure, maximize: bool = True, fullscreen: bool = False) -> None:
    """Best-effort maximize or fullscreen a figure window across common backends."""
    try:
        mgr = fig.canvas.manager if hasattr(fig, 'canvas') else plt.get_current_fig_manager()
        if fullscreen:
            # Try generic fullscreen toggle
            if hasattr(mgr, 'full_screen_toggle'):
                try:
                    mgr.full_screen_toggle()
                except Exception:
                    pass
            # Backend-specific fallbacks
            try:
                if hasattr(mgr, 'window'):
                    win = mgr.window
                    # TkAgg
                    if hasattr(win, 'attributes'):
                        try:
                            win.attributes('-fullscreen', True)
                        except Exception:
                            pass
                    # QtAgg
                    if hasattr(win, 'showFullScreen'):
                        try:
                            win.showFullScreen()
                        except Exception:
                            pass
            except Exception:
                pass
        if maximize:
            try:
                if hasattr(mgr, 'window') and hasattr(mgr.window, 'state'):
                    mgr.window.state('zoomed')  # TkAgg on Windows
                elif hasattr(mgr, 'window') and hasattr(mgr.window, 'showMaximized'):
                    mgr.window.showMaximized()  # QtAgg
            except Exception:
                pass
    except Exception:
        pass


def _save_figure(fig: plt.Figure, out_path: Path, dpi: int = 200, size_px: Optional[str] = None) -> None:
    """Save figure with optional pixel size override (WxH). Restores original size afterward."""
    prev_size = fig.get_size_inches()
    try:
        if size_px:
            try:
                part = size_px.lower().replace('×', 'x').strip()
                if 'x' in part:
                    w_str, h_str = part.split('x', 1)
                    w_px = int(float(w_str))
                    h_px = int(float(h_str))
                    if dpi <= 0:
                        dpi = 200
                    fig.set_size_inches(max(1e-3, w_px / dpi), max(1e-3, h_px / dpi))
            except Exception:
                pass
        fig.savefig(out_path, dpi=max(1, int(dpi)))
    finally:
        try:
            fig.set_size_inches(prev_size)
        except Exception:
            pass


def read_first_frame(
    csv_path: Path,
    has_header: bool = True,
    frame_col: int = 3,
    x_col: int = 4,
    y_col: int = 5,
    z_col: int = 6,
    sep: str = ",",
    chunksize: int = 200_000,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """
    Find the first frame value encountered in the CSV (by file order), then
    collect all rows of that frame. Columns are 1-based indices.
    Returns arrays: x, y, z for that frame.
    """
    if not csv_path.exists():
        raise FileNotFoundError(f"CSV not found: {csv_path}")

    header = 0 if has_header else None
    usecols = [frame_col - 1, x_col - 1, y_col - 1, z_col - 1]

    first_frame: Optional[int] = None

    # Pass 1: find first frame value
    for chunk in pd.read_csv(
        csv_path,
        header=header,
        usecols=usecols,
        dtype=str,
        sep=sep,
        engine="c",
        chunksize=chunksize,
        low_memory=True,
    ):
        chunk.columns = ["frame", "x", "y", "z"]
        # Coerce to numeric
        for col in ("frame", "x", "y", "z"):
            chunk[col] = pd.to_numeric(chunk[col].astype(str).str.strip(), errors="coerce")
        # Drop rows with NaNs
        chunk = chunk.dropna(subset=["frame", "x", "y", "z"])  # type: ignore
        if chunk.empty:
            continue
        # First non-NaN frame, round to int
        first_frame = int(round(float(chunk.iloc[0]["frame"])))
        break

    if first_frame is None:
        raise RuntimeError("Could not determine the first frame from CSV.")

    # Pass 2: collect all rows for that frame
    xs: List[np.ndarray] = []
    ys: List[np.ndarray] = []
    zs: List[np.ndarray] = []
    for chunk in pd.read_csv(
        csv_path,
        header=header,
        usecols=usecols,
        dtype=str,
        sep=sep,
        engine="c",
        chunksize=chunksize,
        low_memory=True,
    ):
        chunk.columns = ["frame", "x", "y", "z"]
        for col in ("frame", "x", "y", "z"):
            chunk[col] = pd.to_numeric(chunk[col].astype(str).str.strip(), errors="coerce")
        chunk = chunk.dropna(subset=["frame", "x", "y", "z"])  # type: ignore
        if chunk.empty:
            continue
        chunk["frame"] = chunk["frame"].round().astype(int)
        g = chunk[chunk["frame"] == first_frame]
        if g.empty:
            continue
        xs.append(g["x"].to_numpy(dtype=float))
        ys.append(g["y"].to_numpy(dtype=float))
        zs.append(g["z"].to_numpy(dtype=float))

    if not xs:
        raise RuntimeError(f"No points found for first frame = {first_frame}.")

    x = np.concatenate(xs)
    y = np.concatenate(ys)
    z = np.concatenate(zs)
    return x, y, z


def read_frame(
    csv_path: Path,
    has_header: bool = True,
    frame_col: int = 3,
    x_col: int = 4,
    y_col: int = 5,
    z_col: int = 6,
    sep: str = ",",
    chunksize: int = 200_000,
    frame_value: _Optional[int] = None,
    frame_rank: int = 1,
) -> Tuple[int, np.ndarray, np.ndarray, np.ndarray]:
    """
    Read points for a specific frame.
    - If frame_value is provided, use it (rounded to int).
    - Else, find the N-th unique frame value encountered by file order (frame_rank, default 1=first).
    Returns (target_frame, x, y, z).
    """
    if not csv_path.exists():
        raise FileNotFoundError(f"CSV not found: {csv_path}")

    header = 0 if has_header else None
    usecols = [frame_col - 1, x_col - 1, y_col - 1, z_col - 1]

    target_frame: _Optional[int] = None

    if frame_value is not None:
        target_frame = int(round(float(frame_value)))
    else:
        if frame_rank < 1:
            raise ValueError("frame_rank must be >= 1")
        seen = set()
        order: List[int] = []
        found = False
        for chunk in pd.read_csv(
            csv_path,
            header=header,
            usecols=usecols,
            dtype=str,
            sep=sep,
            engine="c",
            chunksize=chunksize,
            low_memory=True,
        ):
            chunk.columns = ["frame", "x", "y", "z"]
            # Only need frame here for detection; but coerce all to be consistent
            for col in ("frame", "x", "y", "z"):
                chunk[col] = pd.to_numeric(chunk[col].astype(str).str.strip(), errors="coerce")
            chunk = chunk.dropna(subset=["frame"])  # type: ignore
            if chunk.empty:
                continue
            frames = chunk["frame"].round().astype(int).to_numpy()
            for f in frames:
                if f not in seen:
                    seen.add(int(f))
                    order.append(int(f))
                    if len(order) >= frame_rank:
                        target_frame = order[frame_rank - 1]
                        found = True
                        break
            if found:
                break
        if target_frame is None:
            raise RuntimeError(f"Could not find frame_rank={frame_rank} in CSV (only found {len(order)} unique frames).")

    # Collect all rows for the target frame
    xs: List[np.ndarray] = []
    ys: List[np.ndarray] = []
    zs: List[np.ndarray] = []
    for chunk in pd.read_csv(
        csv_path,
        header=header,
        usecols=usecols,
        dtype=str,
        sep=sep,
        engine="c",
        chunksize=chunksize,
        low_memory=True,
    ):
        chunk.columns = ["frame", "x", "y", "z"]
        for col in ("frame", "x", "y", "z"):
            chunk[col] = pd.to_numeric(chunk[col].astype(str).str.strip(), errors="coerce")
        chunk = chunk.dropna(subset=["frame", "x", "y", "z"])  # type: ignore
        if chunk.empty:
            continue
        chunk["frame"] = chunk["frame"].round().astype(int)
        g = chunk[chunk["frame"] == int(target_frame)]
        if g.empty:
            continue
        xs.append(g["x"].to_numpy(dtype=float))
        ys.append(g["y"].to_numpy(dtype=float))
        zs.append(g["z"].to_numpy(dtype=float))

    if not xs:
        raise RuntimeError(f"No points found for frame = {target_frame}.")

    x = np.concatenate(xs)
    y = np.concatenate(ys)
    z = np.concatenate(zs)
    return int(target_frame), x, y, z


def densest_bbox(
    x: np.ndarray,
    y: np.ndarray,
    grid_size: float = 3.0,
    bin_size: float = 0.5,
) -> Tuple[float, float, float, float]:
    """
    Find the bottom-left (x0,y0) of the densest grid_size x grid_size box using a 2D histogram
    and integral image trick. Returns (x0, x1, y0, y1).
    """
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
    H, _, _ = np.histogram2d(x, y, bins=[xedges, yedges])

    wx = max(1, int(round(grid_size / bin_size)))
    wy = max(1, int(round(grid_size / bin_size)))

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
    return float(x0), float(x0 + grid_size), float(y0), float(y0 + grid_size)


def fit_quadratic_surface(x: np.ndarray, y: np.ndarray, z: np.ndarray) -> np.ndarray:
    """
    Fit quadratic surface z = a + b x + c y + d x^2 + e y^2 + f x y via least squares.
    Returns theta = [a, b, c, d, e, f].
    """
    if x.size < 6:
        raise RuntimeError("Not enough points to fit a quadratic surface (need >=6)")
    X = np.column_stack([
        np.ones_like(x),
        x,
        y,
        x * x,
        y * y,
        x * y,
    ])
    theta, *_ = np.linalg.lstsq(X, z, rcond=None)
    return theta  # a,b,c,d,e,f


def evaluate_quadratic(theta: np.ndarray, x: np.ndarray, y: np.ndarray) -> np.ndarray:
    a, b, c, d, e, f = theta
    return a + b * x + c * y + d * x * x + e * y * y + f * x * y


def _poly_terms_xy(x: np.ndarray, y: np.ndarray, degree: int) -> np.ndarray:
    """
    Build design matrix with monomials x^i y^j for all i,j >=0, i+j<=degree, in a
    consistent order: (0,0), (1,0), (0,1), (2,0), (1,1), (0,2), ...
    Returns shape (N, M) where M = (degree+1)(degree+2)/2.
    """
    if degree < 0:
        raise ValueError("degree must be >=0")
    Xcols = []
    for d in range(0, degree + 1):
        for i in range(d, -1, -1):  # i from d..0, j = d-i -> ensures order similar to [d,0],[d-1,1],...,[0,d]
            j = d - i
            Xcols.append((x ** i) * (y ** j))
    return np.column_stack(Xcols)


def fit_poly_surface(
    x: np.ndarray, y: np.ndarray, z: np.ndarray, degree: int = 2, ridge: float = 0.0
) -> np.ndarray:
    """
    Fit polynomial surface of total degree 'degree' via least squares (optionally ridge).
    Returns theta with length M = (degree+1)(degree+2)/2.
    """
    if degree < 1:
        raise ValueError("degree must be >=1")
    X = _poly_terms_xy(x, y, degree)
    if ridge and ridge > 0:
        # (X^T X + λI)θ = X^T z
        XT = X.T
        A = XT @ X
        A += np.eye(A.shape[0]) * float(ridge)
        b = XT @ z
        theta = np.linalg.solve(A, b)
    else:
        theta, *_ = np.linalg.lstsq(X, z, rcond=None)
    return theta


def evaluate_poly(theta: np.ndarray, x: np.ndarray, y: np.ndarray, degree: int) -> np.ndarray:
    X = _poly_terms_xy(x, y, degree)
    return X @ theta


def fit_cubic_surface(x: np.ndarray, y: np.ndarray, z: np.ndarray) -> np.ndarray:
    """
    Fit cubic surface:
    z = a + b x + c y + d x^2 + e y^2 + f x y + g x^3 + h y^3 + i x^2 y + j x y^2
    Returns theta = [a,b,c,d,e,f,g,h,i,j].
    """
    if x.size < 10:
        raise RuntimeError("Not enough points to fit a cubic surface (need >=10)")
    X = np.column_stack([
        np.ones_like(x),      # a
        x,                    # b
        y,                    # c
        x * x,                # d
        y * y,                # e
        x * y,                # f
        x * x * x,            # g
        y * y * y,            # h
        (x * x) * y,          # i
        x * (y * y),          # j
    ])
    theta, *_ = np.linalg.lstsq(X, z, rcond=None)
    return theta


def evaluate_cubic(theta: np.ndarray, x: np.ndarray, y: np.ndarray) -> np.ndarray:
    a, b, c, d, e, f, g, h, i, j = theta
    return (
        a + b * x + c * y + d * x * x + e * y * y + f * x * y +
        g * x * x * x + h * y * y * y + i * (x * x) * y + j * x * (y * y)
    )


def _rotate_y_axis(x: np.ndarray, z: np.ndarray, degrees: float) -> Tuple[np.ndarray, np.ndarray]:
    """Rotate the (x, z) coordinates about the Y-axis clockwise by the given angle."""
    angle_rad = float(np.deg2rad(degrees))
    cos_a = float(np.cos(angle_rad))
    sin_a = float(np.sin(angle_rad))
    x_new = x * cos_a + z * sin_a
    z_new = -x * sin_a + z * cos_a
    return x_new, z_new


def main():
    p = argparse.ArgumentParser(description="Reconstruct selected frame via quadratic/cubic fit over selected region (densest box or entire frame) and plot before/after.")
    p.add_argument('--csv', type=Path, required=False, default=None, help='Path to CSV file (if omitted, will try to auto-detect)')
    p.add_argument('--has-header', action='store_true', default=True, help='CSV has header (default: True)')
    p.add_argument('--frame-col', type=int, default=3, help='1-based frame column (default: 3)')
    # Default columns based on user's CSV: frame=3, x=4, y=5, z=6
    p.add_argument('--x-col', type=int, default=4, help='1-based x column (default: 4)')
    p.add_argument('--y-col', type=int, default=5, help='1-based y column (default: 5)')
    p.add_argument('--z-col', type=int, default=6, help='1-based z column (default: 6)')
    p.add_argument('--sep', type=str, default=',', help='CSV delimiter (default: ,)')
    p.add_argument('--grid-size-m', type=float, default=3.0, help='Dense region size (default: 8 m)')
    p.add_argument('--bin-m', type=float, default=0.5, help='Density histogram bin size (default: 0.5 m)')
    p.add_argument('--save', type=Path, default=None, help='Optional path to save the figure(s) (PNG); default saves next to CSV')
    p.add_argument('--no-show', action='store_true', default=False, help='Do not show window (default: False = show by default)')
    p.add_argument('--maximize', action='store_true', default=True, help='Maximize the interactive window when showing (default: True)')
    p.add_argument('--fullscreen', action='store_true', default=False, help='Open window(s) in fullscreen (best-effort). Use together with --maximize for maximum size')
    p.add_argument('--backend', type=str, default='auto', help='Matplotlib backend (auto/TkAgg/QtAgg/WXAgg/Agg etc.)')
    p.add_argument('--test-window', action='store_true', default=False, help='Open a quick test 3D window to verify backend works, then exit.')
    p.add_argument('--frame-value', type=int, default=None, help='Exact frame value (int after rounding) to reconstruct; overrides --frame-rank if provided')
    p.add_argument('--frame-rank', type=int, default=2, help='N-th unique frame encountered by file order (default: 1 = first)')
    p.add_argument('--region', type=str, choices=['dense','all'], default='dense', help='Region to fit: dense=densest grid-size box (default), all=entire frame bounds')
    p.add_argument('--poly-degree', type=int, default=3, help='Polynomial total degree for fitting (>=2). 2=quadratic, 3=cubic, 4=quartic...')
    p.add_argument('--ridge', type=float, default=0.0, help='L2 regularization (ridge) strength to stabilize high-degree fits (default: 0.0)')
    p.add_argument('--grid-res', type=int, default=120, help='Surface grid resolution per axis for rendering (default: 320)')
    p.add_argument('--combined', action='store_true', default=False, help='Plot in a single window (default: separate figures)')
    p.add_argument('--save-dpi', type=int, default=200, help='DPI for saved PNG(s) (default: 200)')
    p.add_argument('--save-size-px', type=str, default=None, help='Override saved PNG size as WxH in pixels, e.g., 1920x1080 (optional)')
    p.add_argument('--rotate-y-deg', type=float, default=20.0, help='Rotate all points clockwise around Y-axis by this angle (degrees); set 0 to disable')

    args = p.parse_args()

    # If only testing the window, skip CSV processing
    if args.test_window:
        backend = str(mpl.get_backend()).lower()
        print(f"[info] Matplotlib backend: {mpl.get_backend()}")
        # 仅当明确为非交互后端时才拦截（例如 'agg'）
        interactive_backends = {'tkagg', 'qtagg', 'wxagg'}
        if backend not in interactive_backends:
            print("[warn] 当前后端可能为非交互（或未在白名单内）。若未弹窗，请尝试：--backend TkAgg 或安装 PyQt5 后使用 --backend QtAgg。")
        fig = plt.figure(figsize=(8, 6))
        ax = fig.add_subplot(1, 1, 1, projection='3d')
        t = np.linspace(0, 4*np.pi, 500)
        ax.plot(np.cos(t), np.sin(t), t*0.1, lw=1.2)
        ax.set_title('Matplotlib 3D 窗口测试')
        if args.maximize or args.fullscreen:
            _maximize_or_fullscreen(fig, maximize=args.maximize, fullscreen=args.fullscreen)
        print("[info] 正在打开测试窗口…… 关闭窗口后程序退出。")
        plt.show()
        return

    # Auto-detect CSV if not provided
    if args.csv is None:
        # Search common locations: script root and its parent
        search_dirs = [
            Path(__file__).resolve().parents[1],  # workspace root
            Path(__file__).resolve().parents[0],  # tools directory parent
            Path.cwd(),
        ]
        candidates = []
        patterns = ["1_point_*.csv", "*.csv"]
        seen = set()
        for d in search_dirs:
            if not d.exists():
                continue
            for pat in patterns:
                for pth in d.glob(pat):
                    # Avoid duplicates
                    rp = pth.resolve()
                    if rp in seen:
                        continue
                    seen.add(rp)
                    try:
                        mtime = rp.stat().st_mtime
                    except Exception:
                        mtime = 0
                    candidates.append((mtime, rp))
        if candidates:
            # Pick the most recently modified
            candidates.sort(key=lambda x: x[0], reverse=True)
            args.csv = candidates[0][1]
            print(f"[info] Auto-selected CSV: {args.csv}")
        else:
            raise SystemExit("[error] No CSV provided and auto-detect found none. Pass --csv <path>.")

    target_frame, x, y, z = read_frame(
        csv_path=args.csv,
        has_header=args.has_header,
        frame_col=args.frame_col,
        x_col=args.x_col,
        y_col=args.y_col,
        z_col=args.z_col,
        sep=args.sep,
        frame_value=args.frame_value,
        frame_rank=args.frame_rank,
    )

    if abs(args.rotate_y_deg) > 1e-6:
        x, z = _rotate_y_axis(x, z, args.rotate_y_deg)
        print(f"[info] Rotated all points around Y by {args.rotate_y_deg:.2f}° clockwise")

    if x.size == 0:
        raise RuntimeError('No points found in the selected frame.')
    else:
        print(f"[info] Frame={target_frame} points: {x.size}")

    # Select region
    if args.region == 'dense':
        x0, x1, y0, y1 = densest_bbox(x, y, grid_size=args.grid_size_m, bin_size=args.bin_m)
        mask = (x >= x0) & (x <= x1) & (y >= y0) & (y <= y1)
        print(f"[info] Densest box: x=[{x0:.2f},{x1:.2f}], y=[{y0:.2f},{y1:.2f}]")
        region_label = f"densest {args.grid_size_m}m×{args.grid_size_m}m"
    else:
        x0, x1 = float(np.nanmin(x)), float(np.nanmax(x))
        y0, y1 = float(np.nanmin(y)), float(np.nanmax(y))
        mask = np.isfinite(x) & np.isfinite(y) & np.isfinite(z)
        print(f"[info] Using entire frame bounds: x=[{x0:.2f},{x1:.2f}], y=[{y0:.2f},{y1:.2f}]")
        region_label = "entire frame"

    x_sel = x[mask]
    y_sel = y[mask]
    z_sel = z[mask]

    if x_sel.size < 6:
        if args.region == 'dense':
            raise RuntimeError(f'Not enough points in the densest {args.grid_size_m}m×{args.grid_size_m}m region to fit.')
        else:
            raise RuntimeError('Not enough points in the entire frame region to fit.')

    # Center coordinates to improve conditioning
    x_mean = float(np.mean(x_sel))
    y_mean = float(np.mean(y_sel))
    x_c = x_sel - x_mean
    y_c = y_sel - y_mean

    # Baseline quadratic (degree=2)
    theta2 = fit_poly_surface(x_c, y_c, z_sel, degree=2, ridge=args.ridge)
    z_fit = evaluate_poly(theta2, x_c, y_c, degree=2)

    # Target degree (>=2); compare with baseline if degree != 2
    cubic_ok = False
    z_fit3 = None  # type: ignore
    theta3 = None  # type: ignore
    target_deg = max(2, int(args.poly_degree))
    if target_deg != 2:
        try:
            theta3 = fit_poly_surface(x_c, y_c, z_sel, degree=target_deg, ridge=args.ridge)
            z_fit3 = evaluate_poly(theta3, x_c, y_c, degree=target_deg)
            cubic_ok = True
        except Exception as _cubic_err:
            cubic_ok = False

    # Compute metrics
    rmse = float(np.sqrt(np.mean((z_sel - z_fit) ** 2)))
    r2 = 1.0 - float(np.sum((z_sel - z_fit) ** 2) / np.sum((z_sel - np.mean(z_sel)) ** 2))
    if cubic_ok and z_fit3 is not None:
        rmse3 = float(np.sqrt(np.mean((z_sel - z_fit3) ** 2)))
        r23 = 1.0 - float(np.sum((z_sel - z_fit3) ** 2) / np.sum((z_sel - np.mean(z_sel)) ** 2))
        print(f"[info] Deg2: RMSE={rmse:.6f}, R^2={r2:.6f} | Deg{target_deg}: RMSE={rmse3:.6f}, R^2={r23:.6f}")
    else:
        print(f"[info] Deg2: RMSE={rmse:.6f}, R^2={r2:.6f}")

    # Combined or separate figure mode
    if getattr(args, 'combined', False):
        # --- Combined single window (original + deg2 + optional degN) ---
        fig = plt.figure(figsize=(18, 5) if cubic_ok else (12, 5))

        ax1 = fig.add_subplot(1, 2, 1, projection='3d')
        ax1.scatter(x_sel, y_sel, z_sel, s=2, c=z_sel, cmap='viridis')
        ax1.set_title(f'Frame {target_frame} original points in {region_label}\n'
                      f'x=[{x0:.2f},{x1:.2f}], y=[{y0:.2f},{y1:.2f}] (n={x_sel.size})')
        ax1.set_xlabel('X'); ax1.set_ylabel('Y'); ax1.set_zlabel('Z')
        ax1.set_xlim(x0, x1); ax1.set_ylim(y0, y1)

        # Build grid for smooth surface rendering (deg2 and optional degN)
        try:
            nx = ny = int(max(20, args.grid_res))
            gx = np.linspace(x0, x1, nx)
            gy = np.linspace(y0, y1, ny)
            GX, GY = np.meshgrid(gx, gy)
            GZq = evaluate_poly(theta2, GX - x_mean, GY - y_mean, degree=2)
            ax2 = fig.add_subplot(1, 3, 2, projection='3d') if cubic_ok else fig.add_subplot(1, 2, 2, projection='3d')
            surfq = ax2.plot_surface(GX, GY, GZq, cmap='viridis', edgecolor='none', alpha=0.9)
            ax2.set_title(f'Frame {target_frame} deg2 (quadratic)\nRMSE={rmse:.4f}, R^2={r2:.4f}')
            ax2.set_xlabel('X'); ax2.set_ylabel('Y'); ax2.set_zlabel('Z')
            ax2.set_xlim(x0, x1); ax2.set_ylim(y0, y1)
            fig.colorbar(surfq, ax=ax2, shrink=0.6, pad=0.1)
        except Exception:
            ax2 = fig.add_subplot(1, 3, 2, projection='3d') if cubic_ok else fig.add_subplot(1, 2, 2, projection='3d')
            try:
                tri = Triangulation(x_sel, y_sel)
                ax2.plot_trisurf(tri, z_fit, cmap='viridis', edgecolor='none', alpha=0.9)
                ax2.set_title(f'Frame {target_frame} deg2 (trisurf)\nRMSE={rmse:.4f}, R^2={r2:.4f}')
            except Exception:
                ax2.scatter(x_sel, y_sel, z_fit, s=2, c=z_fit, cmap='viridis')
                ax2.set_title(f'Frame {target_frame} deg2 (scatter)\nRMSE={rmse:.4f}, R^2={r2:.4f}')
            ax2.set_xlabel('X'); ax2.set_ylabel('Y'); ax2.set_zlabel('Z')
            ax2.set_xlim(x0, x1); ax2.set_ylim(y0, y1)

        if cubic_ok:
            try:
                GZc = evaluate_poly(theta3, GX - x_mean, GY - y_mean, degree=target_deg)
                ax3 = fig.add_subplot(1, 3, 3, projection='3d')
                surfc = ax3.plot_surface(GX, GY, GZc, cmap='plasma', edgecolor='none', alpha=0.9)
                ax3.set_title(f'Frame {target_frame} deg{target_deg}\nRMSE={rmse3:.4f}, R^2={r23:.4f}')
                ax3.set_xlabel('X'); ax3.set_ylabel('Y'); ax3.set_zlabel('Z')
                ax3.set_xlim(x0, x1); ax3.set_ylim(y0, y1)
                fig.colorbar(surfc, ax=ax3, shrink=0.6, pad=0.1)
            except Exception:
                ax3 = fig.add_subplot(1, 3, 3, projection='3d')
                try:
                    tri3 = Triangulation(x_sel, y_sel)
                    ax3.plot_trisurf(tri3, z_fit3, cmap='plasma', edgecolor='none', alpha=0.9)
                    ax3.set_title(f'Frame {target_frame} deg{target_deg} (trisurf)\nRMSE={rmse3:.4f}, R^2={r23:.4f}')
                except Exception:
                    ax3.scatter(x_sel, y_sel, z_fit3, s=2, c=z_fit3, cmap='plasma')
                    ax3.set_title(f'Frame {target_frame} deg{target_deg} (scatter)\nRMSE={rmse3:.4f}, R^2={r23:.4f}')
                ax3.set_xlabel('X'); ax3.set_ylabel('Y'); ax3.set_zlabel('Z')
                ax3.set_xlim(x0, x1); ax3.set_ylim(y0, y1)

        # Harmonize z-limits and aspect
        try:
            zmins = [float(np.nanmin(z_sel))]
            zmaxs = [float(np.nanmax(z_sel))]
            try:
                zmins.append(float(np.nanmin(GZq)))
                zmaxs.append(float(np.nanmax(GZq)))
            except Exception:
                zmins.append(float(np.nanmin(z_fit)))
                zmaxs.append(float(np.nanmax(z_fit)))
            if cubic_ok:
                try:
                    zmins.append(float(np.nanmin(GZc)))
                    zmaxs.append(float(np.nanmax(GZc)))
                except Exception:
                    zmins.append(float(np.nanmin(z_fit3)))
                    zmaxs.append(float(np.nanmax(z_fit3)))
            zlo, zhi = min(zmins), max(zmaxs)
            aspect = (x1 - x0, y1 - y0, max(1e-6, zhi - zlo))
            ax1.set_zlim(zlo, zhi); ax1.set_box_aspect(aspect)
            ax2.set_zlim(zlo, zhi); ax2.set_box_aspect(aspect)
            if cubic_ok:
                ax3.set_zlim(zlo, zhi); ax3.set_box_aspect(aspect)
        except Exception:
            pass

        plt.tight_layout()

        # Save combined
        out: Optional[Path]
        if args.save is None:
            out = args.csv.resolve().parent / f"reconstruct_frame_{int(target_frame)}_{'dense' if args.region=='dense' else 'all'}.png"
        else:
            out = Path(args.save)
        if out is not None:
            out.parent.mkdir(parents=True, exist_ok=True)
            _save_figure(fig, out, dpi=args.save_dpi, size_px=args.save_size_px)
            print(f"Saved figure to: {out}")

        if not args.no_show:
            print("[hint] 单窗口：1/2/3/4 切换显示，S 保存，Q 退出窗口。")
            try:
                print(f"[info] Matplotlib backend: {mpl.get_backend()}")
            except Exception:
                pass
            # Maximize
            if args.maximize or args.fullscreen:
                _maximize_or_fullscreen(fig, maximize=args.maximize, fullscreen=args.fullscreen)
            print("[info] 正在打开交互窗口……")
            plt.show()
    else:
        # --- Separate figures mode ---
        # Common z-limits
        try:
            # reuse or compute small grid for limits using deg2
            nx = ny = int(max(20, args.grid_res))
            gx = np.linspace(x0, x1, nx)
            gy = np.linspace(y0, y1, ny)
            GX, GY = np.meshgrid(gx, gy)
            GZq = evaluate_poly(theta2, GX - x_mean, GY - y_mean, degree=2)
        except Exception:
            GZq = z_fit

        zmins = [float(np.nanmin(z_sel))]
        zmaxs = [float(np.nanmax(z_sel))]
        try:
            zmins.append(float(np.nanmin(GZq)))
            zmaxs.append(float(np.nanmax(GZq)))
        except Exception:
            pass
        if cubic_ok and z_fit3 is not None:
            try:
                GZc = evaluate_poly(theta3, GX - x_mean, GY - y_mean, degree=target_deg)
                zmins.append(float(np.nanmin(GZc)))
                zmaxs.append(float(np.nanmax(GZc)))
            except Exception:
                zmins.append(float(np.nanmin(z_fit3)))
                zmaxs.append(float(np.nanmax(z_fit3)))
        zlo, zhi = min(zmins), max(zmaxs)
        aspect = (x1 - x0, y1 - y0, max(1e-6, zhi - zlo))

        figs = []

        # Figure 1: original points
        fig1 = plt.figure(figsize=(8, 6))
        ax1 = fig1.add_subplot(1, 1, 1, projection='3d')
        ax1.scatter(x_sel, y_sel, z_sel, s=2, c=z_sel, cmap='viridis')
        ax1.set_title(f'Frame {target_frame} original points in {region_label}\n'
                      f'x=[{x0:.2f},{x1:.2f}], y=[{y0:.2f},{y1:.2f}] (n={x_sel.size})')
        ax1.set_xlabel('X'); ax1.set_ylabel('Y'); ax1.set_zlabel('Z')
        ax1.set_xlim(x0, x1); ax1.set_ylim(y0, y1); ax1.set_zlim(zlo, zhi); ax1.set_box_aspect(aspect)
        figs.append((fig1, 'orig'))

        # Figure 2: deg2 surface
        fig2 = plt.figure(figsize=(8, 6))
        ax2 = fig2.add_subplot(1, 1, 1, projection='3d')
        try:
            surfq = ax2.plot_surface(GX, GY, GZq, cmap='viridis', edgecolor='none', alpha=0.9)
            fig2.colorbar(surfq, ax=ax2, shrink=0.7, pad=0.1)
            ax2.set_title(f'Frame {target_frame} deg2 (quadratic)\nRMSE={rmse:.4f}, R^2={r2:.4f}')
        except Exception:
            try:
                tri = Triangulation(x_sel, y_sel)
                ax2.plot_trisurf(tri, z_fit, cmap='viridis', edgecolor='none', alpha=0.9)
                ax2.set_title(f'Frame {target_frame} deg2 (trisurf)\nRMSE={rmse:.4f}, R^2={r2:.4f}')
            except Exception:
                ax2.scatter(x_sel, y_sel, z_fit, s=2, c=z_fit, cmap='viridis')
                ax2.set_title(f'Frame {target_frame} deg2 (scatter)\nRMSE={rmse:.4f}, R^2={r2:.4f}')
        ax2.set_xlabel('X'); ax2.set_ylabel('Y'); ax2.set_zlabel('Z')
        ax2.set_xlim(x0, x1); ax2.set_ylim(y0, y1); ax2.set_zlim(zlo, zhi); ax2.set_box_aspect(aspect)
        figs.append((fig2, f'deg2'))

        # Figure 3: target degree
        if cubic_ok and z_fit3 is not None:
            fig3 = plt.figure(figsize=(8, 6))
            ax3 = fig3.add_subplot(1, 1, 1, projection='3d')
            try:
                GZc = evaluate_poly(theta3, GX - x_mean, GY - y_mean, degree=target_deg)
                surfc = ax3.plot_surface(GX, GY, GZc, cmap='plasma', edgecolor='none', alpha=0.9)
                fig3.colorbar(surfc, ax=ax3, shrink=0.7, pad=0.1)
                ax3.set_title(f'Frame {target_frame} deg{target_deg}\nRMSE={rmse3:.4f}, R^2={r23:.4f}')
            except Exception:
                try:
                    tri3 = Triangulation(x_sel, y_sel)
                    ax3.plot_trisurf(tri3, z_fit3, cmap='plasma', edgecolor='none', alpha=0.9)
                    ax3.set_title(f'Frame {target_frame} deg{target_deg} (trisurf)\nRMSE={rmse3:.4f}, R^2={r23:.4f}')
                except Exception:
                    ax3.scatter(x_sel, y_sel, z_fit3, s=2, c=z_fit3, cmap='plasma')
                    ax3.set_title(f'Frame {target_frame} deg{target_deg} (scatter)\nRMSE={rmse3:.4f}, R^2={r23:.4f}')
            ax3.set_xlabel('X'); ax3.set_ylabel('Y'); ax3.set_zlabel('Z')
            ax3.set_xlim(x0, x1); ax3.set_ylim(y0, y1); ax3.set_zlim(zlo, zhi); ax3.set_box_aspect(aspect)
            figs.append((fig3, f'deg{target_deg}'))

        # Save separate
        if args.save is None:
            out_dir = args.csv.resolve().parent
            base_name = f"reconstruct_frame_{int(target_frame)}_{'dense' if args.region=='dense' else 'all'}"
        else:
            save_path = Path(args.save)
            if save_path.suffix.lower() == '.png':
                out_dir = save_path.parent
                base_name = save_path.stem
            else:
                out_dir = save_path
                base_name = f"reconstruct_frame_{int(target_frame)}_{'dense' if args.region=='dense' else 'all'}"
        out_dir.mkdir(parents=True, exist_ok=True)
        saved_paths = []
        for f, tag in figs:
            pth = out_dir / f"{base_name}_{tag}.png"
            try:
                _save_figure(f, pth, dpi=args.save_dpi, size_px=args.save_size_px)
                saved_paths.append(pth)
            except Exception:
                pass
        if saved_paths:
            print("Saved figures:")
            for pth in saved_paths:
                print(f"  - {pth}")

        if not args.no_show:
            print("[hint] 多窗口：每个窗口可独立交互（工具栏）；关闭任意窗口互不影响。")
            try:
                print(f"[info] Matplotlib backend: {mpl.get_backend()}")
            except Exception:
                pass
            # Try to maximize each window (best-effort)
            if args.maximize or args.fullscreen:
                try:
                    for f, _ in figs:
                        _maximize_or_fullscreen(f, maximize=args.maximize, fullscreen=args.fullscreen)
                except Exception:
                    pass
            print("[info] 正在打开交互窗口……")
            plt.show()


if __name__ == '__main__':
    main()
