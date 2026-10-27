#!/usr/bin/env python3
import argparse
import math
import os
import time

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import rospy
import sensor_msgs.point_cloud2 as pc2
from sensor_msgs.msg import PointCloud2
from visualization_msgs.msg import MarkerArray

try:
    import plotly.graph_objects as go
except Exception:
    go = None


def _quat_to_rot(qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    n = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if n <= 1e-12:
        return np.eye(3, dtype=float)
    x = qx / n
    y = qy / n
    z = qz / n
    w = qw / n
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=float,
    )


def _cloud_to_xyz(msg: PointCloud2) -> np.ndarray:
    if msg is None:
        return np.empty((0, 3), dtype=np.float32)
    pts = np.array(list(pc2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True)), dtype=np.float32)
    if pts.ndim != 2 or pts.shape[1] != 3:
        return np.empty((0, 3), dtype=np.float32)
    return pts


def _marker_to_xyz(msg: MarkerArray) -> np.ndarray:
    if msg is None or not msg.markers:
        return np.empty((0, 3), dtype=np.float32)
    clouds = []
    for mk in msg.markers:
        if not mk.points:
            continue
        arr = np.asarray([[p.x, p.y, p.z] for p in mk.points], dtype=np.float32)
        if arr.size == 0:
            continue
        q = mk.pose.orientation
        t = mk.pose.position
        rot = _quat_to_rot(float(q.x), float(q.y), float(q.z), float(q.w))
        arr = (arr @ rot.T) + np.array([float(t.x), float(t.y), float(t.z)], dtype=np.float32)
        clouds.append(arr)
    if not clouds:
        return np.empty((0, 3), dtype=np.float32)
    return np.concatenate(clouds, axis=0)


def _downsample(arr: np.ndarray, max_points: int) -> np.ndarray:
    if arr is None or arr.size == 0:
        return np.empty((0, 3), dtype=np.float32)
    if max_points <= 0:
        # max_points<=0 means keep all points for full-cloud comparison.
        return arr
    if arr.shape[0] <= max_points:
        return arr
    rng = np.random.default_rng(20260315)
    idx = rng.choice(arr.shape[0], size=max_points, replace=False)
    return arr[idx]


def _z_stat(points: np.ndarray, mode: str) -> float:
    if points.size == 0:
        return float("nan")
    if mode == "mean":
        return float(np.nanmean(points[:, 2]))
    return float(np.nanmedian(points[:, 2]))


def _z_shift_to_ref(ref_points: np.ndarray, target_points: np.ndarray, mode: str) -> float:
    if mode == "none" or ref_points.size == 0 or target_points.size == 0:
        return 0.0
    ref_z = _z_stat(ref_points, mode)
    tgt_z = _z_stat(target_points, mode)
    if not np.isfinite(ref_z) or not np.isfinite(tgt_z):
        return 0.0
    return ref_z - tgt_z


def _shift_points_z(points: np.ndarray, dz: float) -> np.ndarray:
    if points.size == 0 or abs(dz) <= 1e-12:
        return points
    shifted = points.copy()
    shifted[:, 2] = shifted[:, 2] + np.float32(dz)
    return shifted


def _apply_display_z_alignment(pts_rot: np.ndarray, pts_recon: np.ndarray, pts_marker: np.ndarray, mode: str):
    if mode == "none":
        return pts_rot, pts_recon, pts_marker, 0.0, 0.0

    dz_recon = _z_shift_to_ref(pts_rot, pts_recon, mode)
    if pts_recon.size > 0:
        # Keep reconstructed marker and cloud in one display frame by default.
        dz_marker = dz_recon
    else:
        dz_marker = _z_shift_to_ref(pts_rot, pts_marker, mode)

    pts_recon_aligned = _shift_points_z(pts_recon, dz_recon)
    pts_marker_aligned = _shift_points_z(pts_marker, dz_marker)
    return pts_rot, pts_recon_aligned, pts_marker_aligned, dz_recon, dz_marker


def _plane_axes(plane: str):
    if plane == "xy":
        return 0, 1, 2, "x (m)", "y (m)", "z"
    if plane == "yz":
        return 1, 2, 0, "y (m)", "z (m)", "x"
    return 0, 2, 1, "x (m)", "z (m)", "y"


def _compute_lims(pts_rot: np.ndarray, pts_recon: np.ndarray, pts_marker: np.ndarray):
    all_sets = [p for p in (pts_rot, pts_recon, pts_marker) if p.size > 0]
    if all_sets:
        all_xyz = np.concatenate(all_sets, axis=0)
        xmin, ymin, zmin = np.nanmin(all_xyz, axis=0)
        xmax, ymax, zmax = np.nanmax(all_xyz, axis=0)
        dx = max(0.5, float(xmax - xmin) * 0.06)
        dy = max(0.5, float(ymax - ymin) * 0.06)
        dz = max(0.2, float(zmax - zmin) * 0.08)
        return all_xyz, (xmin - dx, xmax + dx, ymin - dy, ymax + dy, zmin - dz, zmax + dz)
    return np.empty((0, 3), dtype=np.float32), (-1.0, 1.0, -1.0, 1.0, -0.5, 0.5)


def _compute_plane_lims(all_xyz: np.ndarray, plane: str):
    if all_xyz.size == 0:
        return (-1.0, 1.0, -0.5, 0.5)
    ax0, ax1, _, _, _, _ = _plane_axes(plane)
    v0 = all_xyz[:, ax0]
    v1 = all_xyz[:, ax1]
    lo0 = float(np.nanmin(v0))
    hi0 = float(np.nanmax(v0))
    lo1 = float(np.nanmin(v1))
    hi1 = float(np.nanmax(v1))
    d0 = max(0.5, (hi0 - lo0) * 0.06)
    d1 = max(0.2, (hi1 - lo1) * 0.08)
    return (lo0 - d0, hi0 + d0, lo1 - d1, hi1 + d1)


def _plot_overlay(ax, pts_rot: np.ndarray, pts_recon: np.ndarray, pts_marker: np.ndarray, lims):
    # Three topic frames in one coordinate system for direct visual comparison.
    if pts_rot.size > 0:
        ax.scatter(
            pts_rot[:, 0],
            pts_rot[:, 1],
            pts_rot[:, 2],
            s=0.9,
            c="#4e79a7",
            alpha=0.22,
            depthshade=False,
            label=f"/livox/lidar_rotated (n={pts_rot.shape[0]})",
        )
    if pts_recon.size > 0:
        ax.scatter(
            pts_recon[:, 0],
            pts_recon[:, 1],
            pts_recon[:, 2],
            s=1.4,
            c="#f28e2b",
            alpha=0.78,
            depthshade=False,
            label=f"/wave/reconstructed_cloud (n={pts_recon.shape[0]})",
        )
    if pts_marker.size > 0:
        ax.scatter(
            pts_marker[:, 0],
            pts_marker[:, 1],
            pts_marker[:, 2],
            s=1.0,
            c="#59a14f",
            alpha=0.55,
            depthshade=False,
            label=f"/wave/reconstructed_marker (n={pts_marker.shape[0]})",
        )

    if pts_rot.size == 0 and pts_recon.size == 0 and pts_marker.size == 0:
        ax.text2D(0.5, 0.5, "no data", transform=ax.transAxes, ha="center", va="center")

    ax.set_xlim(lims[0], lims[1])
    ax.set_ylim(lims[2], lims[3])
    ax.set_zlim(lims[4], lims[5])
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_zlabel("z (m)")
    ax.view_init(elev=24, azim=-58)
    ax.set_box_aspect((1.0, 1.0, 0.35))
    ax.grid(True, alpha=0.25)
    if ax.collections:
        ax.legend(loc="upper right", fontsize=8)


def _plot_plane_overlay(ax, pts_rot: np.ndarray, pts_recon: np.ndarray, pts_marker: np.ndarray, plane: str, plane_lims):
    ax0, ax1, _, xlabel, ylabel, hidden_label = _plane_axes(plane)

    def draw(points: np.ndarray, color: str, alpha: float, size: float, label: str):
        if points.size == 0:
            return
        ax.scatter(
            points[:, ax0],
            points[:, ax1],
            s=size,
            c=color,
            alpha=alpha,
            linewidths=0,
            label=label,
        )

    draw(pts_rot, "#4e79a7", 0.24, 2.0, f"/livox/lidar_rotated (project {hidden_label})")
    draw(pts_recon, "#f28e2b", 0.78, 3.0, f"/wave/reconstructed_cloud (project {hidden_label})")
    draw(pts_marker, "#59a14f", 0.56, 2.2, f"/wave/reconstructed_marker (project {hidden_label})")

    if pts_rot.size == 0 and pts_recon.size == 0 and pts_marker.size == 0:
        ax.text(0.5, 0.5, "no data", transform=ax.transAxes, ha="center", va="center")

    ax.set_xlim(plane_lims[0], plane_lims[1])
    ax.set_ylim(plane_lims[2], plane_lims[3])
    ax.set_xlabel(xlabel)
    ax.set_ylabel(ylabel)
    ax.set_title(f"Same-plane projection ({plane.upper()})")
    ax.grid(True, alpha=0.25)
    ax.set_aspect("equal", adjustable="box")
    if ax.collections:
        ax.legend(loc="upper right", fontsize=8)


def _write_interactive_html(
    output_html: str,
    title: str,
    pts_rot: np.ndarray,
    pts_recon: np.ndarray,
    pts_marker: np.ndarray,
    lims,
    z_align_mode: str,
    z_shift_recon: float,
    z_shift_marker: float,
):
    if go is None:
        return None

    fig = go.Figure()

    series = [
        (pts_rot, "#4e79a7", 1.5, "/livox/lidar_rotated"),
        (pts_recon, "#f28e2b", 2.5, "/wave/reconstructed_cloud"),
        (pts_marker, "#59a14f", 1.8, "/wave/reconstructed_marker"),
    ]

    for points, color, size, label in series:
        if points.size == 0:
            continue
        fig.add_trace(
            go.Scatter3d(
                x=points[:, 0],
                y=points[:, 1],
                z=points[:, 2],
                mode="markers",
                name=label,
                marker={"size": size, "color": color, "opacity": 0.6},
            ),
        )

    if z_align_mode == "none":
        z_note = "display z-align: disabled"
    else:
        z_note = f"display z-align ({z_align_mode}): recon {z_shift_recon:+.3f} m, marker {z_shift_marker:+.3f} m"

    fig.update_layout(
        title=f"{title} | interactive 3D overlay<br><sup>{z_note}</sup>",
        template="plotly_white",
        legend={"orientation": "h", "yanchor": "bottom", "y": 1.02, "xanchor": "left", "x": 0.0},
        margin={"l": 0, "r": 0, "t": 70, "b": 0},
        scene={
            "xaxis": {"title": "x (m)", "range": [lims[0], lims[1]]},
            "yaxis": {"title": "y (m)", "range": [lims[2], lims[3]]},
            "zaxis": {"title": "z (m)", "range": [lims[4], lims[5]]},
            "camera": {"eye": {"x": 1.55, "y": -1.75, "z": 0.72}},
            "aspectmode": "manual",
            "aspectratio": {"x": 1.0, "y": 1.0, "z": 0.35},
        },
    )
    fig.write_html(output_html, include_plotlyjs="cdn")
    return output_html


def main() -> int:
    parser = argparse.ArgumentParser(description="Capture one-frame comparison plot for lidar_rotated and reconstruction topics.")
    parser.add_argument("--title", default="Frame Comparison")
    parser.add_argument("--output", required=True)
    parser.add_argument("--no-png", action="store_true")
    parser.add_argument("--timeout", type=int, default=30)
    parser.add_argument("--max-points", type=int, default=15000, help="Max points per topic; <=0 keeps all points")
    parser.add_argument("--plane", choices=("xy", "xz", "yz"), default="xz")
    parser.add_argument("--z-align", choices=("none", "median", "mean"), default="median")
    parser.add_argument("--topic-rotated", default="/livox/lidar_rotated")
    parser.add_argument("--topic-recon-cloud", default="/wave/reconstructed_cloud")
    parser.add_argument("--topic-marker", default="/wave/reconstructed_marker")
    args = parser.parse_args()

    rospy.init_node("capture_wave_frame_comparison", anonymous=True, disable_signals=True)

    state = {
        "rotated": None,
        "recon_cloud": None,
        "marker": None,
        "t_rot": None,
        "t_recon": None,
        "t_mk": None,
    }

    def on_rot(msg):
        if state["rotated"] is None:
            state["rotated"] = msg
            state["t_rot"] = rospy.Time.now().to_sec()

    def on_recon(msg):
        if state["recon_cloud"] is None:
            state["recon_cloud"] = msg
            state["t_recon"] = rospy.Time.now().to_sec()

    def on_marker(msg):
        if state["marker"] is None:
            state["marker"] = msg
            state["t_mk"] = rospy.Time.now().to_sec()

    rospy.Subscriber(args.topic_rotated, PointCloud2, on_rot, queue_size=1)
    rospy.Subscriber(args.topic_recon_cloud, PointCloud2, on_recon, queue_size=1)
    rospy.Subscriber(args.topic_marker, MarkerArray, on_marker, queue_size=1)

    t0 = time.time()
    while (time.time() - t0) < float(args.timeout):
        if state["rotated"] is not None and state["recon_cloud"] is not None and state["marker"] is not None:
            break
        time.sleep(0.05)

    pts_rot = _downsample(_cloud_to_xyz(state["rotated"]), args.max_points)
    pts_recon = _downsample(_cloud_to_xyz(state["recon_cloud"]), args.max_points)
    pts_marker = _downsample(_marker_to_xyz(state["marker"]), args.max_points)
    pts_rot, pts_recon, pts_marker, z_shift_recon, z_shift_marker = _apply_display_z_alignment(
        pts_rot,
        pts_recon,
        pts_marker,
        args.z_align,
    )

    all_xyz, lims = _compute_lims(pts_rot, pts_recon, pts_marker)
    plane_lims = _compute_plane_lims(all_xyz, args.plane)
    html_output = f"{os.path.splitext(args.output)[0]}_interactive.html"

    n1 = int(pts_rot.shape[0])
    n2 = int(pts_recon.shape[0])
    n3 = int(pts_marker.shape[0])

    if not args.no_png:
        fig = plt.figure(figsize=(15, 7), dpi=160)
        ax_3d = fig.add_subplot(1, 2, 1, projection="3d")
        ax_2d = fig.add_subplot(1, 2, 2)
        _plot_overlay(ax_3d, pts_rot, pts_recon, pts_marker, lims)
        _plot_plane_overlay(ax_2d, pts_rot, pts_recon, pts_marker, args.plane, plane_lims)
        if args.z_align == "none":
            png_note = "display z-align: disabled"
        else:
            png_note = f"display z-align ({args.z_align}): recon {z_shift_recon:+.3f} m, marker {z_shift_marker:+.3f} m"
        fig.suptitle(f"{args.title} | 3D overlay + {args.plane.upper()} plane projection | {png_note}")
        fig.tight_layout(rect=[0.0, 0.0, 1.0, 0.95])
        fig.savefig(args.output)
        plt.close(fig)

    saved_html = _write_interactive_html(
        html_output,
        args.title,
        pts_rot,
        pts_recon,
        pts_marker,
        lims,
        args.z_align,
        z_shift_recon,
        z_shift_marker,
    )

    if not args.no_png:
        print(f"saved_png={args.output}")
    if saved_html:
        print(f"saved_interactive_html={saved_html}")
    print(f"count_rotated={n1}")
    print(f"count_recon_cloud={n2}")
    print(f"count_marker_pts={n3}")
    print(f"z_align_mode={args.z_align}")
    print(f"z_shift_recon={z_shift_recon:.6f}")
    print(f"z_shift_marker={z_shift_marker:.6f}")
    print(f"projection_plane={args.plane}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
