#!/usr/bin/env python3
"""
AR4-MK5 300 DPI Technical 3D CAD Renderer (pure numpy + trimesh + matplotlib).
Generates:
  - fig00_master_tree.png (CATIA V5 Product Tree & Kinematic Chain diagram)
  - For each of the 8 chapters:
      * fig0X_<key>_exploded.png  (Color-coded Exploded Isometric + dashed assembly vectors + callouts + legend)
      * fig0X_<key>_assembled.png (Assembled 3D Isometric + Orthographic Side/Top/Cutaway with CAD dimensions)
"""
import os
os.environ.setdefault("MPLCONFIGDIR", "/tmp/mpl_ar4_cache")

import math
from typing import List, Tuple, Dict, Optional
import numpy as np
import trimesh

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection, LineCollection
from matplotlib.patches import FancyBboxPatch, Circle, FancyArrowPatch, Rectangle
from matplotlib.colors import to_rgb

from ar4_assembly_kinematics import (
    AssemblyScene, PartInstance, ALL_BUILDERS,
    X_J2, Z_J2, X_J3, Z_J3, X_J5, Z_J5,
)

OUT_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "assembly_figures")
os.makedirs(OUT_DIR, exist_ok=True)


# ---------------------------------------------------------------------------
# Camera Projection & Pure-NumPy Half-Space Cutaway Clipping
# ---------------------------------------------------------------------------
def camera_matrix(elev_deg: float, azim_deg: float) -> np.ndarray:
    """
    Returns 3x3 matrix R_cam mapping world point p -> [u (screen right), v (screen up), w (toward viewer)].
    Matches matplotlib's azim/elev convention cleanly (Z-up world).
    """
    el = math.radians(elev_deg)
    az = math.radians(azim_deg)
    # Camera eye direction (pointing from origin toward viewer)
    view = np.array([
        math.cos(el) * math.cos(az),
        math.cos(el) * math.sin(az),
        math.sin(el),
    ], dtype=float)
    view /= np.linalg.norm(view)
    world_up = np.array([0.0, 0.0, 1.0])
    if abs(np.dot(view, world_up)) > 0.999:
        world_up = np.array([0.0, 1.0, 0.0])
    right = np.cross(world_up, view)
    right /= np.linalg.norm(right)
    up = np.cross(view, right)
    up /= np.linalg.norm(up)
    return np.vstack([right, up, view])


def ortho_camera(view_mode: str) -> np.ndarray:
    """Exact orthographic projection matrix R_cam for side/top engineering elevations."""
    if view_mode in ("side_xz", "cutaway_xz"):
        # Looking from -Y toward +Y: +X right, +Z up, -Y toward viewer
        return np.array([
            [1.0,  0.0, 0.0],
            [0.0,  0.0, 1.0],
            [0.0, -1.0, 0.0],
        ])
    elif view_mode in ("side_yz", "cutaway_yz"):
        # Looking from +X toward -X: +Y right, +Z up, +X toward viewer
        return np.array([
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            [1.0, 0.0, 0.0],
        ])
    elif view_mode == "top_xy":
        # Looking from +Z down toward -Z: +X right, +Y up, +Z toward viewer
        return np.array([
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
        ])
    return camera_matrix(20, -45)


def clip_mesh_halfspace(mesh: trimesh.Trimesh, plane_origin, plane_normal) -> trimesh.Trimesh:
    """
    Pure-numpy exact triangle clipping keeping side dot(p - origin, normal) <= 0.
    No scipy required! Produces clean cutaways along any cutting plane.
    """
    origin = np.asarray(plane_origin, dtype=float)
    normal = np.asarray(plane_normal, dtype=float)
    normal = normal / np.linalg.norm(normal)

    verts = np.asarray(mesh.vertices, dtype=float)
    faces = np.asarray(mesh.faces, dtype=np.int64)
    if len(faces) == 0:
        return mesh

    d = (verts - origin) @ normal  # <= 0 is kept
    fd = d[faces]  # (F, 3)

    # All inside
    keep_all = np.all(fd <= 1e-6, axis=1)
    # Straddling
    keep_any = np.any(fd < -1e-6, axis=1)
    straddle = keep_any & (~keep_all)

    out_tris = []
    if np.any(keep_all):
        out_tris.append(verts[faces[keep_all]])

    if np.any(straddle):
        s_faces = faces[straddle]
        s_fd = fd[straddle]
        new_tris = []
        for fi in range(len(s_faces)):
            idx = s_faces[fi]
            dv = s_fd[fi]
            pts = verts[idx]
            inside = [i for i in range(3) if dv[i] <= 0.0]
            outside = [i for i in range(3) if dv[i] > 0.0]
            if len(inside) == 1:
                i0 = inside[0]
                o1, o2 = outside[0], outside[1]
                t1 = dv[i0] / (dv[i0] - dv[o1])
                t2 = dv[i0] / (dv[i0] - dv[o2])
                p1 = pts[i0] + t1 * (pts[o1] - pts[i0])
                p2 = pts[i0] + t2 * (pts[o2] - pts[i0])
                # Preserve winding
                if (i0 + 1) % 3 == o1:
                    new_tris.append([pts[i0], p1, p2])
                else:
                    new_tris.append([pts[i0], p2, p1])
            elif len(inside) == 2:
                o0 = outside[0]
                i1, i2 = inside[0], inside[1]
                t1 = dv[i1] / (dv[i1] - dv[o0])
                t2 = dv[i2] / (dv[i2] - dv[o0])
                p1 = pts[i1] + t1 * (pts[o0] - pts[i1])
                p2 = pts[i2] + t2 * (pts[o0] - pts[i2])
                if (i1 + 1) % 3 == i2:
                    new_tris.append([pts[i1], pts[i2], p2])
                    new_tris.append([pts[i1], p2, p1])
                else:
                    new_tris.append([pts[i2], pts[i1], p1])
                    new_tris.append([pts[i2], p1, p2])
        if new_tris:
            out_tris.append(np.asarray(new_tris, dtype=float))

    if not out_tris:
        return trimesh.Trimesh()
    all_t = np.vstack(out_tris)
    v_flat = all_t.reshape(-1, 3)
    f_flat = np.arange(len(v_flat), dtype=np.int64).reshape(-1, 3)
    return trimesh.Trimesh(vertices=v_flat, faces=f_flat, process=False)


# ---------------------------------------------------------------------------
# Studio Lighting + Crease Edge Extraction + Painter's Depth Rendering
# ---------------------------------------------------------------------------
def extract_feature_edges(mesh: trimesh.Trimesh, R_cam: np.ndarray,
                          crease_deg: float = 28.0) -> Tuple[np.ndarray, np.ndarray]:
    """
    Returns (seg_2d, seg_depth) of crisp crease & silhouette edges for front-facing geometry.
    Uses mesh.face_adjacency for fast pure-numpy computation.
    """
    if len(mesh.faces) == 0:
        return np.empty((0, 2, 2)), np.empty((0,))
    verts_cam = mesh.vertices @ R_cam.T
    normals_cam = mesh.face_normals @ R_cam.T
    front = normals_cam[:, 2] > -0.02

    adj = mesh.face_adjacency
    adj_edges = mesh.face_adjacency_edges
    if len(adj) == 0:
        return np.empty((0, 2, 2)), np.empty((0,))

    f0, f1 = adj[:, 0], adj[:, 1]
    both_front = front[f0] & front[f1]
    silhouette = (front[f0] != front[f1])

    # Crease test on front-facing adjacent pairs
    dot_n = np.einsum("ij,ij->i", mesh.face_normals[f0], mesh.face_normals[f1])
    cos_thresh = math.cos(math.radians(crease_deg))
    is_crease = both_front & (dot_n < cos_thresh)

    sel = silhouette | is_crease
    if not np.any(sel):
        return np.empty((0, 2, 2)), np.empty((0,))

    e_idx = adj_edges[sel]
    p0 = verts_cam[e_idx[:, 0]]
    p1 = verts_cam[e_idx[:, 1]]
    seg_2d = np.stack([p0[:, :2], p1[:, :2]], axis=1)
    seg_z = 0.5 * (p0[:, 2] + p1[:, 2])
    return seg_2d, seg_z


def shade_faces(normals_cam: np.ndarray, hex_color: str) -> np.ndarray:
    """Dual-light studio CAD shading (key + cool rim + specular sheen)."""
    base = np.array(to_rgb(hex_color), dtype=float)
    # Key light: top-left-front; Fill light: bottom-right-front
    l_key = np.array([-0.42, 0.56, 0.71])
    l_key /= np.linalg.norm(l_key)
    l_fill = np.array([0.55, -0.25, 0.79])
    l_fill /= np.linalg.norm(l_fill)
    h_vec = l_key + np.array([0.0, 0.0, 1.0])
    h_vec /= np.linalg.norm(h_vec)

    nd_key = np.clip(normals_cam @ l_key, 0.0, 1.0)
    nd_fill = np.clip(normals_cam @ l_fill, 0.0, 1.0)
    spec = np.clip(normals_cam @ h_vec, 0.0, 1.0) ** 18

    intensity = 0.34 + 0.54 * nd_key + 0.16 * nd_fill
    rgb = base[None, :] * intensity[:, None] + 0.16 * spec[:, None]
    rgb = np.clip(rgb, 0.0, 1.0)
    rgba = np.ones((len(normals_cam), 4), dtype=float)
    rgba[:, :3] = rgb
    return rgba


def render_meshes_on_ax(ax, items: List[Tuple[trimesh.Trimesh, str, float]],
                        R_cam: np.ndarray, draw_edges: bool = True,
                        backface_cull: bool = True,
                        edge_lw: float = 0.42) -> Tuple[np.ndarray, np.ndarray]:
    """
    Renders list of (mesh, color_hex, alpha) onto matplotlib Axes using global
    painter's depth-sorted PolyCollection + depth-bucketed crisp crease edges!
    Returns (uv_min, uv_max) bounding box of rendered geometry.
    """
    poly_list = []
    color_list = []
    depth_list = []
    edge_segs = []
    edge_depths = []

    all_uv = []
    for mesh, col, alpha in items:
        if len(mesh.faces) == 0:
            continue
        vc = mesh.vertices @ R_cam.T
        all_uv.append(vc[:, :2])
        nc = mesh.face_normals @ R_cam.T
        if backface_cull:
            mask = nc[:, 2] > -0.02
        else:
            mask = np.ones(len(mesh.faces), dtype=bool)
            # Flip back-facing normals toward viewer for double-sided cutaway interiors
            flip = nc[:, 2] < 0
            nc = nc.copy()
            nc[flip] *= -1.0

        if not np.any(mask):
            continue
        tris_cam = vc[mesh.faces[mask]]
        tris_2d = tris_cam[:, :, :2]
        z_mean = tris_cam[:, :, 2].mean(axis=1)
        rgba = shade_faces(nc[mask], col)
        rgba[:, 3] = alpha

        poly_list.append(tris_2d)
        color_list.append(rgba)
        depth_list.append(z_mean)

        if draw_edges and len(mesh.faces) <= 40000:
            es, ez = extract_feature_edges(mesh, R_cam, crease_deg=30.0)
            if len(es) > 0:
                edge_segs.append(es)
                edge_depths.append(ez)

    if not poly_list:
        return np.zeros(2), np.ones(2)

    polys = np.vstack(poly_list)
    colors = np.vstack(color_list)
    depths = np.concatenate(depth_list)

    # Global depth sort back-to-front
    order = np.argsort(depths)
    polys = polys[order]
    colors = colors[order]
    depths_sorted = depths[order]

    # Bucket faces & feature edges into 32 depth slices so closer parts cleanly occlude farther edges!
    if draw_edges and edge_segs:
        e_all = np.vstack(edge_segs)
        ez_all = np.concatenate(edge_depths)
        z_lo, z_hi = float(depths_sorted[0]), float(depths_sorted[-1])
        n_bins = 28 if (z_hi - z_lo) > 1.0 else 1
        bins = np.linspace(z_lo - 1e-3, z_hi + 1e-3, n_bins + 1)
        f_bin = np.clip(np.digitize(depths_sorted, bins) - 1, 0, n_bins - 1)
        e_bin = np.clip(np.digitize(ez_all, bins) - 1, 0, n_bins - 1)

        for b in range(n_bins):
            fm = (f_bin == b)
            if np.any(fm):
                pc = PolyCollection(polys[fm], facecolors=colors[fm], edgecolors="none",
                                    antialiaseds=False, zorder=2 + b * 2)
                ax.add_collection(pc)
            em = (e_bin == b)
            if np.any(em):
                lc = LineCollection(e_all[em], colors="#1B2631", linewidths=edge_lw,
                                    alpha=0.58, zorder=3 + b * 2)
                ax.add_collection(lc)
    else:
        pc = PolyCollection(polys, facecolors=colors, edgecolors="none",
                            antialiaseds=False, zorder=2)
        ax.add_collection(pc)

    uv_all = np.vstack(all_uv)
    return uv_all.min(axis=0), uv_all.max(axis=0)


# ---------------------------------------------------------------------------
# Collision-Free Callout Placement, Triad & CAD Dimension Arrows
# ---------------------------------------------------------------------------
def place_callouts(ax, anchors: List[Tuple[int, np.ndarray, str]],
                   uv_min: np.ndarray, uv_max: np.ndarray,
                   pad_frac: float = 0.22):
    """
    Places numbered circular callout badges around the left & right perimeter
    of the rendered bounding box with guaranteed zero overlap and crisp leader lines.
    anchors: list of (num, uv_point, color_hex)
    """
    if not anchors:
        return
    span = uv_max - uv_min
    cx = 0.5 * (uv_min[0] + uv_max[0])
    w, h = max(span[0], 10.0), max(span[1], 10.0)

    # Split anchors into left column & right column by u coordinate
    left_a = [a for a in anchors if a[1][0] < cx]
    right_a = [a for a in anchors if a[1][0] >= cx]
    # Balance if heavily skewed
    if len(left_a) > len(right_a) + 3:
        left_a.sort(key=lambda x: x[1][0])
        while len(left_a) > len(right_a) + 2:
            right_a.append(left_a.pop())
    elif len(right_a) > len(left_a) + 3:
        right_a.sort(key=lambda x: x[1][0], reverse=True)
        while len(right_a) > len(left_a) + 2:
            left_a.append(right_a.pop())

    left_a.sort(key=lambda x: x[1][1])
    right_a.sort(key=lambda x: x[1][1])

    x_left = uv_min[0] - w * (pad_frac * 0.58)
    x_right = uv_max[0] + w * (pad_frac * 0.58)

    def distribute_y(group, ymin, ymax):
        n = len(group)
        if n == 0:
            return []
        if n == 1:
            return [group[0][1][1]]
        # Start near actual y, then enforce minimum vertical gap
        ys = np.array([g[1][1] for g in group], dtype=float)
        min_gap = max((ymax - ymin) * 1.05 / max(n, 6), h * 0.095)
        lo, hi = ymin - h * 0.04, ymax + h * 0.04
        # Push apart iteratively
        for _ in range(40):
            for i in range(n - 1):
                diff = ys[i + 1] - ys[i]
                if diff < min_gap:
                    push = 0.5 * (min_gap - diff)
                    ys[i] -= push
                    ys[i + 1] += push
            ys = np.clip(ys, lo, hi)
        return ys.tolist()

    for side_group, x_col in [(left_a, x_left), (right_a, x_right)]:
        ys = distribute_y(side_group, uv_min[1], uv_max[1])
        for (num, pt, col), y_pos in zip(side_group, ys):
            # Leader line with subtle white halo + crisp slate line + anchor dot
            ax.plot([pt[0], x_col], [pt[1], y_pos], color="white", lw=2.2, alpha=0.85, zorder=90)
            ax.plot([pt[0], x_col], [pt[1], y_pos], color="#334155", lw=0.95, zorder=91)
            ax.scatter([pt[0]], [pt[1]], s=18, color=col, edgecolor="white", linewidth=0.7, zorder=92)
            ax.text(
                x_col, y_pos, f"{num}",
                ha="center", va="center", fontsize=8.0, fontweight="bold", color="white",
                bbox=dict(boxstyle="circle,pad=0.28", facecolor=col, edgecolor="#0F172A", linewidth=0.9),
                zorder=95,
            )


def draw_triad(ax, R_cam: np.ndarray, pos: Tuple[float, float] = (0.075, 0.11)):
    """Draws an XYZ coordinate triad in axes-fraction corner."""
    origin = np.array(pos, dtype=float)
    length = 0.052
    for axis, lbl, col in [
        (np.array([1, 0, 0]), "X", "#D62828"),
        (np.array([0, 1, 0]), "Y", "#2A9D8F"),
        (np.array([0, 0, 1]), "Z", "#1D4ED8"),
    ]:
        v2 = (R_cam @ axis)[:2]
        if np.linalg.norm(v2) < 1e-3:
            continue
        tip = origin + v2 * length
        ax.annotate(
            "", xy=tip, xytext=origin, xycoords="axes fraction", textcoords="axes fraction",
            arrowprops=dict(arrowstyle="-|>", color=col, lw=1.4, mutation_scale=9),
            zorder=98,
        )
        lbl_pos = origin + v2 * (length * 1.28)
        ax.text(lbl_pos[0], lbl_pos[1], lbl, transform=ax.transAxes,
                color=col, fontsize=7.5, fontweight="bold", ha="center", va="center", zorder=99)


def draw_dim_callouts(ax, callouts: List[Dict]):
    """Draws crisp CAD extension lines + double-ended dimension arrows + labels on orthographic view."""
    for c in callouts:
        p1 = np.array(c["p1"], dtype=float)
        p2 = np.array(c["p2"], dtype=float)
        col = c.get("color", "#1B365D")
        side = c.get("side", "top")
        txt = c["text"]
        mid = 0.5 * (p1 + p2)

        ax.annotate(
            "", xy=p2, xytext=p1,
            arrowprops=dict(arrowstyle="<|-|>", color=col, lw=1.25, mutation_scale=10),
            zorder=95,
        )
        # Small perpendicular tick marks at ends
        dv = p2 - p1
        L = np.linalg.norm(dv)
        if L > 1e-4:
            perp = np.array([-dv[1], dv[0]]) / L
            tick = min(max(L * 0.06, 2.5), 7.0)
            for p in (p1, p2):
                ax.plot([p[0] - perp[0] * tick, p[0] + perp[0] * tick],
                        [p[1] - perp[1] * tick, p[1] + perp[1] * tick],
                        color=col, lw=0.9, zorder=94)

        offset_map = {
            "top":    (0, 8, "center", "bottom"),
            "bottom": (0, -8, "center", "top"),
            "left":   (-8, 0, "right", "center"),
            "right":  (8, 0, "left", "center"),
        }
        dx, dy, ha, va = offset_map.get(side, (0, 8, "center", "bottom"))
        ax.annotate(
            txt, xy=mid, xytext=(dx, dy), textcoords="offset points",
            ha=ha, va=va, fontsize=7.2, fontweight="bold", color=col,
            bbox=dict(boxstyle="round,pad=0.22", facecolor="white", edgecolor=col, alpha=0.92, lw=0.75),
            zorder=98,
        )


def draw_joint_axes_master(ax, R_cam: np.ndarray, is_ortho_xz: bool = False):
    """Overlays J1-J6 joint rotation axes and limit badges on Chapter 8 Master views."""
    joints = [
        ("J1 (±170°)",      np.array([0, 0, 15]),          np.array([0, 0, 120]),         "#264653", (6, 4)),
        ("J2 (-42°..+90°)", np.array([X_J2, -30, Z_J2]),   np.array([X_J2, 95, Z_J2]),    "#2A9D8F", (6, 4)),
        ("J3 (-89°..+52°)", np.array([X_J3, -25, Z_J3]),   np.array([X_J3, 95, Z_J3]),    "#3A6EA5", (6, 8)),
        ("J4 (±165°)",      np.array([X_J3 + 50, 0, Z_J3]),np.array([X_J5 - 35, 0, Z_J3]),"#E76F51", (-54, -22)),
        ("J5 (±105°)",      np.array([X_J5, -52, Z_J5]),   np.array([X_J5, 58, Z_J5]),    "#7B5EA7", (6, 12)),
        ("J6 (±155°)",      np.array([X_J5 + 10, 0, Z_J5]),np.array([X_J5 + 75, 0, Z_J5]),"#D64550", (6, -12)),
    ]
    for lbl, p0, p1, col, off in joints:
        u0 = (R_cam @ p0)[:2]
        u1 = (R_cam @ p1)[:2]
        if np.linalg.norm(u1 - u0) > 2.0:
            ax.plot([u0[0], u1[0]], [u0[1], u1[1]], ls="--", color=col, lw=1.4, zorder=92)
            ax.scatter([u1[0]], [u1[1]], s=24, color=col, edgecolor="white", lw=0.8, zorder=93)
        else:
            ax.scatter([u0[0]], [u0[1]], s=52, facecolor="white", edgecolor=col, lw=1.6, zorder=93)
            ax.scatter([u0[0]], [u0[1]], s=10, color=col, zorder=94)
        if not is_ortho_xz:
            tip = u1 if np.linalg.norm(u1 - u0) > 2.0 else u0
            ax.annotate(
                lbl, xy=tip, xytext=off, textcoords="offset points",
                fontsize=6.7, fontweight="bold", color=col,
                bbox=dict(boxstyle="round,pad=0.18", facecolor="white", edgecolor=col, alpha=0.94, lw=0.7),
                zorder=97,
            )


# ---------------------------------------------------------------------------
# Figure Builders (Exploded + Assembled/Section + Master Tree)
# ---------------------------------------------------------------------------
def render_exploded_figure(scene: AssemblyScene, idx_num: int) -> str:
    fig = plt.figure(figsize=(11.4, 6.0), dpi=300, facecolor="white")

    # Top Navy Title Banner
    banner = fig.add_axes([0.015, 0.905, 0.97, 0.080])
    banner.set_axis_off()
    banner.add_patch(FancyBboxPatch((0, 0), 1, 1, boxstyle="round,pad=0.01,rounding_size=0.02",
                                    facecolor="#1B365D", edgecolor="none", transform=banner.transAxes))
    banner.text(0.018, 0.64, f"EXPLODED ISOMETRIC ASSEMBLY  —  {scene.key}",
                color="white", fontsize=11.5, fontweight="bold", va="center", transform=banner.transAxes)
    banner.text(0.018, 0.24, scene.subtitle,
                color="#CBD5E1", fontsize=7.6, va="center", transform=banner.transAxes)
    banner.text(0.985, 0.50, f"FIG {idx_num}A", color="#F59E0B", fontsize=10.5, fontweight="bold",
                ha="right", va="center", transform=banner.transAxes)

    # Left 3D Exploded Viewport
    ax = fig.add_axes([0.015, 0.025, 0.695, 0.865], facecolor="#F8FAFC")
    for sp in ax.spines.values():
        sp.set_edgecolor("#CBD5E1")
        sp.set_linewidth(1.0)
    ax.set_xticks([])
    ax.set_yticks([])

    R_cam = camera_matrix(scene.iso_elev, scene.iso_azim)
    items = []
    anchors = []
    for p in scene.parts:
        em = p.exploded_mesh(scale=1.0)
        items.append((em, p.color, 1.0))
        # Pick clean anchor point on exploded mesh (centroid shifted slightly toward outer edge)
        c3 = em.bounds.mean(axis=0) + np.array(p.label_anchor_offset, dtype=float)
        anchors.append((p.num, (R_cam @ c3)[:2], p.color))

    uv_min, uv_max = render_meshes_on_ax(ax, items, R_cam, draw_edges=True, backface_cull=True, edge_lw=0.38)

    # Draw dashed assembly-direction guide vectors
    for p_start, p_end in scene.guide_vectors:
        u0 = (R_cam @ p_start)[:2]
        u1 = (R_cam @ p_end)[:2]
        ax.plot([u0[0], u1[0]], [u0[1], u1[1]], ls=(0, (5, 3)), color="#DC2626", lw=1.15, alpha=0.82, zorder=85)
        # Arrowhead near midpoint & ends showing slide axis
        mid = 0.5 * (u0 + u1)
        d = u1 - u0
        if np.linalg.norm(d) > 10:
            ax.annotate("", xy=u1, xytext=u1 - d * 0.08,
                        arrowprops=dict(arrowstyle="-|>", color="#DC2626", lw=1.2, mutation_scale=10), zorder=86)

    # Set limits with generous room for perimeter callouts, keeping full axes frame size!
    span = uv_max - uv_min
    pad_x = max(span[0] * 0.24, 24.0)
    pad_y = max(span[1] * 0.14, 16.0)
    ax.set_xlim(uv_min[0] - pad_x, uv_max[0] + pad_x)
    ax.set_ylim(uv_min[1] - pad_y, uv_max[1] + pad_y)
    ax.set_aspect("equal", adjustable="datalim")

    place_callouts(ax, anchors, uv_min, uv_max, pad_frac=0.25)
    draw_triad(ax, R_cam, pos=(0.065, 0.90))
    ax.text(0.985, 0.025, "Dashed red lines = coaxial insertion / assembly vectors",
            transform=ax.transAxes, ha="right", va="bottom", fontsize=7.0,
            color="#991B1B", style="italic",
            bbox=dict(boxstyle="round,pad=0.2", facecolor="white", edgecolor="#FCA5A5", alpha=0.9))

    # Right Color-Coded Parts Legend Card
    ax_leg = fig.add_axes([0.722, 0.025, 0.263, 0.865], facecolor="#FFFFFF")
    ax_leg.set_xlim(0, 1)
    ax_leg.set_ylim(0, 1)
    ax_leg.set_xticks([])
    ax_leg.set_yticks([])
    for sp in ax_leg.spines.values():
        sp.set_edgecolor("#CBD5E1")
        sp.set_linewidth(1.0)

    # Legend header
    ax_leg.add_patch(Rectangle((0, 0.925), 1.0, 0.075, facecolor="#E2E8F0", edgecolor="none"))
    ax_leg.text(0.04, 0.962, f"PARTS LEGEND  ({len(scene.parts)} ITEMS)",
                fontsize=8.6, fontweight="bold", color="#1E293B", va="center")

    n = len(scene.parts)
    y_top = 0.895
    y_bot = 0.075
    step = min((y_top - y_bot) / max(n, 1), 0.076)
    fs = 7.4 if n <= 11 else (6.7 if n <= 14 else 6.1)

    for i, p in enumerate(scene.parts):
        yc = y_top - i * step - step * 0.35
        if i % 2 == 1:
            ax_leg.add_patch(Rectangle((0.015, yc - step * 0.45), 0.97, step * 0.90,
                                       facecolor="#F8FAFC", edgecolor="none"))
        ax_leg.text(0.085, yc, f"{p.num}", ha="center", va="center",
                    fontsize=fs, fontweight="bold", color="white",
                    bbox=dict(boxstyle="circle,pad=0.24", facecolor=p.color, edgecolor="#0F172A", lw=0.7))
        tag = "[COTS]" if p.is_cots else f"[{p.code}]"
        tag_col = "#64748B" if p.is_cots else "#1B365D"
        ax_leg.text(0.165, yc, p.name, ha="left", va="center", fontsize=fs,
                    color="#0F172A", fontweight="bold" if not p.is_cots else "normal")
        ax_leg.text(0.975, yc, tag, ha="right", va="center", fontsize=fs - 0.7,
                    color=tag_col, fontweight="bold")

    # Footer note inside legend
    ax_leg.add_patch(Rectangle((0, 0.0), 1.0, 0.055, facecolor="#F1F5F9", edgecolor="none"))
    ax_leg.text(0.50, 0.028, "Exact STL Meshes (Orientation-Corrected)\n+ Parametric COTS Proxies (mm)",
                ha="center", va="center", fontsize=6.4, color="#475569")

    out_path = os.path.join(OUT_DIR, f"fig{idx_num:02d}_{scene.key}_exploded.png")
    fig.savefig(out_path, dpi=300)
    plt.close(fig)
    return out_path


def render_assembled_figure(scene: AssemblyScene, idx_num: int) -> str:
    fig = plt.figure(figsize=(11.4, 5.6), dpi=300, facecolor="white")

    # Top Navy Title Banner
    banner = fig.add_axes([0.015, 0.900, 0.97, 0.084])
    banner.set_axis_off()
    banner.add_patch(FancyBboxPatch((0, 0), 1, 1, boxstyle="round,pad=0.01,rounding_size=0.02",
                                    facecolor="#1B365D", edgecolor="none", transform=banner.transAxes))
    banner.text(0.018, 0.64, f"ASSEMBLED SEATING & CRITICAL CLEARANCES  —  {scene.key}",
                color="white", fontsize=11.3, fontweight="bold", va="center", transform=banner.transAxes)
    banner.text(0.018, 0.24, f"Left: Final Assembled 3D Isometric  |  Right: {scene.sec_title}",
                color="#CBD5E1", fontsize=7.6, va="center", transform=banner.transAxes)
    banner.text(0.985, 0.50, f"FIG {idx_num}B", color="#38BDF8", fontsize=10.5, fontweight="bold",
                ha="right", va="center", transform=banner.transAxes)

    # Panel 1 (Left): Assembled 3D Isometric
    ax1 = fig.add_axes([0.015, 0.025, 0.475, 0.855], facecolor="#F8FAFC")
    for sp in ax1.spines.values():
        sp.set_edgecolor("#CBD5E1"); sp.set_linewidth(1.0)
    ax1.set_xticks([]); ax1.set_yticks([])

    R_iso = camera_matrix(scene.asm_elev, scene.asm_azim)
    iso_items = [(p.mesh, p.color, 1.0) for p in scene.parts]
    uv1_min, uv1_max = render_meshes_on_ax(ax1, iso_items, R_iso, draw_edges=True, backface_cull=True, edge_lw=0.38)
    s1 = uv1_max - uv1_min
    ax1.set_xlim(uv1_min[0] - max(s1[0] * 0.15, 14), uv1_max[0] + max(s1[0] * 0.22, 18))
    ax1.set_ylim(uv1_min[1] - max(s1[1] * 0.14, 14), uv1_max[1] + max(s1[1] * 0.18, 16))
    ax1.set_aspect("equal", adjustable="datalim")
    draw_triad(ax1, R_iso)
    if scene.key == "AR4_MK5_MAIN":
        draw_joint_axes_master(ax1, R_iso, is_ortho_xz=False)
    ax1.text(0.02, 0.975, "ASSEMBLED 3D ISOMETRIC VIEW", transform=ax1.transAxes,
             ha="left", va="top", fontsize=8.0, fontweight="bold", color="#1E293B",
             bbox=dict(boxstyle="round,pad=0.22", facecolor="white", edgecolor="#CBD5E1", alpha=0.92))

    # Panel 2 (Right): Orthographic Side / Top / Cutaway Section View
    ax2 = fig.add_axes([0.505, 0.025, 0.480, 0.855], facecolor="#F8FAFC")
    for sp in ax2.spines.values():
        sp.set_edgecolor("#CBD5E1"); sp.set_linewidth(1.0)
    ax2.set_xticks([]); ax2.set_yticks([])

    R_sec = ortho_camera(scene.sec_view)
    sec_items = []
    is_cut = scene.cut_plane is not None
    for p in scene.parts:
        m_use = clip_mesh_halfspace(p.mesh, scene.cut_plane[0], scene.cut_plane[1]) if is_cut else p.mesh
        sec_items.append((m_use, p.color, 1.0))

    uv2_min, uv2_max = render_meshes_on_ax(
        ax2, sec_items, R_sec, draw_edges=True,
        backface_cull=(not is_cut), edge_lw=0.36
    )

    # Expand bounds to include all dimension callout points cleanly!
    all_pts = [uv2_min, uv2_max]
    for c in scene.dim_callouts:
        all_pts.append(np.array(c["p1"], dtype=float))
        all_pts.append(np.array(c["p2"], dtype=float))
    all_pts = np.vstack(all_pts)
    bmin, bmax = all_pts.min(axis=0), all_pts.max(axis=0)
    s2 = bmax - bmin
    ax2.set_xlim(bmin[0] - max(s2[0] * 0.30, 38), bmax[0] + max(s2[0] * 0.28, 34))
    ax2.set_ylim(bmin[1] - max(s2[1] * 0.20, 24), bmax[1] + max(s2[1] * 0.26, 28))
    ax2.set_aspect("equal", adjustable="datalim")

    draw_dim_callouts(ax2, scene.dim_callouts)
    if scene.key == "AR4_MK5_MAIN":
        draw_joint_axes_master(ax2, R_sec, is_ortho_xz=True)
    draw_triad(ax2, R_sec)

    ax2.text(0.02, 0.975, scene.sec_title.upper(), transform=ax2.transAxes,
             ha="left", va="top", fontsize=7.6, fontweight="bold", color="#1E293B",
             bbox=dict(boxstyle="round,pad=0.22", facecolor="white", edgecolor="#CBD5E1", alpha=0.92))

    out_path = os.path.join(OUT_DIR, f"fig{idx_num:02d}_{scene.key}_assembled.png")
    fig.savefig(out_path, dpi=300)
    plt.close(fig)
    return out_path


def render_master_tree_diagram() -> str:
    """Page 1 Visual CATIA V5 Product Tree & 6-DOF Kinematic Architecture Diagram."""
    fig, ax = plt.subplots(figsize=(11.4, 4.9), dpi=300, facecolor="white")
    ax.set_xlim(0, 100)
    ax.set_ylim(0, 48)
    ax.set_axis_off()

    # Header bar
    ax.add_patch(FancyBboxPatch((0.5, 42.5), 99, 5.0, boxstyle="round,pad=0.2,rounding_size=0.8",
                                facecolor="#1B365D", edgecolor="none"))
    ax.text(2.2, 45.0, "AR4_MK5_MAIN.CATProduct  —  MASTER CATIA V5 RIGID SUB-ASSEMBLY TREE & 6-DOF KINEMATIC CHAIN",
            color="white", fontsize=10.2, fontweight="bold", va="center")

    # Root box
    ax.add_patch(FancyBboxPatch((26, 35.8), 48, 4.6, boxstyle="round,pad=0.2,rounding_size=0.7",
                                facecolor="#0F172A", edgecolor="#F59E0B", lw=1.6))
    ax.text(50, 38.6, "AR4_MK5_MAIN.CATProduct", color="white", fontsize=9.2, fontweight="bold", ha="center", va="center")
    ax.text(50, 36.8, "Master Skeleton (Zero-Pose q1..q6 = 0°)  |  6 Revolute Joint Mates",
            color="#FDE68A", fontsize=6.6, ha="center", va="center")

    nodes = [
        ("00_BASE_FIXED", "#264653", "FIXED (Anchor)", "Parts #01, #02, #05\n2×#32009, J1 EG10\nXL 15T (11 mm)", "J1 Revolute\n±170° | d1=169.77"),
        ("01_LINK1_TURRET", "#2A9D8F", "LINK 1 (Yaw)", "Parts #03, #04, #06, #10\n60T XL, 2×#30206\nSpacers 1&2, J2 YGS50", "J2 Revolute\n-42°..+90° | a1=64.20"),
        ("02_LINK2_UPPER_ARM", "#3A6EA5", "LINK 2 (Pitch)", "Parts #07, #08, #09, #11\nBrg Cover, #30204, #05\nJ3 EG50, HTD-20 Long", "J3 Revolute\n-89°..+52° | a2=305.00"),
        ("03_LINK3_ELBOW", "#D97706", "LINK 3 (Elbow)", "Parts #12, #13, #14, #16\nAXK3552, Ø8×50, HTD-S\n2×B1616, 4mm, ST-M3, J4", "J4 Revolute\n±165° | Roll Axis"),
        ("04_LINK4_FOREARM", "#E76F51", "LINK 4 (Roll)", "Parts #15, #17..#23\nJ4 Hub, J5 Linear, 688Z\nRods, POM, HK1612, #30203", "J5 Revolute\n±105° | d4=222.59"),
        ("05_LINK5_WRIST_PITCH", "#7B5EA7", "LINK 5 (Pitch)", "Parts #24, #25\nThrust Stack\nXL 15T Smooth, J6 EGS20", "J6 Revolute\n±155° | d6=41.00"),
        ("06_LINK6_TOOL_FLANGE", "#D64550", "LINK 6 (Tool)", "Part #26 Gripper Mnt\n3×3×12 Drive Key\nTool Flange Interface", ""),
    ]

    xs = np.linspace(1.2, 86.2, 7)
    bw = 12.6
    for i, (name, col, role, contents, joint_lbl) in enumerate(nodes):
        x = xs[i]
        cx = x + bw / 2.0
        # Trunk connector line from root
        ax.plot([50, 50], [35.8, 33.4], color="#64748B", lw=1.1)
        ax.plot([xs[0] + bw / 2, xs[-1] + bw / 2], [33.4, 33.4], color="#64748B", lw=1.1)
        ax.plot([cx, cx], [33.4, 31.2], color="#64748B", lw=1.1)

        # Sub-assembly card
        ax.add_patch(FancyBboxPatch((x, 12.0), bw, 19.2, boxstyle="round,pad=0.15,rounding_size=0.6",
                                    facecolor="#F8FAFC", edgecolor=col, lw=1.5))
        ax.add_patch(FancyBboxPatch((x, 26.8), bw, 4.4, boxstyle="round,pad=0.15,rounding_size=0.5",
                                    facecolor=col, edgecolor="none"))
        ax.text(cx, 29.6, f"CH {i+1}", color="#FEF08A", fontsize=6.6, fontweight="bold", ha="center", va="center")
        ax.text(cx, 27.9, name.replace("_", "\n", 1) if len(name) > 16 else name,
                color="white", fontsize=6.0, fontweight="bold", ha="center", va="center", linespacing=1.05)

        ax.text(cx, 24.8, role, color=col, fontsize=6.8, fontweight="bold", ha="center", va="center")
        ax.plot([x + 1.0, x + bw - 1.0], [23.4, 23.4], color="#CBD5E1", lw=0.7)
        ax.text(cx, 17.8, contents, color="#1E293B", fontsize=5.35, ha="center", va="center", linespacing=1.38)

        # Kinematic chain joint arrow to next link below cards
        if joint_lbl:
            x_next = xs[i + 1] + bw / 2.0
            ax.annotate("", xy=(x_next - 1.0, 6.2), xytext=(cx + 1.0, 6.2),
                        arrowprops=dict(arrowstyle="-|>", color="#1B365D", lw=1.5, mutation_scale=11))
            ax.plot([cx, cx], [12.0, 6.2], color=col, lw=1.1, ls=":")
            ax.plot([x_next, x_next], [12.0, 6.2], color=nodes[i + 1][1], lw=1.1, ls=":")
            midx = 0.5 * (cx + x_next)
            ax.text(midx, 3.0, joint_lbl, ha="center", va="center", fontsize=6.0, fontweight="bold",
                    color="#0F172A",
                    bbox=dict(boxstyle="round,pad=0.25", facecolor="#FEF3C7", edgecolor="#D97706", lw=0.8))

    out_path = os.path.join(OUT_DIR, "fig00_master_tree.png")
    fig.savefig(out_path, dpi=300, bbox_inches="tight", pad_inches=0.08)
    plt.close(fig)
    return out_path


def render_all():
    print("Rendering Master Tree Diagram...")
    p0 = render_master_tree_diagram()
    print("  OK:", p0)
    for i, builder in enumerate(ALL_BUILDERS, start=1):
        sc = builder()
        print(f"Rendering Ch {i}: {sc.key} ({len(sc.parts)} parts)...")
        pe = render_exploded_figure(sc, i)
        pa = render_assembled_figure(sc, i)
        print("  OK:", os.path.basename(pe), "|", os.path.basename(pa))


if __name__ == "__main__":
    render_all()
