import tkinter as tk
from tkinter import filedialog, messagebox, ttk
import laspy
import numpy as np
import threading
import subprocess
import os
import glob
import re

try:
    from lazrs import LazrsError  # type: ignore[import-untyped]
except ImportError:
    LazrsError = None

try:
    import ezdxf
    HAS_EZDXF = True
except ImportError:
    HAS_EZDXF = False


# ---------------------------------------------------------------------------
# DXF helpers
# ---------------------------------------------------------------------------

def apply_ucs_transform(pts, offset_x, offset_y, rotation_deg):
    """
    Transform DXF local-UCS coordinates to world coordinates.
    1. Rotate by rotation_deg (CCW) around the local origin.
    2. Translate by (offset_x, offset_y).
    All three default to 0 → no-op.
    """
    if rotation_deg != 0.0:
        theta = np.radians(rotation_deg)
        cos_t, sin_t = np.cos(theta), np.sin(theta)
        x_rot = pts[:, 0] * cos_t - pts[:, 1] * sin_t
        y_rot = pts[:, 0] * sin_t + pts[:, 1] * cos_t
        pts = np.column_stack((x_rot, y_rot))
    if offset_x != 0.0 or offset_y != 0.0:
        pts = pts + np.array([offset_x, offset_y])
    return pts


def get_all_polylines_from_dxf(dxf_path):
    """
    Return a list of dicts, one per polyline found in modelspace.
    Each dict has: vertices (np array Nx2), layer, arc_length, n_vertices, entity_type
    """
    if not HAS_EZDXF:
        raise ImportError("ezdxf required.  pip install ezdxf")

    doc = ezdxf.readfile(dxf_path)  # type: ignore[attr-defined]
    msp = doc.modelspace()
    results = []

    for entity in msp:
        pts = []
        layer = getattr(entity.dxf, "layer", "0")
        etype = entity.dxftype()

        if etype == "LWPOLYLINE":
            pts = [(p[0], p[1]) for p in entity.get_points()]  # type: ignore[union-attr]
        elif etype == "POLYLINE":
            pts = [(v.dxf.location.x, v.dxf.location.y) for v in entity.vertices]  # type: ignore[union-attr]

        if len(pts) >= 2:
            arr = np.array(pts, dtype=np.float64)
            d = np.diff(arr, axis=0)
            arc_len = float(np.sum(np.hypot(d[:, 0], d[:, 1])))
            results.append({
                "vertices":   arr,
                "layer":      layer,
                "arc_length": arc_len,
                "n_vertices": len(pts),
                "etype":      etype,
            })

    return results


# ---------------------------------------------------------------------------
# Centerline geometry
# ---------------------------------------------------------------------------

def build_parameterization(centerline):
    """Arc-length param, removing duplicate consecutive vertices."""
    keep = np.ones(len(centerline), dtype=bool)
    for i in range(1, len(centerline)):
        if np.hypot(*(centerline[i] - centerline[i - 1])) < 1e-9:
            keep[i] = False
    pts = centerline[keep]
    diffs = np.diff(pts, axis=0)
    seg_len = np.hypot(diffs[:, 0], diffs[:, 1])
    cumlen = np.concatenate([[0.0], np.cumsum(seg_len)])
    return pts, diffs, seg_len, cumlen


def generate_chainage_grid(centerline, chainage_spacing, cross_width, cross_spacing):
    """
    Grid points perpendicular to centerline. +offset = left of travel.

    Tangent direction is smoothed at each vertex by averaging the incoming and
    outgoing segment tangents, then linearly interpolated along each segment.
    This prevents abrupt perpendicular-direction jumps at bends/corners.
    """
    pts, diffs, seg_len, cumlen = build_parameterization(centerline)
    total_length = cumlen[-1]
    n_pts = len(pts)

    # Unit tangent for each segment
    seg_tan = diffs / seg_len[:, np.newaxis]          # (n_segs, 2)

    # Smoothed tangent at each vertex = normalised average of adjacent segments
    vtx_tan = np.zeros((n_pts, 2))
    vtx_tan[0]  = seg_tan[0]
    vtx_tan[-1] = seg_tan[-1]
    for i in range(1, n_pts - 1):
        avg = seg_tan[i - 1] + seg_tan[i]
        norm = np.hypot(avg[0], avg[1])
        vtx_tan[i] = avg / norm if norm > 1e-12 else seg_tan[i]

    chainages = np.arange(0.0, total_length + chainage_spacing * 0.5, chainage_spacing)
    chainages = chainages[chainages <= total_length + 1e-6]

    n_steps = int(np.ceil(cross_width / cross_spacing))
    offsets = np.linspace(-n_steps * cross_spacing, n_steps * cross_spacing, 2 * n_steps + 1)
    offsets = offsets[np.abs(offsets) <= cross_width + 1e-9]

    all_x, all_y, all_ch, all_off = [], [], [], []
    for ch in chainages:
        idx = int(np.clip(np.searchsorted(cumlen, ch, side="right") - 1, 0, len(pts) - 2))
        t = (ch - cumlen[idx]) / seg_len[idx] if seg_len[idx] > 1e-12 else 0.0

        # Centreline position
        cx = pts[idx, 0] + t * diffs[idx, 0]
        cy = pts[idx, 1] + t * diffs[idx, 1]

        # Interpolate tangent between the two vertex tangents of this segment,
        # then re-normalise so the perpendicular is always unit-length
        tx_raw = (1.0 - t) * vtx_tan[idx, 0] + t * vtx_tan[idx + 1, 0]
        ty_raw = (1.0 - t) * vtx_tan[idx, 1] + t * vtx_tan[idx + 1, 1]
        norm = np.hypot(tx_raw, ty_raw)
        if norm > 1e-12:
            tx, ty = tx_raw / norm, ty_raw / norm
        else:
            tx, ty = seg_tan[idx]

        px, py = -ty, tx          # perpendicular: 90° CCW from tangent

        for off in offsets:
            all_x.append(cx + off * px)
            all_y.append(cy + off * py)
            all_ch.append(ch)
            all_off.append(off)

    return np.array(all_x), np.array(all_y), np.array(all_ch), np.array(all_off)


def generate_angle_grid(points_x, points_y, grid_size, angle_deg):
    """Axis-aligned grid rotated by angle_deg (from in-memory points)."""
    theta_rad = np.radians(angle_deg)
    cos_t, sin_t = np.cos(-theta_rad), np.sin(-theta_rad)
    x_rot = points_x * cos_t - points_y * sin_t
    y_rot = points_x * sin_t + points_y * cos_t
    return generate_angle_grid_from_extent(
        x_rot.min(), x_rot.max(), y_rot.min(), y_rot.max(), grid_size, angle_deg)


def generate_angle_grid_from_extent(u_min, u_max, v_min, v_max, grid_size, angle_deg):
    """Rotated grid covering the given extent (in the rotated frame)."""
    theta_rad = np.radians(angle_deg)
    u_start = np.floor(u_min / grid_size) * grid_size
    u_end   = np.ceil(u_max  / grid_size) * grid_size
    v_start = np.floor(v_min / grid_size) * grid_size
    v_end   = np.ceil(v_max  / grid_size) * grid_size

    n_est = ((u_end - u_start) / grid_size) * ((v_end - v_start) / grid_size)
    if n_est > 50_000_000:
        raise ValueError(f"Grid too large (~{int(n_est):,} pts). Increase grid size.")

    gu, gv = np.meshgrid(
        np.arange(u_start, u_end + grid_size, grid_size),
        np.arange(v_start, v_end + grid_size, grid_size),
    )
    gu, gv = gu.flatten(), gv.flatten()
    cos_inv, sin_inv = np.cos(theta_rad), np.sin(theta_rad)
    return gu * cos_inv - gv * sin_inv, gu * sin_inv + gv * cos_inv


# ---------------------------------------------------------------------------
# LAZ reading helper
# ---------------------------------------------------------------------------

# Points are streamed in chunks of this size.  Peak RAM is roughly
# (grid size x 40 bytes) + (CHUNK_SIZE x ~150 bytes), independent of cloud size.
CHUNK_SIZE = 1_000_000


def _is_lazrs_error(e):
    return (LazrsError is not None and isinstance(e, LazrsError)) or \
           "failed to fill whole buffer" in str(e)


def iter_laz_chunks(laz_path, selected_classes, chunk_size=CHUNK_SIZE, with_class=False):
    """
    Yield (x, y, z, n_done, n_total) per chunk, never holding the whole file.
    With with_class=True the tuple is (x, y, z, classification, n_done, n_total).
    Truncated LAZ files (lazrs buffer error) keep whatever was read so far.
    """
    with laspy.open(laz_path) as f:
        total = f.header.point_count
        done = 0
        it = f.chunk_iterator(chunk_size)
        while True:
            try:
                chunk = next(it)
            except StopIteration:
                break
            except Exception as e:
                if _is_lazrs_error(e) and done > 0:
                    break
                raise
            done += len(chunk)
            # laspy returns scaled *views*; convert to plain ndarrays right away
            # (indexing a view misbehaves on very small chunks).
            cx = np.asarray(chunk.x); cy = np.asarray(chunk.y); cz = np.asarray(chunk.z)
            cc = np.asarray(chunk.classification)
            if selected_classes is not None:
                mask = np.isin(cc, selected_classes)
                if not mask.any():
                    yield (None,) * (4 if with_class else 3) + (done, total)
                    continue
                cx, cy, cz, cc = cx[mask], cy[mask], cz[mask], cc[mask]
            if with_class:
                yield cx, cy, cz, cc, done, total
            else:
                yield cx, cy, cz, done, total


def laz_header_extents(laz_files):
    """[(xmin, ymin, xmax, ymax, n_points)] per file, read from headers only."""
    out = []
    for p in laz_files:
        with laspy.open(p) as f:
            h = f.header
            out.append((float(h.mins[0]), float(h.mins[1]),
                        float(h.maxs[0]), float(h.maxs[1]), int(h.point_count)))
    return out


_FP_OFF = 1 << 30


def _footprint_keys(u, v, cell):
    fx = np.floor(u / cell).astype(np.int64) + _FP_OFF
    fy = np.floor(v / cell).astype(np.int64) + _FP_OFF
    return fx * (1 << 31) + fy


def footprint_mask(grid_x, grid_y, cells, cell, angle_deg, max_hole_area=2500.0):
    """
    True for grid points inside the data footprint (rotated frame).  Enclosed
    holes up to max_hole_area (m^2) are filled, so small gaps (buildings, ponds)
    stay in and show up later as Flag=0 points.  Larger enclosed empty regions
    (e.g. the middle of a ring of tiles) and the outside are clipped.
    """
    from scipy.ndimage import binary_fill_holes, label  # type: ignore[import-untyped]
    theta = np.radians(angle_deg)
    c, s_ = np.cos(-theta), np.sin(-theta)
    u = grid_x * c - grid_y * s_
    v = grid_x * s_ + grid_y * c
    cx = cells // (1 << 31); cy = cells % (1 << 31)
    x0, y0 = int(cx.min()) - 1, int(cy.min()) - 1
    raster = np.zeros((int(cx.max()) - x0 + 2, int(cy.max()) - y0 + 2), dtype=bool)
    raster[cx - x0, cy - y0] = True
    holes = binary_fill_holes(raster) & ~raster
    lab, n_h = label(holes)
    if n_h:
        areas = np.bincount(lab.ravel())[1:] * (cell * cell)
        small = np.concatenate(([False], areas <= max_hole_area))
        raster = raster | small[lab]
    gk = _footprint_keys(u, v, cell)
    gx_i = gk // (1 << 31) - x0; gy_i = gk % (1 << 31) - y0
    ok = (gx_i >= 0) & (gx_i < raster.shape[0]) & (gy_i >= 0) & (gy_i < raster.shape[1])
    out = np.zeros(len(grid_x), dtype=bool)
    out[ok] = raster[gx_i[ok], gy_i[ok]]
    return out


def scan_rotated_extent(laz_files, selected_classes, angle_deg,
                        progress_callback, base_pct, range_pct,
                        footprint_cell=None):
    """
    One streaming pass returning (u_min, u_max, v_min, v_max, n_points, cells):
    the extent of the (class-filtered) points in the rotated grid frame, and
    (if footprint_cell is given) the sorted keys of the footprint_cell-sized
    cells that contain cloud points (None otherwise).
    """
    cells = np.zeros(0, dtype=np.int64)
    theta = np.radians(angle_deg)
    c, s_ = np.cos(-theta), np.sin(-theta)
    u0 = v0 = np.inf
    u1 = v1 = -np.inf
    n = 0
    n_files = len(laz_files)
    for fi, path in enumerate(laz_files):
        for x, y, _z, done, total in iter_laz_chunks(path, selected_classes):
            if total > 0:
                pct = base_pct + int((fi + done / total) / n_files * range_pct)
                progress_callback(
                    f"Scanning extent {fi+1}/{n_files} {os.path.basename(path)}: "
                    f"{int(done/total*100)}%", pct)
            if x is None or len(x) == 0:
                continue
            u = x * c - y * s_
            v = x * s_ + y * c
            u0 = min(u0, float(u.min())); u1 = max(u1, float(u.max()))
            v0 = min(v0, float(v.min())); v1 = max(v1, float(v.max()))
            n += len(x)
            if footprint_cell:
                st = max(1, len(u) // 100_000)   # subsample: footprint only
                cells = np.union1d(cells, np.unique(
                    _footprint_keys(u[::st], v[::st], footprint_cell)))
    if n == 0:
        raise ValueError("No points found with the selected classifications.")
    return u0, u1, v0, v1, n, (cells if footprint_cell else None)


def stream_nearest_z(laz_files, qx, qy, max_dist, selected_classes,
                     progress_callback, base_pct, range_pct,
                     fallback_classes=None, return_flag=False):
    """
    Nearest-neighbour elevation lookup that never loads the cloud.

    For each query (qx, qy) returns the Z of the nearest LAZ point within
    max_dist (identical result to a global KD-tree query).  The cloud is
    streamed in chunks; per chunk only points near some query are kept, and a
    small KD-tree of those is queried by the nearby grid points only.

    Returns (z, found, n_points_read, n_tiles_skipped); z is 0.0 where
    nothing lay within max_dist.

    fallback_classes: where no point of selected_classes lies within max_dist,
    use the nearest point of these classes instead (same single pass).
    return_flag=True appends a per-query flag array as a 5th item:
    1 = primary classes, 2 = fallback classes, 0 = no data.
    """
    from scipy.spatial import cKDTree  # type: ignore[import-untyped]

    qx = np.ascontiguousarray(qx, dtype=np.float64)
    qy = np.ascontiguousarray(qy, dtype=np.float64)
    nq = len(qx)
    best_d = np.full(nq, np.inf)
    best_z = np.zeros(nq)
    use_fb = fallback_classes is not None and selected_classes is not None
    if use_fb:
        primary = np.asarray(selected_classes)
        fb_only = np.setdiff1d(np.asarray(fallback_classes), primary)
        read_classes = np.union1d(primary, fb_only)
        fb_d = np.full(nq, np.inf)
        fb_z = np.zeros(nq)
    else:
        read_classes = selected_classes

    def _ret(z, flag, n_read, n_skipped):
        found = flag > 0
        z[~found] = 0.0
        if return_flag:
            return z, found, n_read, n_skipped, flag
        return z, found, n_read, n_skipped

    if nq == 0:
        return _ret(best_z, np.zeros(0, dtype=np.int8), 0, 0)

    # Coarse raster over the query extent.  Cell >= max_dist so a one-cell
    # dilation always covers the search radius; capped at ~4M cells.
    qx0, qx1 = float(qx.min()), float(qx.max())
    qy0, qy1 = float(qy.min()), float(qy.max())
    cell = max(float(max_dist), max(qx1 - qx0, qy1 - qy0) / 2000.0, 1e-6)
    nx = int((qx1 - qx0) / cell) + 3
    ny = int((qy1 - qy0) / cell) + 3

    def cell_ids(x, y):
        ix = ((x - qx0) / cell).astype(np.int64) + 1
        iy = ((y - qy0) / cell).astype(np.int64) + 1
        return ix, iy

    qix, qiy = cell_ids(qx, qy)
    qcell = qiy * nx + qix
    # CSR layout: queries sorted by cell so a chunk can fetch candidates cheaply
    order = np.argsort(qcell, kind="stable")
    counts = np.bincount(qcell, minlength=nx * ny)
    starts = np.concatenate(([0], np.cumsum(counts)))
    del qix, qiy

    def dilate(occ2d):
        out = occ2d.copy()
        out[1:, :] |= occ2d[:-1, :]; out[:-1, :] |= occ2d[1:, :]
        t = out.copy()
        out[:, 1:] |= t[:, :-1]; out[:, :-1] |= t[:, 1:]
        return out

    q_occ = np.zeros(nx * ny, dtype=bool)
    q_occ[counts > 0] = True
    q_occ_d = dilate(q_occ.reshape(ny, nx)).ravel()   # cells where cloud points matter
    del q_occ

    # Tiles whose header extent cannot reach any query are skipped unread.
    ext = laz_header_extents(laz_files)
    use = []
    for path, (a0, b0, a1, b1, npts) in zip(laz_files, ext):
        if a1 < qx0 - max_dist or a0 > qx1 + max_dist or \
           b1 < qy0 - max_dist or b0 > qy1 + max_dist:
            continue
        use.append((path, max(npts, 1)))
    n_skipped = len(laz_files) - len(use)
    if not use:
        return _ret(best_z, np.zeros(nq, dtype=np.int8), 0, n_skipped)

    total_w = float(sum(w for _, w in use))
    w_done = 0.0
    n_read = 0
    bound = float(np.nextafter(max_dist, np.inf))

    def update(x, y, z, bd, bz):
        # 1. drop cloud points that are nowhere near a query
        ix, iy = cell_ids(x, y)
        inside = (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
        if not inside.any():
            return
        ix = ix[inside]; iy = iy[inside]
        cid = iy * nx + ix
        keep = q_occ_d[cid]
        if not keep.any():
            return
        kx = x[inside][keep]; ky = y[inside][keep]; kz = z[inside][keep]
        cid = cid[keep]

        # 2. queries in cells next to any surviving point
        occ = np.zeros(nx * ny, dtype=bool)
        occ[cid] = True
        cells = np.flatnonzero(dilate(occ.reshape(ny, nx)).ravel() & (counts > 0))
        if len(cells) == 0:
            return
        s0 = starts[cells]; n_ = counts[cells]
        tot = int(n_.sum())
        offs = np.repeat(s0 - np.concatenate(([0], np.cumsum(n_)[:-1])), n_)
        cand = order[offs + np.arange(tot)]

        # 3. nearest chunk point for those queries
        tree = cKDTree(np.column_stack((kx, ky)))
        d, i = tree.query(np.column_stack((qx[cand], qy[cand])), k=1,
                          distance_upper_bound=bound)
        hit = np.isfinite(d) & (d < bd[cand])
        if hit.any():
            ci = cand[hit]
            bd[ci] = d[hit]
            bz[ci] = kz[i[hit]]

    for path, w in use:
        for item in iter_laz_chunks(path, read_classes, with_class=use_fb):
            x, y, z = item[0], item[1], item[2]
            cls = item[3] if use_fb else None
            done, total = item[-2], item[-1]
            if total > 0:
                frac = (w_done + w * min(done / total, 1.0)) / total_w
                progress_callback(
                    f"  {os.path.basename(path)}: {int(done/total*100)}%",
                    base_pct + int(frac * range_pct))
            if x is None:
                continue
            n_read += len(x)
            if use_fb:
                pm = np.isin(cls, primary)
                if pm.any():
                    update(x[pm], y[pm], z[pm], best_d, best_z)
                fm = ~pm
                if fm.any():
                    update(x[fm], y[fm], z[fm], fb_d, fb_z)
            else:
                update(x, y, z, best_d, best_z)
        w_done += w

    flag = (best_d <= max_dist).astype(np.int8)
    if use_fb:
        use_f = (flag == 0) & (fb_d <= max_dist)
        best_z[use_f] = fb_z[use_f]
        flag[use_f] = 2
    return _ret(best_z, flag, n_read, n_skipped)


# CSV number formats by column count; the last column is always Flag
# (1 = elevation from the selected classes, 2 = from fallback classes,
#  0 = no data within max_dist, Z written as 0).
_CSV_FMT = {
    4: ["%.3f", "%.3f", "%.3f", "%d"],
    6: ["%.3f", "%.3f", "%.3f", "%.3f", "%.3f", "%d"],
}


# ---------------------------------------------------------------------------
# Core processing — single centerline (unchanged from v0.9)
# ---------------------------------------------------------------------------

def process(
    laz_files,
    grid_mode,           # "angle" | "dxf"
    grid_size, angle_deg,
    centerline_pts,      # np array Nx2, already resolved (None if angle mode)
    chainage_spacing, cross_width, cross_spacing,
    max_dist, selected_classes,
    output_path,
    out_dxf_path,        # None or str — optional DXF of grid points
    progress_callback, finish_callback,
    clip_footprint=True,     # angle mode: drop grid points outside the data footprint
    footprint_cell=10.0,     # footprint resolution (m); holes smaller than this stay in
    fallback_classes=None,   # e.g. [11, 1]: used only where no selected-class point is in range
    footprint_max_hole_area=2500.0,  # m^2: larger enclosed empty regions are clipped too
):
    try:
        n_tiles = len(laz_files)
        n_clipped = 0

        # Low-memory pipeline: the point cloud is never held in RAM.  The grid
        # is built first (angle mode needs one cheap extent pass), then the
        # cloud is streamed in chunks to assign elevations.
        if grid_mode == "angle":
            progress_callback("Scanning point-cloud extent...", 0)
            # Footprint/extent come from ALL classes: it is where the survey has
            # data, so roads/buildings inside it become Flag=0 points, not clipped.
            u0, u1, v0, v1, n_scan, fp_cells = scan_rotated_extent(
                laz_files, None if clip_footprint else selected_classes,
                angle_deg, progress_callback, 0, 20,
                footprint_cell=footprint_cell if clip_footprint else None
            )
            progress_callback(f"Generating angle grid (angle={angle_deg}°, cell={grid_size}m)...", 22)
            grid_x, grid_y = generate_angle_grid_from_extent(
                u0, u1, v0, v1, grid_size, angle_deg
            )
            if clip_footprint:
                inside = footprint_mask(grid_x, grid_y, fp_cells, footprint_cell, angle_deg,
                                       footprint_max_hole_area)
                n_clipped = int(np.sum(~inside))
                grid_x, grid_y = grid_x[inside], grid_y[inside]
                if len(grid_x) == 0:
                    raise ValueError("No grid points fall inside the data footprint.")
            grid_ch = grid_off = np.zeros(len(grid_x))
            extra_cols = False
            total_length = 0.0
            n_sections = 0
            progress_callback(
                f"Grid: {len(grid_x):,} points ({n_clipped:,} outside footprint clipped)", 25)

        else:  # dxf
            progress_callback("Generating chainage grid from centreline...", 2)
            _, _, _, cumlen = build_parameterization(centerline_pts)
            total_length = cumlen[-1]
            n_sections = int(total_length / chainage_spacing) + 1

            grid_x, grid_y, grid_ch, grid_off = generate_chainage_grid(
                centerline_pts, chainage_spacing, cross_width, cross_spacing
            )
            extra_cols = True

            if len(grid_x) > 10_000_000:
                raise ValueError(
                    f"Grid too large ({len(grid_x):,} pts). "
                    "Increase chainage spacing or reduce cross-section size."
                )
            progress_callback(f"Grid: {len(grid_x):,} points", 5)

            # ── Bounding-box overlap check (LAZ headers only) ─────────────────
            ext = laz_header_extents(laz_files)
            laz_xmin = min(e[0] for e in ext); laz_xmax = max(e[2] for e in ext)
            laz_ymin = min(e[1] for e in ext); laz_ymax = max(e[3] for e in ext)
            gx_min, gx_max = grid_x.min(), grid_x.max()
            gy_min, gy_max = grid_y.min(), grid_y.max()
            x_ok = gx_min <= laz_xmax and gx_max >= laz_xmin
            y_ok = gy_min <= laz_ymax and gy_max >= laz_ymin
            if not (x_ok and y_ok):
                raise ValueError(
                    "Coordinate mismatch: the DXF centreline and LAZ data are in different "
                    "coordinate systems (they do not overlap).\n\n"
                    f"DXF grid extent:  X [{gx_min:.1f} – {gx_max:.1f}]  "
                    f"Y [{gy_min:.1f} – {gy_max:.1f}]\n"
                    f"LAZ data extent:  X [{laz_xmin:.1f} – {laz_xmax:.1f}]  "
                    f"Y [{laz_ymin:.1f} – {laz_ymax:.1f}]\n\n"
                    "If the DXF was drawn in a local UCS, enter the world-coordinate "
                    "offset in the 'DXF Local UCS → World Transform' fields:\n"
                    f"  Offset X ≈ {laz_xmin:.1f} − {gx_min:.1f} = "
                    f"{laz_xmin - gx_min:.1f}\n"
                    f"  Offset Y ≈ {laz_ymin:.1f} − {gy_min:.1f} = "
                    f"{laz_ymin - gy_min:.1f}"
                )

        # ── Stream the cloud, assign nearest elevation ────────────────────────
        progress_callback(f"Streaming {n_tiles} LAZ/LAS file(s) (low-memory mode)...", 28)
        grid_z, found, n_read, n_skipped, flag = stream_nearest_z(
            laz_files, grid_x, grid_y, max_dist, selected_classes,
            progress_callback, 28, 47,
            fallback_classes=fallback_classes, return_flag=True
        )
        n_fallback = int(np.sum(flag == 2))
        if n_read == 0 and n_skipped < n_tiles:
            raise ValueError("No points found with the selected classifications.")
        mask_far = ~found
        n_zero = int(np.sum(mask_far))

        if n_zero == len(grid_z):
            progress_callback(
                "WARNING: ALL grid points are beyond max_dist — check max_dist value "
                "or verify the correct polyline is selected.", 75
            )
        else:
            progress_callback(
                f"{n_zero:,} grid points set to Z=0 (>{max_dist} m from data).", 75
            )

        # ── Write CSV ─────────────────────────────────────────────────────────
        progress_callback("Writing output CSV...", 80)
        if extra_cols:
            header = "X,Y,Z,Chainage,Offset,Flag"
            data = np.column_stack((grid_x, grid_y, grid_z, grid_ch, grid_off, flag))
        else:
            header = "X,Y,Z,Flag"
            data = np.column_stack((grid_x, grid_y, grid_z, flag))

        total_rows = len(data)
        with open(output_path, "w", newline="") as f_out:
            f_out.write(header + "\n")
            wc = 100_000
            for i in range(0, total_rows, wc):
                chunk = data[i:i+wc]
                np.savetxt(f_out, chunk, delimiter=",", fmt=_CSV_FMT[data.shape[1]])
                done = i + len(chunk)
                progress_callback(
                    f"Writing CSV... {int(done/total_rows*100)}%",
                    80 + int(done/total_rows*15),
                )

        # ── Write DXF (grid points) ───────────────────────────────────────────
        if out_dxf_path:
            progress_callback("Writing grid points DXF...", 95)
            write_points_dxf(out_dxf_path, grid_x, grid_y, grid_z, nodata_mask=mask_far,
                             fallback_mask=(flag == 2))

        if grid_mode == "angle":
            detail = f"Rotation angle : {angle_deg}°\nGrid cell size : {grid_size} m\n"
        else:
            detail = (
                f"Centreline length  : {total_length:.1f} m\n"
                f"Cross-sections     : {n_sections}\n"
            )

        saved_msg = f"CSV:  {output_path}"
        if out_dxf_path:
            saved_msg += f"\nDXF:  {out_dxf_path}"

        finish_callback(
            True,
            f"Grid generated successfully!\n\n"
            f"LAZ tiles read   : {n_tiles - n_skipped} (of {n_tiles})\n"
            f"LAZ points used  : {n_read:,}\n"
            + detail +
            f"Clipped (outside footprint): {n_clipped:,}\n"
            f"Fallback-class (Flag=2)    : {n_fallback:,}\n"
            f"Grid points      : {total_rows:,}\n"
            f"Zero-elev points : {n_zero:,}\n\n"
            f"Saved to:\n{saved_msg}",
        )

    except Exception as e:
        import traceback
        traceback.print_exc()
        finish_callback(False, f"An error occurred:\n{str(e)}")


# ---------------------------------------------------------------------------
# Layer-grouped processing — reads LAZ once, one output file per layer
# ---------------------------------------------------------------------------

def process_layer_groups(
    laz_files,
    layer_groups,        # list of dicts: {layer, centerlines:[{name,vertices}], out_csv, out_dxf}
    chainage_spacing, cross_width, cross_spacing,
    max_dist, selected_classes,
    progress_callback, finish_callback,
):
    """
    Reads LAZ and builds the KD-tree once, then for each layer group combines
    all its centrelines into a single CSV (and optional DXF).
    """
    try:
        n_tiles = len(laz_files)
        n_groups = len(layer_groups)

        # Low-memory pipeline: build every grid first, then stream the cloud
        # ONCE for all layers together (the cloud is never held in RAM).
        ext = laz_header_extents(laz_files)
        laz_xmin = min(e[0] for e in ext); laz_xmax = max(e[2] for e in ext)
        laz_ymin = min(e[1] for e in ext); laz_ymax = max(e[3] for e in ext)

        progress_callback("Generating chainage grids...", 2)
        prepared = []        # per group: {"cls":[...], "cl_lines":[...]}
        all_qx, all_qy = [], []
        cursor = 0
        for group in layer_groups:
            gparts, cl_lines = [], []
            for cl in group["centerlines"]:
                cl_name = cl["name"]
                pts = cl["vertices"]
                try:
                    _, _, _, cumlen = build_parameterization(pts)
                    total_length = cumlen[-1]
                    gx, gy, gch, goff = generate_chainage_grid(
                        pts, chainage_spacing, cross_width, cross_spacing
                    )
                    if len(gx) > 10_000_000:
                        cl_lines.append(f"    {cl_name}: SKIPPED — grid too large")
                        continue
                    x_ok = gx.min() <= laz_xmax and gx.max() >= laz_xmin
                    y_ok = gy.min() <= laz_ymax and gy.max() >= laz_ymin
                    if not (x_ok and y_ok):
                        cl_lines.append(f"    {cl_name}: SKIPPED — no overlap with LAZ extent")
                        continue
                    gparts.append({"name": cl_name, "gx": gx, "gy": gy, "gch": gch,
                                   "goff": goff, "length": total_length,
                                   "lo": cursor, "hi": cursor + len(gx)})
                    all_qx.append(gx); all_qy.append(gy)
                    cursor += len(gx)
                except Exception as e:
                    cl_lines.append(f"    {cl_name}: ERROR — {e}")
            prepared.append({"parts": gparts, "cl_lines": cl_lines})

        if cursor == 0:
            raise ValueError("No output files were written — no centreline overlaps the LAZ data.")

        progress_callback(f"Streaming {n_tiles} LAZ/LAS file(s) (low-memory mode)...", 5)
        qz, qfound, n_read, n_skipped = stream_nearest_z(
            laz_files, np.concatenate(all_qx), np.concatenate(all_qy),
            max_dist, selected_classes, progress_callback, 5, 75
        )
        del all_qx, all_qy
        if n_read == 0:
            raise ValueError("No points found with the selected classifications.")
        progress_callback("Elevations assigned. Writing outputs...", 82)

        saved_files = []
        summary_lines = []
        per_group_pct = max(1, int(15 / n_groups))

        for gi, group in enumerate(layer_groups):
            layer_name = group["layer"]
            centerlines = group["centerlines"]
            out_csv = group["out_csv"]
            out_dxf = group["out_dxf"]
            base_pct = 82 + gi * per_group_pct
            prep = prepared[gi]
            cl_lines = prep["cl_lines"]

            gx_parts, gy_parts, gz_parts = [], [], []
            gch_parts, goff_parts, gfl_parts = [], [], []
            for part in prep["parts"]:
                gz = qz[part["lo"]:part["hi"]]
                n_zero_cl = int(np.sum(~qfound[part["lo"]:part["hi"]]))
                gx_parts.append(part["gx"]); gy_parts.append(part["gy"])
                gz_parts.append(gz)
                gch_parts.append(part["gch"]); goff_parts.append(part["goff"])
                gfl_parts.append(qfound[part["lo"]:part["hi"]])
                cl_lines.append(
                    f"    {part['name']}: {len(part['gx']):,} pts, "
                    f"{part['length']:.1f} m, {n_zero_cl:,} zero-elev"
                )

            if not gx_parts:
                summary_lines.append(f"  Layer '{layer_name}': SKIPPED — all centrelines failed")
                summary_lines.extend(cl_lines)
                continue

            # Combine all centrelines for this layer into one file
            gx_all  = np.concatenate(gx_parts)
            gy_all  = np.concatenate(gy_parts)
            gz_all  = np.concatenate(gz_parts)
            gch_all = np.concatenate(gch_parts)
            goff_all = np.concatenate(goff_parts)
            gfl_all = np.concatenate(gfl_parts)
            n_zero_total = int(np.sum(gz_all == 0.0))

            progress_callback(
                f"Layer '{layer_name}': writing {len(gx_all):,} pts → {os.path.basename(out_csv)}",
                base_pct + max(1, per_group_pct // 2),
            )

            with open(out_csv, "w", newline="") as f_out:
                f_out.write("X,Y,Z,Chainage,Offset,Flag\n")
                np.savetxt(
                    f_out,
                    np.column_stack((gx_all, gy_all, gz_all, gch_all, goff_all, gfl_all)),
                    delimiter=",", fmt=_CSV_FMT[6],
                )
            saved_files.append(out_csv)

            if out_dxf:
                write_points_dxf(out_dxf, gx_all, gy_all, gz_all, nodata_mask=~gfl_all)
                saved_files.append(out_dxf)

            summary_lines.append(
                f"  Layer '{layer_name}': {len(centerlines)} centreline(s), "
                f"{len(gx_all):,} total pts, {n_zero_total:,} zero-elev\n"
                f"    → {out_csv}"
            )
            summary_lines.extend(cl_lines)

        if not saved_files:
            raise ValueError(
                "No output files were written — all layer groups were skipped.\n"
                + "\n".join(summary_lines)
            )

        finish_callback(
            True,
            f"Complete!  {n_groups} layer group(s) processed.\n\n"
            f"LAZ tiles      : {n_tiles - n_skipped} read (of {n_tiles})\n"
            f"LAZ points used: {n_read:,}\n\n"
            "Results:\n" + "\n".join(summary_lines),
        )

    except Exception as e:
        import traceback
        traceback.print_exc()
        finish_callback(False, f"An error occurred:\n{str(e)}")


# ---------------------------------------------------------------------------
# DXF point elevation update helpers
# ---------------------------------------------------------------------------

def read_dxf_points(dxf_path):
    """
    Read all POINT entities from a DXF file.
    Returns an (N, 3) array of (x, y, z_original).
    """
    if not HAS_EZDXF:
        raise ImportError("ezdxf required.  pip install ezdxf")
    doc = ezdxf.readfile(dxf_path)  # type: ignore[attr-defined]
    msp = doc.modelspace()
    pts = []
    for entity in msp:
        if entity.dxftype() == "POINT":
            loc = entity.dxf.location
            pts.append([loc.x, loc.y, loc.z])
    if not pts:
        raise ValueError(
            "No POINT entities found in the DXF file.\n"
            "Make sure the file contains POINT (not INSERT or BLOCK) entities."
        )
    return np.array(pts, dtype=np.float64)


def write_dxf_with_updated_z(input_dxf_path, output_dxf_path, new_z_values):
    """
    Read input DXF, update each POINT entity's Z with the corresponding value
    from new_z_values (same order as read_dxf_points), and save to output path.
    """
    doc = ezdxf.readfile(input_dxf_path)  # type: ignore[attr-defined]
    msp = doc.modelspace()
    idx = 0
    for entity in msp:
        if entity.dxftype() == "POINT" and idx < len(new_z_values):
            loc = entity.dxf.location
            entity.dxf.location = (loc.x, loc.y, float(new_z_values[idx]))
            idx += 1
    doc.saveas(output_dxf_path)


def process_update_elevations(
    laz_files,
    dxf_points_path,
    max_dist, selected_classes,
    out_xyz,   # output CSV path or None
    out_dxf,   # output DXF path or None
    progress_callback, finish_callback,
):
    try:
        n_tiles = len(laz_files)

        # ── Read DXF points ───────────────────────────────────────────────────
        progress_callback("Reading POINT entities from DXF...", 0)
        dxf_pts = read_dxf_points(dxf_points_path)
        n_pts = len(dxf_pts)
        progress_callback(f"Found {n_pts:,} POINT entities in DXF.", 5)

        # ── Stream LAZ tiles (low-memory: cloud never held in RAM) ────────────
        progress_callback(f"Streaming {n_tiles} LAZ/LAS file(s) (low-memory mode)...", 8)
        new_z, found, n_read, n_skipped = stream_nearest_z(
            laz_files, dxf_pts[:, 0], dxf_pts[:, 1], max_dist, selected_classes,
            progress_callback, 8, 62
        )
        if n_read == 0 and n_skipped < n_tiles:
            raise ValueError("No LAZ points found with the selected classifications.")
        mask_far = ~found
        n_zero = int(np.sum(mask_far))
        progress_callback(
            f"{n_zero:,} points set to Z=0 (>{max_dist} m from LAZ data).", 72
        )

        # ── Write XYZ CSV ─────────────────────────────────────────────────────
        if out_xyz:
            progress_callback("Writing XYZ CSV...", 78)
            data = np.column_stack((dxf_pts[:, 0], dxf_pts[:, 1], new_z, found))
            with open(out_xyz, "w", newline="") as f:
                f.write("X,Y,Z,Flag\n")
                np.savetxt(f, data, delimiter=",", fmt=_CSV_FMT[4])
            progress_callback("XYZ CSV written.", 88)

        # ── Write updated DXF ─────────────────────────────────────────────────
        if out_dxf:
            progress_callback("Writing updated DXF...", 90)
            write_dxf_with_updated_z(dxf_points_path, out_dxf, new_z)
            progress_callback("Updated DXF written.", 98)

        outputs = []
        if out_xyz: outputs.append(f"XYZ CSV : {out_xyz}")
        if out_dxf: outputs.append(f"DXF     : {out_dxf}")

        finish_callback(
            True,
            f"Elevation update complete!\n\n"
            f"POINT entities updated : {n_pts:,}\n"
            f"LAZ tiles read         : {n_tiles - n_skipped} (of {n_tiles})\n"
            f"LAZ points used        : {n_read:,}\n"
            f"Zero-elevation points  : {n_zero:,}\n\n"
            + "\n".join(outputs),
        )

    except Exception as e:
        import traceback
        traceback.print_exc()
        finish_callback(False, f"An error occurred:\n{str(e)}")


# ---------------------------------------------------------------------------
# Grid DXF export helper
# ---------------------------------------------------------------------------

ZERO_LAYER = "ZERO_HEIGHT"


def write_points_dxf(output_path, x_arr, y_arr, z_arr, layer="GRID_POINTS",
                     nodata_mask=None, zero_layer=ZERO_LAYER,
                     fallback_mask=None, fallback_layer="FALLBACK_Z"):
    """POINT entities; points with no elevation (Z=0 / nodata_mask) go to zero_layer."""
    if not HAS_EZDXF:
        raise ImportError("ezdxf required.  pip install ezdxf")
    if nodata_mask is None:
        nodata_mask = np.asarray(z_arr) == 0.0
    doc = ezdxf.new(dxfversion="R2010")  # type: ignore[attr-defined]
    doc.layers.add(layer, color=7)
    doc.layers.add(zero_layer, color=1)      # red
    if fallback_mask is None:
        fallback_mask = np.zeros(len(z_arr), dtype=bool)
    else:
        doc.layers.add(fallback_layer, color=30)   # orange
    msp = doc.modelspace()
    for x, y, z, nd, fb in zip(x_arr, y_arr, z_arr, nodata_mask, fallback_mask):
        lyr = zero_layer if nd else (fallback_layer if fb else layer)
        msp.add_point((float(x), float(y), float(z)), dxfattribs={"layer": lyr})
    doc.saveas(output_path)


# ---------------------------------------------------------------------------
# Hybrid DTM helpers
# ---------------------------------------------------------------------------

def detect_csv_columns(csv_path):
    """
    Inspect the first non-empty line of a CSV and return (col_x, col_y, col_z, has_header).
    Tries header-name matching first, then falls back to guessing from value magnitudes.
    Returns (col_x, col_y, col_z) as 0-based column indices.
    """
    _X_NAMES = {"x", "easting", "east", "e", "lon", "longitude", "long"}
    _Y_NAMES = {"y", "northing", "north", "n", "lat", "latitude"}
    _Z_NAMES = {"z", "rl", "elev", "elevation", "height", "h", "level", "reduced level"}

    with open(csv_path, newline="") as f:
        lines = [l.strip().rstrip(",") for l in f if l.strip().rstrip(",")]

    if not lines:
        return 1, 2, 3  # safe default

    first = [p.strip() for p in lines[0].split(",")]

    # Try header matching
    lower = [h.lower() for h in first]
    col_x = col_y = col_z = None
    for i, h in enumerate(lower):
        if h in _X_NAMES and col_x is None:
            col_x = i
        elif h in _Y_NAMES and col_y is None:
            col_y = i
        elif h in _Z_NAMES and col_z is None:
            col_z = i

    if col_x is not None and col_y is not None and col_z is not None:
        return col_x, col_y, col_z

    # No header — guess from value magnitudes using first data row
    data_line = lines[0]
    try:
        float(first[0])  # numeric → no header
    except ValueError:
        data_line = lines[1] if len(lines) > 1 else lines[0]

    vals = []
    for p in data_line.split(","):
        try:
            vals.append(float(p.strip()))
        except ValueError:
            vals.append(None)

    numeric = [(i, v) for i, v in enumerate(vals) if v is not None]
    if len(numeric) >= 3:
        by_mag = sorted(numeric, key=lambda iv: abs(iv[1]))
        z_idx = by_mag[0][0]
        xy = sorted([iv[0] for iv in by_mag[1:3]])
        return xy[0], xy[1], z_idx

    return 1, 2, 3  # fallback


def read_survey_csv(csv_path, col_x=None, col_y=None, col_z=None):
    """
    Read ground survey CSV with flexible column order.
    col_x/col_y/col_z are 0-based column indices; if None they are auto-detected.
    Returns (N, 3) float64 array of [X, Y, Z].
    """
    if col_x is None or col_y is None or col_z is None:
        col_x, col_y, col_z = detect_csv_columns(csv_path)

    need = max(col_x, col_y, col_z) + 1
    pts = []
    with open(csv_path, newline="") as f:
        for line in f:
            line = line.strip().rstrip(",")
            if not line:
                continue
            parts = [p.strip() for p in line.split(",")]
            if len(parts) < need:
                continue
            try:
                x = float(parts[col_x])
                y = float(parts[col_y])
                z = float(parts[col_z])
                pts.append([x, y, z])
            except ValueError:
                continue  # skip header rows or bad lines
    if not pts:
        raise ValueError(
            "No valid survey points found in CSV.\n"
            f"Tried columns X={col_x}, Y={col_y}, Z={col_z} (0-based).\n"
            "Check the Column Mapping in the Hybrid DTM panel."
        )
    return np.array(pts, dtype=np.float64)


def points_in_polygon(pts, polygon):
    """
    Vectorised ray-casting point-in-polygon test.
    pts     : (N, 2)  –  query points
    polygon : (M, 2)  –  boundary vertices (open or closed)
    Returns boolean (N,) array.
    """
    x, y = pts[:, 0], pts[:, 1]
    inside = np.zeros(len(pts), dtype=bool)
    n = len(polygon)
    j = n - 1
    for i in range(n):
        xi, yi = polygon[i, 0], polygon[i, 1]
        xj, yj = polygon[j, 0], polygon[j, 1]
        dy = yj - yi
        dy_safe = np.where(np.abs(dy) > 1e-12, dy, 1e-12)
        cond = ((yi > y) != (yj > y)) & (
            x < (xj - xi) * (y - yi) / dy_safe + xi
        )
        inside ^= cond
        j = i
    return inside


def generate_boundary_grid(boundary_poly, spacing):
    """
    Regular XY grid at `spacing` metres, clipped to boundary_poly.
    Returns (N, 2) array.
    """
    xs, ys = boundary_poly[:, 0], boundary_poly[:, 1]
    gx = np.arange(xs.min(), xs.max() + spacing * 0.5, spacing)
    gy = np.arange(ys.min(), ys.max() + spacing * 0.5, spacing)
    GX, GY = np.meshgrid(gx, gy)
    all_pts = np.column_stack((GX.ravel(), GY.ravel()))
    return all_pts[points_in_polygon(all_pts, boundary_poly)]


def write_landxml(output_path, x_arr, y_arr, z_arr, grid_spacing,
                  surface_name="Ground_Surface"):
    """
    Write a TIN surface to LandXML 1.2 using scipy Delaunay triangulation.
    Triangle edges longer than 2.5 × grid_spacing are filtered as boundary artefacts.
    LandXML P elements use Northing Easting Elevation order.
    """
    import datetime
    from scipy.spatial import Delaunay

    pts2d = np.column_stack((x_arr, y_arr))
    tri = Delaunay(pts2d)
    max_edge = grid_spacing * 2.5

    good = []
    for s in tri.simplices:
        p0, p1, p2 = pts2d[s[0]], pts2d[s[1]], pts2d[s[2]]
        if (np.hypot(*(p0 - p1)) <= max_edge and
                np.hypot(*(p1 - p2)) <= max_edge and
                np.hypot(*(p2 - p0)) <= max_edge):
            good.append(s)

    today = datetime.date.today().isoformat()
    lines = [
        '<?xml version="1.0" encoding="UTF-8"?>',
        f'<LandXML xmlns="http://www.landxml.org/schema/LandXML-1.2" '
        f'version="1.2" date="{today}" time="00:00:00">',
        "  <Surfaces>",
        f'    <Surface name="{surface_name}">',
        '      <Definition surfType="TIN">',
        "        <Pnts>",
    ]
    for i, (x, y, z) in enumerate(zip(x_arr, y_arr, z_arr), start=1):
        lines.append(f'          <P id="{i}">{y:.3f} {x:.3f} {z:.3f}</P>')
    lines += ["        </Pnts>", "        <Faces>"]
    for s in good:
        lines.append(f"          <F>{s[0]+1} {s[1]+1} {s[2]+1}</F>")
    lines += [
        "        </Faces>",
        "      </Definition>",
        "    </Surface>",
        "  </Surfaces>",
        "</LandXML>",
    ]
    with open(output_path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines))


def write_dxf_tin_mesh(output_path, x_arr, y_arr, z_arr, grid_spacing,
                       layer="DTM_SURFACE"):
    """
    Write a Delaunay TIN as 3DFACE entities in DXF.
    Edges longer than 2.5 × grid_spacing are filtered to remove boundary artefacts.
    """
    if not HAS_EZDXF:
        raise ImportError("ezdxf required.  pip install ezdxf")
    from scipy.spatial import Delaunay

    pts2d = np.column_stack((x_arr, y_arr))
    tri = Delaunay(pts2d)
    max_edge = grid_spacing * 2.5

    doc = ezdxf.new(dxfversion="R2010")  # type: ignore[attr-defined]
    msp = doc.modelspace()

    for s in tri.simplices:
        p0, p1, p2 = pts2d[s[0]], pts2d[s[1]], pts2d[s[2]]
        if (np.hypot(*(p0 - p1)) > max_edge or
                np.hypot(*(p1 - p2)) > max_edge or
                np.hypot(*(p2 - p0)) > max_edge):
            continue
        v0 = (float(x_arr[s[0]]), float(y_arr[s[0]]), float(z_arr[s[0]]))
        v1 = (float(x_arr[s[1]]), float(y_arr[s[1]]), float(z_arr[s[1]]))
        v2 = (float(x_arr[s[2]]), float(y_arr[s[2]]), float(z_arr[s[2]]))
        msp.add_3dface([v0, v1, v2, v2], dxfattribs={"layer": layer})

    doc.saveas(output_path)


def process_hybrid_dtm(
    laz_files,
    boundary_poly,      # (M, 2) array — closed boundary polygon
    csv_pts,            # (N, 3) array — ground survey [X, Y, Z]
    grid_spacing,
    csv_radius,         # use CSV elevation when nearest survey pt <= this distance
    laz_min_radius,     # max distance to nearest LAZ point; beyond this → Z=0
    selected_classes,
    out_csv, out_dxf_pts, out_landxml, out_dxf_mesh,
    progress_callback, finish_callback,
):
    try:
        from scipy.spatial import cKDTree  # type: ignore[import-untyped]

        # ── Generate grid within boundary ────────────────────────────────────
        progress_callback("Generating grid within boundary polygon...", 3)
        grid_pts = generate_boundary_grid(boundary_poly, grid_spacing)
        n_grid = len(grid_pts)
        if n_grid == 0:
            raise ValueError(
                "No grid points generated inside the boundary. "
                "Check that the correct polyline is selected and it forms a closed polygon."
            )
        progress_callback(f"Grid: {n_grid:,} points within boundary", 8)

        n_tiles = len(laz_files)

        # ── CSV elevation assignment ──────────────────────────────────────────
        progress_callback(
            f"Assigning elevations  "
            f"(CSV: {len(csv_pts):,} survey pts, "
            f"radius: {csv_radius} m)...", 44
        )
        csv_tree = cKDTree(csv_pts[:, :2])
        csv_dists, csv_idxs = csv_tree.query(grid_pts, k=1)
        use_csv = csv_dists <= csv_radius
        n_csv = int(np.sum(use_csv))
        progress_callback(
            f"CSV covers {n_csv:,} / {n_grid:,} grid points", 48
        )

        grid_z      = np.zeros(n_grid)
        grid_source = np.zeros(n_grid, dtype=np.int8)  # 0=LAZ, 1=CSV
        grid_z[use_csv]      = csv_pts[csv_idxs[use_csv], 2]
        grid_source[use_csv] = 1

        # ── LAZ minimum-Z assignment ──────────────────────────────────────────
        laz_mask = ~use_csv
        n_laz_pts = int(np.sum(laz_mask))
        n_zero = 0

        if n_laz_pts > 0:
            progress_callback(
                f"Finding nearest LAZ Z for {n_laz_pts:,} grid points "
                f"(max gap: {laz_min_radius} m)...", 50
            )
            query_pts = grid_pts[laz_mask]
            laz_z_vals, laz_found, n_read, _skipped = stream_nearest_z(
                laz_files, query_pts[:, 0], query_pts[:, 1], laz_min_radius,
                selected_classes, progress_callback, 50, 28
            )
            if n_read == 0 and _skipped < n_tiles:
                raise ValueError("No LAZ points found with the selected classifications.")
            too_far = ~laz_found
            n_zero = int(np.sum(too_far))
            progress_callback(f"Nearest-Z assigned ({n_zero:,} pts beyond max gap)", 78)
            grid_z[laz_mask] = laz_z_vals

        grid_x = grid_pts[:, 0]
        grid_y = grid_pts[:, 1]
        progress_callback(
            f"Elevations assigned. "
            f"{n_zero:,} pts have Z=0 (no LAZ within {laz_min_radius} m).", 80
        )

        # ── Write outputs ─────────────────────────────────────────────────────
        saved = []

        if out_csv:
            progress_callback("Writing XYZ CSV...", 82)
            data = np.column_stack((grid_x, grid_y, grid_z, grid_source))
            with open(out_csv, "w", newline="") as f:
                f.write("X,Y,Z,Source\n")  # Source: 1=CSV survey, 0=LAZ nearest
                np.savetxt(f, data, delimiter=",", fmt=["%.3f", "%.3f", "%.3f", "%d"])
            saved.append(f"XYZ CSV:   {out_csv}")

        if out_dxf_pts:
            progress_callback("Writing DXF POINT entities...", 86)
            write_points_dxf(out_dxf_pts, grid_x, grid_y, grid_z,
                             layer="DTM_POINTS")
            saved.append(f"DXF pts:   {out_dxf_pts}")

        if out_landxml:
            progress_callback(
                f"Building Delaunay TIN for LandXML ({n_grid:,} pts)...", 89
            )
            write_landxml(out_landxml, grid_x, grid_y, grid_z, grid_spacing)
            saved.append(f"LandXML:   {out_landxml}")

        if out_dxf_mesh:
            progress_callback(
                f"Building Delaunay TIN for DXF mesh ({n_grid:,} pts)...", 94
            )
            write_dxf_tin_mesh(out_dxf_mesh, grid_x, grid_y, grid_z,
                               grid_spacing)
            saved.append(f"DXF mesh:  {out_dxf_mesh}")

        finish_callback(
            True,
            "Hybrid DTM generated successfully!\n\n"
            f"Boundary grid points  : {n_grid:,}\n"
            f"CSV survey coverage   : {n_csv:,} pts\n"
            f"LAZ min-Z coverage    : {n_laz_pts:,} pts\n"
            f"Z=0 (no LAZ data)     : {n_zero:,} pts\n\n"
            "Saved:\n" + "\n".join(saved),
        )

    except Exception as e:
        import traceback
        traceback.print_exc()
        finish_callback(False, f"An error occurred:\n{str(e)}")


# GUI
# ---------------------------------------------------------------------------

CLASS_NAMES = {
    0: "Never Classified", 1: "Unclassified", 2: "Ground",
    3: "Low Vegetation",   4: "Medium Vegetation", 5: "High Vegetation",
    6: "Building",         7: "Low Point",  9: "Water", 12: "Overlap",
}


def find_laz_files(folder):
    return sorted(
        glob.glob(os.path.join(folder, "*.laz")) +
        glob.glob(os.path.join(folder, "*.las"))
    )


class LazGridGenerator:
    def __init__(self, root):
        self.root = root
        self.root.title("LAZ Grid Generator v1.2 (low-memory)")
        self.root.geometry("820x940")
        self.root.resizable(False, True)

        # LAZ state
        self.laz_mode    = tk.StringVar(value="single")
        self.laz_display = tk.StringVar()
        self._laz_files  = []

        # Grid method state
        self.grid_mode = tk.StringVar(value="dxf")

        # Angle-mode params
        self.grid_size = tk.DoubleVar(value=1.0)
        self.angle     = tk.DoubleVar(value=0.0)
        self.clip_footprint = tk.BooleanVar(value=True)
        self.shutdown_when_done = tk.BooleanVar(value=False)

        # DXF-mode state
        self.dxf_display    = tk.StringVar()
        self._dxf_polylines = []          # list of dicts from get_all_polylines_from_dxf
        self._poly_check_vars = []        # list of BooleanVar, one per polyline

        # DXF-mode params
        self.chainage_spacing = tk.DoubleVar(value=5.0)
        self.cross_width      = tk.DoubleVar(value=10.0)
        self.cross_spacing    = tk.DoubleVar(value=1.0)

        # DXF UCS transform (local → world)
        self.dxf_offset_x  = tk.DoubleVar(value=0.0)
        self.dxf_offset_y  = tk.DoubleVar(value=0.0)
        self.dxf_rotation  = tk.DoubleVar(value=0.0)

        # Elevation-update mode
        self.elev_dxf_path = tk.StringVar()
        self.elev_out_xyz  = tk.BooleanVar(value=True)
        self.elev_out_dxf  = tk.BooleanVar(value=True)

        # Grid output options
        self.grid_out_dxf = tk.BooleanVar(value=False)

        # Hybrid DTM mode state
        self.hybrid_bdy_display    = tk.StringVar()
        self._hybrid_bdy_polylines = []
        self._selected_bdy_poly    = tk.IntVar(value=-1)
        self.hybrid_csv_path       = tk.StringVar()
        self.hybrid_csv_col_x      = tk.IntVar(value=1)
        self.hybrid_csv_col_y      = tk.IntVar(value=2)
        self.hybrid_csv_col_z      = tk.IntVar(value=3)
        self.hybrid_grid_spacing   = tk.DoubleVar(value=0.5)
        self.hybrid_csv_radius     = tk.DoubleVar(value=5.0)
        self.hybrid_laz_radius     = tk.DoubleVar(value=0.5)
        self.hybrid_laz_pct        = tk.DoubleVar(value=10.0)
        self.hybrid_out_csv        = tk.BooleanVar(value=True)
        self.hybrid_out_dxf_pts    = tk.BooleanVar(value=False)
        self.hybrid_out_landxml    = tk.BooleanVar(value=True)
        self.hybrid_out_dxf_mesh   = tk.BooleanVar(value=False)

        # Shared
        self.max_dist         = tk.DoubleVar(value=2.0)
        self.status           = tk.StringVar(value="Ready")
        self.selected_classes = {}

        self._warn_no_ezdxf()
        self._build_ui()

    # ── Startup ───────────────────────────────────────────────────────────────

    def _warn_no_ezdxf(self):
        if not HAS_EZDXF:
            messagebox.showwarning(
                "Missing dependency",
                "ezdxf is not installed.\n\n"
                "DXF mode requires:  pip install ezdxf\n\n"
                "Angle-based mode works without it.",
            )

    # ── UI ────────────────────────────────────────────────────────────────────

    def _build_ui(self):
        # Fixed bottom bars
        bar = tk.Frame(self.root, bd=1, relief=tk.SUNKEN)
        bar.pack(side=tk.BOTTOM, fill=tk.X)
        tk.Label(bar, textvariable=self.status, anchor="w").pack(
            side=tk.LEFT, fill=tk.X, expand=True
        )
        self.progress = ttk.Progressbar(
            self.root, orient=tk.HORIZONTAL, length=100, mode="determinate"
        )
        self.progress.pack(side=tk.BOTTOM, fill=tk.X)

        main = tk.Frame(self.root, padx=10, pady=8)
        main.pack(side=tk.TOP, fill=tk.BOTH, expand=True)

        # ── 1. LAZ input ─────────────────────────────────────────────────────
        tk.Label(main, text="1. LAZ/LAS Input:", font=("Arial", 10, "bold")).pack(
            anchor="w", pady=(0, 3)
        )
        mr = tk.Frame(main)
        mr.pack(anchor="w", pady=(0, 3))
        tk.Radiobutton(mr, text="Single File", variable=self.laz_mode, value="single",
                        command=self._on_laz_mode_change).pack(side=tk.LEFT, padx=(0, 15))
        tk.Radiobutton(mr, text="Folder  (all .laz / .las tiles)",
                        variable=self.laz_mode, value="folder",
                        command=self._on_laz_mode_change).pack(side=tk.LEFT)

        laz_row = tk.Frame(main)
        laz_row.pack(fill=tk.X, pady=(0, 2))
        tk.Entry(laz_row, textvariable=self.laz_display, state="readonly").pack(
            side=tk.LEFT, fill=tk.X, expand=True
        )
        tk.Button(laz_row, text="Browse", command=self.load_laz).pack(side=tk.RIGHT, padx=5)

        self.laz_info_var = tk.StringVar()
        tk.Label(main, textvariable=self.laz_info_var, fg="grey").pack(
            anchor="w", pady=(0, 6)
        )

        # ── 2. Grid Method ───────────────────────────────────────────────────
        tk.Label(main, text="2. Grid Method:", font=("Arial", 10, "bold")).pack(
            anchor="w", pady=(0, 3)
        )
        gmr = tk.Frame(main)
        gmr.pack(anchor="w", pady=(0, 4))
        gmr_row1 = tk.Frame(gmr)
        gmr_row1.pack(anchor="w")
        tk.Radiobutton(gmr_row1, text="Angle-based  (no DXF required)",
                        variable=self.grid_mode, value="angle",
                        command=self._on_grid_mode_change).pack(side=tk.LEFT, padx=(0, 20))
        tk.Radiobutton(gmr_row1, text="DXF Centreline  (chainage)",
                        variable=self.grid_mode, value="dxf",
                        command=self._on_grid_mode_change).pack(side=tk.LEFT)
        gmr_row2 = tk.Frame(gmr)
        gmr_row2.pack(anchor="w", pady=(2, 0))
        tk.Radiobutton(gmr_row2, text="Update DXF Point Elevations",
                        variable=self.grid_mode, value="elev",
                        command=self._on_grid_mode_change).pack(side=tk.LEFT, padx=(0, 20))
        tk.Radiobutton(gmr_row2, text="Hybrid DTM  (boundary + survey CSV + LAZ)",
                        variable=self.grid_mode, value="hybrid",
                        command=self._on_grid_mode_change).pack(side=tk.LEFT)

        # Angle frame
        self.angle_frame = tk.LabelFrame(main, text="Angle-based Parameters", padx=8, pady=5)
        self._build_angle_params(self.angle_frame)

        # DXF frame
        self.dxf_frame = tk.LabelFrame(main, text="DXF Centreline Parameters", padx=8, pady=5)
        self._build_dxf_params(self.dxf_frame)

        # Elevation update frame
        self.elev_frame = tk.LabelFrame(main, text="Update DXF Point Elevations", padx=8, pady=5)
        self._build_elev_params(self.elev_frame)

        # Hybrid DTM frame
        self.hybrid_frame = tk.LabelFrame(main, text="Hybrid DTM Parameters", padx=8, pady=5)
        self._build_hybrid_params(self.hybrid_frame)

        # Shared max-dist row — keep a reference so pack ordering works
        self._shared_frame = tk.Frame(main)
        self._shared_frame.pack(fill=tk.X, pady=(4, 2))
        tk.Label(self._shared_frame, text="Max Distance (m):").pack(side=tk.LEFT)
        tk.Entry(self._shared_frame, textvariable=self.max_dist, width=10).pack(
            side=tk.LEFT, padx=8
        )
        tk.Label(self._shared_frame,
                  text="Grid points further than this from any LAZ point → Z=0",
                  fg="grey").pack(side=tk.LEFT)

        # DXF export checkbox (grid modes only)
        self._dxf_export_frame = tk.Frame(main)
        self._dxf_export_frame.pack(fill=tk.X, pady=(0, 6))
        tk.Checkbutton(
            self._dxf_export_frame,
            text="Also export DXF  (grid points as POINT entities)",
            variable=self.grid_out_dxf,
        ).pack(side=tk.LEFT)

        self._on_grid_mode_change()   # show correct param frame initially

        # ── 3. Classifications ───────────────────────────────────────────────
        tk.Label(main, text="3. Point Classifications:", font=("Arial", 10, "bold")).pack(
            anchor="w", pady=(0, 3)
        )
        tk.Label(main, text="Load LAZ input first to populate.", fg="grey").pack(
            anchor="w", pady=(0, 2)
        )
        cls_lf = tk.LabelFrame(main, text="Available Classes")
        cls_lf.pack(fill=tk.BOTH, expand=True, pady=(0, 6))

        self.cls_canvas = tk.Canvas(cls_lf, height=75)
        sb_cls = tk.Scrollbar(cls_lf, orient="vertical", command=self.cls_canvas.yview)
        self.scrollable_frame = tk.Frame(self.cls_canvas)
        self.scrollable_frame.bind(
            "<Configure>",
            lambda e: self.cls_canvas.configure(scrollregion=self.cls_canvas.bbox("all")),
        )
        self.cls_canvas.create_window((0, 0), window=self.scrollable_frame, anchor="nw")
        self.cls_canvas.configure(yscrollcommand=sb_cls.set)
        self.cls_canvas.pack(side="left", fill="both", expand=True)
        sb_cls.pack(side="right", fill="y")

        # ── Overnight option ─────────────────────────────────────────────────
        sd = tk.Frame(main)
        sd.pack(fill=tk.X, pady=(0, 4))
        tk.Checkbutton(
            sd, text="Shut down PC when finished",
            variable=self.shutdown_when_done,
        ).pack(side="left")
        tk.Label(
            sd,
            text="Forced shutdown, 60 s warning with a Cancel button. Only after a successful run; "
                 "other open apps are closed without saving.",
            fg="grey",
        ).pack(side="left", padx=6)

        # ── Generate ─────────────────────────────────────────────────────────
        self.generate_btn = tk.Button(
            main, text="GENERATE GRID CSV",
            command=self.start_generation,
            bg="#4CAF50", fg="white",
            font=("Arial", 11, "bold"), height=2,
            state=tk.DISABLED,
        )
        self.generate_btn.pack(fill=tk.X)

    # ── Parameter sub-frames ──────────────────────────────────────────────────

    def _build_angle_params(self, parent):
        for i, (lbl, var, hint) in enumerate([
            ("Grid Size (m):",        self.grid_size, "Size of each grid cell"),
            ("Rotation Angle (deg):", self.angle,     "Positive = CCW, Negative = CW"),
        ]):
            tk.Label(parent, text=lbl).grid(row=i, column=0, sticky="w", pady=2)
            tk.Entry(parent, textvariable=var, width=10).grid(row=i, column=1, padx=8, sticky="w")
            tk.Label(parent, text=hint, fg="grey").grid(row=i, column=2, padx=5, sticky="w")
        tk.Checkbutton(
            parent, text="Clip grid to data footprint",
            variable=self.clip_footprint,
        ).grid(row=2, column=0, columnspan=2, sticky="w", pady=2)
        tk.Label(
            parent,
            text="Drops grid points outside the survey area; small gaps (<2,500 m²) are kept as Z=0",
            fg="grey",
        ).grid(row=2, column=2, padx=5, sticky="w")

    def _build_dxf_params(self, parent):
        # DXF file row
        tk.Label(parent, text="DXF File:").grid(row=0, column=0, sticky="w", pady=2)
        dxf_ef = tk.Frame(parent)
        dxf_ef.grid(row=0, column=1, columnspan=2, sticky="ew", pady=2)
        tk.Entry(dxf_ef, textvariable=self.dxf_display, state="readonly", width=36).pack(
            side=tk.LEFT
        )
        tk.Button(dxf_ef, text="Browse", command=self.load_dxf).pack(side=tk.LEFT, padx=4)

        # Polyline picker label + selection buttons
        tk.Label(parent, text="Select\nPolylines:").grid(row=1, column=0, sticky="nw", pady=(4, 2))

        picker_frame = tk.Frame(parent)
        picker_frame.grid(row=1, column=1, columnspan=2, sticky="ew", pady=(4, 0))

        # Selection helper buttons
        btn_row = tk.Frame(picker_frame)
        btn_row.pack(anchor="w", fill=tk.X, pady=(0, 2))
        tk.Button(btn_row, text="All", width=5,
                  command=self._select_all_polys).pack(side=tk.LEFT, padx=(0, 3))
        tk.Button(btn_row, text="None", width=5,
                  command=self._select_no_polys).pack(side=tk.LEFT, padx=(0, 3))
        tk.Button(btn_row, text="By Layer", width=8,
                  command=self._select_polys_by_layer).pack(side=tk.LEFT, padx=(0, 3))
        self._layer_var = tk.StringVar()
        self._layer_menu = ttk.Combobox(
            btn_row, textvariable=self._layer_var,
            state="readonly", width=30,
        )
        self._layer_menu.pack(side=tk.LEFT, padx=(0, 3))

        # Scrollable checkbox list for polylines
        poly_lf = tk.Frame(picker_frame, relief=tk.SUNKEN, bd=1)
        poly_lf.pack(fill=tk.X)

        self.poly_canvas = tk.Canvas(poly_lf, height=100, bg="white")
        poly_sb = tk.Scrollbar(poly_lf, orient="vertical", command=self.poly_canvas.yview)
        self.poly_inner = tk.Frame(self.poly_canvas, bg="white")
        self.poly_inner.bind(
            "<Configure>",
            lambda e: self.poly_canvas.configure(scrollregion=self.poly_canvas.bbox("all")),
        )
        self.poly_canvas.create_window((0, 0), window=self.poly_inner, anchor="nw")
        self.poly_canvas.configure(yscrollcommand=poly_sb.set)
        self.poly_canvas.pack(side="left", fill="both", expand=True)
        poly_sb.pack(side="right", fill="y")

        self.poly_hint = tk.Label(
            self.poly_inner,
            text="  Load a DXF file to see available polylines.",
            fg="grey", bg="white",
        )
        self.poly_hint.pack(anchor="w", padx=4, pady=4)

        # Chainage / cross-section params
        for i, (lbl, var, hint) in enumerate([
            ("Chainage Spacing (m):",      self.chainage_spacing, "Along-centreline interval between cross-sections"),
            ("Cross-Section Width (m):",   self.cross_width,      "Half-width — extends ±this from centreline"),
            ("Cross-Section Spacing (m):", self.cross_spacing,    "Point spacing within each cross-section"),
        ], start=2):
            tk.Label(parent, text=lbl).grid(row=i, column=0, sticky="w", pady=2)
            tk.Entry(parent, textvariable=var, width=10).grid(row=i, column=1, padx=8, sticky="w")
            tk.Label(parent, text=hint, fg="grey").grid(row=i, column=2, padx=5, sticky="w")

        # UCS Transform separator
        sep = ttk.Separator(parent, orient="horizontal")
        sep.grid(row=5, column=0, columnspan=3, sticky="ew", pady=(8, 4))

        tk.Label(
            parent,
            text="DXF Local UCS → World Transform  (leave at 0 if DXF is already in world coords)",
            fg="#555555", font=("Arial", 8, "italic"),
        ).grid(row=6, column=0, columnspan=3, sticky="w", pady=(0, 4))

        for i, (lbl, var, hint) in enumerate([
            ("Offset X (m):",      self.dxf_offset_x, "Add to every DXF X coordinate"),
            ("Offset Y (m):",      self.dxf_offset_y, "Add to every DXF Y coordinate"),
            ("UCS Rotation (°):",  self.dxf_rotation, "CCW rotation of local UCS relative to world (applied before offset)"),
        ], start=7):
            tk.Label(parent, text=lbl).grid(row=i, column=0, sticky="w", pady=2)
            tk.Entry(parent, textvariable=var, width=14).grid(row=i, column=1, padx=8, sticky="w")
            tk.Label(parent, text=hint, fg="grey").grid(row=i, column=2, padx=5, sticky="w")

    def _build_elev_params(self, parent):
        tk.Label(parent, text="DXF Points File:").grid(row=0, column=0, sticky="w", pady=2)
        ef = tk.Frame(parent)
        ef.grid(row=0, column=1, columnspan=2, sticky="ew", pady=2)
        tk.Entry(ef, textvariable=self.elev_dxf_path, state="readonly", width=36).pack(side=tk.LEFT)
        tk.Button(ef, text="Browse", command=self._load_elev_dxf).pack(side=tk.LEFT, padx=4)

        tk.Label(
            parent,
            text="DXF file containing POINT entities at arbitrary Z — Z will be replaced from LAZ.",
            fg="grey", font=("Arial", 8, "italic"),
        ).grid(row=1, column=0, columnspan=3, sticky="w", pady=(0, 6))

        tk.Label(parent, text="Output:").grid(row=2, column=0, sticky="w", pady=2)
        out_frame = tk.Frame(parent)
        out_frame.grid(row=2, column=1, columnspan=2, sticky="w")
        tk.Checkbutton(out_frame, text="XYZ CSV", variable=self.elev_out_xyz).pack(
            side=tk.LEFT, padx=(0, 15)
        )
        tk.Checkbutton(out_frame, text="Updated DXF  (same entities, corrected Z)",
                        variable=self.elev_out_dxf).pack(side=tk.LEFT)

    def _load_elev_dxf(self):
        path = filedialog.askopenfilename(
            title="Select DXF file with POINT entities",
            filetypes=[("DXF Files", "*.dxf"), ("All Files", "*.*")],
        )
        if path:
            self.elev_dxf_path.set(path)
            self._check_enable()

    def _build_hybrid_params(self, parent):
        parent.columnconfigure(2, weight=1)

        # Boundary DXF
        tk.Label(parent, text="Boundary DXF:").grid(
            row=0, column=0, sticky="w", pady=2)
        bef = tk.Frame(parent)
        bef.grid(row=0, column=1, columnspan=2, sticky="ew", pady=2)
        tk.Entry(bef, textvariable=self.hybrid_bdy_display,
                 state="readonly", width=36).pack(side=tk.LEFT)
        tk.Button(bef, text="Browse",
                  command=self._load_hybrid_boundary).pack(side=tk.LEFT, padx=4)

        # Boundary polyline picker
        tk.Label(parent, text="Boundary\nPolyline:").grid(
            row=1, column=0, sticky="nw", pady=(4, 2))
        bdy_lf = tk.Frame(parent, relief=tk.SUNKEN, bd=1)
        bdy_lf.grid(row=1, column=1, columnspan=2, sticky="ew", pady=(4, 4))
        self.bdy_canvas = tk.Canvas(bdy_lf, height=70, bg="white")
        bdy_sb = tk.Scrollbar(bdy_lf, orient="vertical",
                              command=self.bdy_canvas.yview)
        self.bdy_inner = tk.Frame(self.bdy_canvas, bg="white")
        self.bdy_inner.bind(
            "<Configure>",
            lambda e: self.bdy_canvas.configure(
                scrollregion=self.bdy_canvas.bbox("all"))
        )
        self.bdy_canvas.create_window((0, 0), window=self.bdy_inner, anchor="nw")
        self.bdy_canvas.configure(yscrollcommand=bdy_sb.set)
        self.bdy_canvas.pack(side="left", fill="both", expand=True)
        bdy_sb.pack(side="right", fill="y")

        # Survey CSV
        tk.Label(parent, text="Survey CSV:").grid(
            row=2, column=0, sticky="w", pady=(6, 2))
        cef = tk.Frame(parent)
        cef.grid(row=2, column=1, columnspan=2, sticky="ew", pady=(6, 2))
        tk.Entry(cef, textvariable=self.hybrid_csv_path,
                 state="readonly", width=36).pack(side=tk.LEFT)
        tk.Button(cef, text="Browse",
                  command=self._load_hybrid_csv).pack(side=tk.LEFT, padx=4)
        # CSV column mapping
        col_f = tk.Frame(parent)
        col_f.grid(row=3, column=1, columnspan=2, sticky="w", pady=(2, 0))
        tk.Label(col_f, text="Col mapping (0-based):").pack(side=tk.LEFT)
        tk.Label(col_f, text="  X").pack(side=tk.LEFT)
        tk.Spinbox(col_f, textvariable=self.hybrid_csv_col_x,
                   from_=0, to=20, width=3).pack(side=tk.LEFT, padx=(1, 6))
        tk.Label(col_f, text="Y").pack(side=tk.LEFT)
        tk.Spinbox(col_f, textvariable=self.hybrid_csv_col_y,
                   from_=0, to=20, width=3).pack(side=tk.LEFT, padx=(1, 6))
        tk.Label(col_f, text="Z").pack(side=tk.LEFT)
        tk.Spinbox(col_f, textvariable=self.hybrid_csv_col_z,
                   from_=0, to=20, width=3).pack(side=tk.LEFT, padx=(1, 6))
        tk.Button(col_f, text="Auto-detect",
                  command=self._autodetect_csv_cols).pack(side=tk.LEFT, padx=(4, 0))

        # Numeric params
        for i, (lbl, var, hint) in enumerate([
            ("Grid Spacing (m):",    self.hybrid_grid_spacing,
             "0.3–0.5 m recommended"),
            ("CSV Radius (m):",      self.hybrid_csv_radius,
             "Use survey elevation within this distance  (check Source col in CSV: 1=CSV, 0=LAZ)"),
            ("LAZ Max Gap (m):",    self.hybrid_laz_radius,
             "Grid pts with no LAZ point within this distance → Z=0"),
        ], start=4):
            tk.Label(parent, text=lbl).grid(
                row=i, column=0, sticky="w", pady=2)
            tk.Entry(parent, textvariable=var, width=8).grid(
                row=i, column=1, padx=8, sticky="w")
            tk.Label(parent, text=hint, fg="grey").grid(
                row=i, column=2, padx=5, sticky="w")

        # Output checkboxes
        tk.Label(parent, text="Output:").grid(
            row=7, column=0, sticky="w", pady=(6, 2))
        out_f = tk.Frame(parent)
        out_f.grid(row=7, column=1, columnspan=2, sticky="w", pady=(6, 2))
        tk.Checkbutton(out_f, text="XYZ CSV",
                       variable=self.hybrid_out_csv).pack(side=tk.LEFT, padx=(0, 8))
        tk.Checkbutton(out_f, text="DXF Points",
                       variable=self.hybrid_out_dxf_pts).pack(side=tk.LEFT, padx=(0, 8))
        tk.Checkbutton(out_f, text="LandXML TIN",
                       variable=self.hybrid_out_landxml).pack(side=tk.LEFT, padx=(0, 8))
        tk.Checkbutton(out_f, text="DXF Mesh",
                       variable=self.hybrid_out_dxf_mesh).pack(side=tk.LEFT)

    def _load_hybrid_boundary(self):
        path = filedialog.askopenfilename(
            title="Select Boundary DXF File",
            filetypes=[("DXF Files", "*.dxf"), ("All Files", "*.*")],
        )
        if not path:
            return
        self.hybrid_bdy_display.set(path)
        self._populate_bdy_polylines(path)

    def _load_hybrid_csv(self):
        path = filedialog.askopenfilename(
            title="Select Ground Survey CSV",
            filetypes=[("CSV Files", "*.csv"), ("All Files", "*.*")],
        )
        if not path:
            return
        self.hybrid_csv_path.set(path)
        self._autodetect_csv_cols()
        self._check_enable()

    def _autodetect_csv_cols(self):
        path = self.hybrid_csv_path.get()
        if not path or not os.path.isfile(path):
            return
        try:
            cx, cy, cz = detect_csv_columns(path)
            self.hybrid_csv_col_x.set(cx)
            self.hybrid_csv_col_y.set(cy)
            self.hybrid_csv_col_z.set(cz)
        except Exception:
            pass

    def _populate_bdy_polylines(self, dxf_path):
        for w in self.bdy_inner.winfo_children():
            w.destroy()
        self._hybrid_bdy_polylines = []
        self._selected_bdy_poly.set(-1)
        tk.Label(self.bdy_inner, text="  Scanning DXF...",
                 fg="grey", bg="white").pack(anchor="w", padx=4, pady=4)
        self._update_progress("Scanning DXF for boundary polyline...", 0)

        def scan():
            try:
                polys = get_all_polylines_from_dxf(dxf_path)
                self.root.after(0, lambda: self._show_bdy_polylines(polys))
            except Exception as e:
                self.root.after(0, lambda: messagebox.showerror("DXF Error", str(e)))

        threading.Thread(target=scan, daemon=True).start()

    def _show_bdy_polylines(self, polys):
        for w in self.bdy_inner.winfo_children():
            w.destroy()
        if not polys:
            tk.Label(self.bdy_inner, text="  No polylines found.",
                     fg="red", bg="white").pack(anchor="w", padx=4, pady=4)
            return
        self._hybrid_bdy_polylines = polys
        longest = max(range(len(polys)), key=lambda i: polys[i]["arc_length"])
        self._selected_bdy_poly.set(longest)
        for i, pl in enumerate(polys):
            lbl = (f"  Layer: {pl['layer']:<20s}  "
                   f"Length: {pl['arc_length']:>10.2f} m  "
                   f"Vertices: {pl['n_vertices']:>4d}  [{pl['etype']}]")
            tk.Radiobutton(
                self.bdy_inner, text=lbl, variable=self._selected_bdy_poly,
                value=i, anchor="w", justify=tk.LEFT, bg="white",
                command=self._check_enable, font=("Courier", 9),
            ).pack(anchor="w", fill=tk.X, padx=2)
        self._update_progress(
            f"{len(polys)} polyline(s) found. Select the boundary.", 0
        )
        self._check_enable()

    # ── Polyline selection helpers ────────────────────────────────────────────

    def _select_all_polys(self):
        for v in self._poly_check_vars:
            v.set(True)
        self._check_enable()

    def _select_no_polys(self):
        for v in self._poly_check_vars:
            v.set(False)
        self._check_enable()

    def _select_polys_by_layer(self):
        target = self._layer_var.get()
        if not target:
            return
        for i, v in enumerate(self._poly_check_vars):
            v.set(self._dxf_polylines[i]["layer"] == target)
        self._check_enable()

    # ── Mode switching ────────────────────────────────────────────────────────

    def _on_laz_mode_change(self):
        self.laz_display.set("")
        self.laz_info_var.set("")
        self._laz_files = []
        self._clear_classes()
        self._check_enable()

    def _on_grid_mode_change(self):
        mode = self.grid_mode.get()
        for f in (self.angle_frame, self.dxf_frame,
                  self.elev_frame, self.hybrid_frame):
            f.pack_forget()
        if mode == "hybrid":
            self.hybrid_frame.pack(fill=tk.X, before=self._shared_frame)
            self._shared_frame.pack_forget()
            self._dxf_export_frame.pack_forget()
        else:
            if mode == "angle":
                self.angle_frame.pack(fill=tk.X, before=self._shared_frame)
            elif mode == "dxf":
                self.dxf_frame.pack(fill=tk.X, before=self._shared_frame)
            elif mode == "elev":
                self.elev_frame.pack(fill=tk.X, before=self._shared_frame)
            self._shared_frame.pack(fill=tk.X, pady=(4, 2),
                                    before=self._dxf_export_frame)
            self._dxf_export_frame.pack(fill=tk.X, pady=(0, 6))
        if hasattr(self, "generate_btn"):
            btn_labels = {
                "angle":  "GENERATE GRID CSV",
                "dxf":    "GENERATE GRID CSV",
                "elev":   "UPDATE DXF ELEVATIONS",
                "hybrid": "GENERATE HYBRID DTM",
            }
            self.generate_btn.config(text=btn_labels.get(mode, "GENERATE"))
        self._check_enable()

    # ── File loading ──────────────────────────────────────────────────────────

    def load_laz(self):
        if self.laz_mode.get() == "single":
            path = filedialog.askopenfilename(
                title="Select LAZ/LAS File",
                filetypes=[("LAZ/LAS Files", "*.laz *.las")],
            )
            if not path:
                return
            self._laz_files = [path]
            self.laz_display.set(path)
            self.laz_info_var.set("1 file selected")
        else:
            folder = filedialog.askdirectory(title="Select Folder Containing LAZ/LAS Tiles")
            if not folder:
                return
            files = find_laz_files(folder)
            if not files:
                messagebox.showwarning("No Files", f"No .laz/.las files in:\n{folder}")
                return
            self._laz_files = files
            self.laz_display.set(folder)
            self.laz_info_var.set(
                f"{len(files)} file(s):  "
                + ",  ".join(os.path.basename(f) for f in files[:5])
                + ("  …" if len(files) > 5 else "")
            )
        self._populate_classes(self._laz_files)

    def load_dxf(self):
        path = filedialog.askopenfilename(
            title="Select DXF Centreline File",
            filetypes=[("DXF Files", "*.dxf"), ("All Files", "*.*")],
        )
        if not path:
            return
        self.dxf_display.set(path)
        self._populate_polylines(path)

    # ── Polyline scanning ─────────────────────────────────────────────────────

    def _populate_polylines(self, dxf_path):
        # Clear current list
        for w in self.poly_inner.winfo_children():
            w.destroy()
        self._dxf_polylines = []
        self._poly_check_vars = []
        self.generate_btn["state"] = tk.DISABLED

        self.poly_hint = tk.Label(
            self.poly_inner, text="  Scanning DXF...", fg="grey", bg="white"
        )
        self.poly_hint.pack(anchor="w", padx=4, pady=4)
        self._update_progress("Scanning DXF for polylines...", 0)

        def scan():
            try:
                polys = get_all_polylines_from_dxf(dxf_path)
                self.root.after(0, lambda: self._show_polylines(polys))
            except Exception as e:
                self.root.after(0, lambda: messagebox.showerror("DXF Error", str(e)))
                self.root.after(0, lambda: self._update_progress("Error reading DXF.", 0))

        threading.Thread(target=scan, daemon=True).start()

    def _show_polylines(self, polys):
        for w in self.poly_inner.winfo_children():
            w.destroy()
        self._poly_check_vars = []

        if not polys:
            tk.Label(
                self.poly_inner,
                text="  No LWPOLYLINE/POLYLINE entities found in this DXF.",
                fg="red", bg="white",
            ).pack(anchor="w", padx=4, pady=4)
            self._update_progress("No polylines found in DXF.", 0)
            return

        self._dxf_polylines = polys

        # Collect unique layers for the By Layer combobox
        layers = sorted(set(pl["layer"] for pl in polys))
        self._layer_menu["values"] = layers
        if layers:
            self._layer_var.set(layers[0])

        # Create a checkbox per polyline — default all checked
        for i, pl in enumerate(polys):
            var = tk.BooleanVar(value=True)
            self._poly_check_vars.append(var)
            lbl = (
                f"  [{i+1:02d}]  Layer: {pl['layer']:<20s}  "
                f"Length: {pl['arc_length']:>10.2f} m  "
                f"Verts: {pl['n_vertices']:>4d}  "
                f"[{pl['etype']}]"
            )
            tk.Checkbutton(
                self.poly_inner,
                text=lbl,
                variable=var,
                anchor="w",
                justify=tk.LEFT,
                bg="white",
                command=self._check_enable,
                font=("Courier", 9),
            ).pack(anchor="w", fill=tk.X, padx=2)

        n = len(polys)
        self._update_progress(
            f"DXF loaded: {n} polyline(s). Tick all you want to process, then Generate.", 0
        )
        self._check_enable()

    # ── Classification scanning ───────────────────────────────────────────────

    def _clear_classes(self):
        for w in self.scrollable_frame.winfo_children():
            w.destroy()
        self.selected_classes.clear()

    def _populate_classes(self, file_list):
        self._clear_classes()
        self.generate_btn["state"] = tk.DISABLED
        self._update_progress(f"Scanning {len(file_list)} file(s) for classes...", 0)

        def scan():
            found = set()
            try:
                for fi, path in enumerate(file_list):
                    fname = os.path.basename(path)
                    with laspy.open(path) as f:
                        total = f.header.point_count
                        done = 0
                        try:
                            for chunk in f.chunk_iterator(1_000_000):
                                found.update(np.unique(chunk.classification).tolist())
                                done += len(chunk)
                                pct = int(done / total * 100) if total else 0
                                self.root.after(
                                    0,
                                    lambda m=f"Scanning {fi+1}/{len(file_list)} — {fname}: {pct}%",
                                    p=pct: self._update_progress(m, p),
                                )
                        except Exception as e:
                            is_lazrs = (LazrsError and isinstance(e, LazrsError)) or \
                                       "failed to fill whole buffer" in str(e)
                            if not is_lazrs:
                                raise e
                self.root.after(0, lambda: self._show_classes(sorted(found)))
            except Exception as e:
                self.root.after(0, lambda: messagebox.showerror("Error", f"Failed:\n{e}"))
                self.root.after(0, lambda: self._update_progress("Error loading LAZ.", 0))

        threading.Thread(target=scan, daemon=True).start()

    def _show_classes(self, classes):
        self._update_progress("Input loaded. Select classifications then Generate.", 0)
        if not classes:
            tk.Label(self.scrollable_frame, text="No classifications found.").pack(anchor="w")
            return
        for cls in classes:
            cls = int(cls)
            var = tk.BooleanVar(value=(cls == 2))
            name = CLASS_NAMES.get(cls, "Reserved/User Defined")
            tk.Checkbutton(
                self.scrollable_frame, text=f"  {cls} – {name}", variable=var
            ).pack(anchor="w")
            self.selected_classes[cls] = var
        self._check_enable()

    # ── Helpers ───────────────────────────────────────────────────────────────

    def _check_enable(self):
        if not hasattr(self, "generate_btn"):
            return
        laz_ok = bool(self._laz_files)
        mode = self.grid_mode.get()
        if mode == "angle":
            ok = laz_ok
        elif mode == "dxf":
            ok = laz_ok and any(v.get() for v in self._poly_check_vars)
        elif mode == "elev":
            ok = laz_ok and bool(self.elev_dxf_path.get())
        else:  # hybrid
            ok = (laz_ok and
                  self._selected_bdy_poly.get() >= 0 and
                  bool(self.hybrid_csv_path.get()))
        self.generate_btn["state"] = tk.NORMAL if ok else tk.DISABLED

    def _update_progress(self, msg, percent=None):
        def _go():
            self.status.set(msg)
            if percent is not None:
                self.progress["value"] = percent
        self.root.after(0, _go)

    def _write_last_run_log(self, msg):
        """Keep the result summary for the morning after an unattended run."""
        try:
            path = os.path.join(os.path.expanduser("~"), "LAZ_Grid_Generator_last_run.txt")
            with open(path, "w", encoding="utf-8") as f:
                f.write(msg)
            return path
        except OSError:
            return None

    def _shutdown_countdown(self, msg, seconds=60):
        """Arm a forced Windows shutdown and show a cancellable countdown."""
        log_path = self._write_last_run_log(msg)
        subprocess.run(["shutdown", "/s", "/f", "/t", str(seconds),
                        "/c", "LAZ Grid Generator finished - shutting down"], check=False)
        dlg = tk.Toplevel(self.root)
        dlg.title("Run complete - shutting down")
        dlg.attributes("-topmost", True)
        dlg.resizable(False, False)
        tk.Label(dlg, text=msg, justify="left", anchor="w").pack(padx=14, pady=(12, 6))
        if log_path:
            tk.Label(dlg, text=f"Summary saved to {log_path}", fg="grey").pack()
        lbl = tk.Label(dlg, font=("Arial", 12, "bold"), fg="#b00020")
        lbl.pack(pady=6)
        state = {"left": seconds, "done": False}

        def cancel():
            state["done"] = True
            subprocess.run(["shutdown", "/a"], check=False)
            self.status.set("Shutdown cancelled.")
            dlg.destroy()

        def tick():
            if state["done"]:
                return
            lbl.config(text=f"PC shuts down in {state['left']} s")
            state["left"] -= 1
            if state["left"] >= 0:
                dlg.after(1000, tick)

        tk.Button(dlg, text="Cancel shutdown", command=cancel,
                  bg="#b00020", fg="white", font=("Arial", 10, "bold")).pack(pady=(0, 12))
        dlg.protocol("WM_DELETE_WINDOW", cancel)
        tick()

    def _on_finish(self, success, msg):
        self.root.after(0, lambda: self.status.set("Ready"))
        if success:
            if self.shutdown_when_done.get():
                self.shutdown_when_done.set(False)   # one-shot: never carries to the next run
                self._shutdown_countdown(msg)
            else:
                messagebox.showinfo("Success", msg)
            self.laz_display.set("")
            self.laz_info_var.set("")
            self._laz_files = []
            self.dxf_display.set("")
            self.elev_dxf_path.set("")
            for w in self.poly_inner.winfo_children():
                w.destroy()
            self._dxf_polylines = []
            self._poly_check_vars = []
            self._clear_classes()
            self.generate_btn["state"] = tk.DISABLED
            self.status.set("Done. Ready for new input.")
        else:
            messagebox.showerror("Error", msg)
            self.generate_btn["state"] = tk.NORMAL

    # ── Generation ────────────────────────────────────────────────────────────

    def start_generation(self):
        if not self._laz_files:
            messagebox.showwarning("Warning", "Please select a LAZ/LAS file or folder.")
            return

        mode = self.grid_mode.get()

        selected = [cls for cls, var in self.selected_classes.items() if var.get()]
        if not selected:
            if not messagebox.askyesno("Warning", "No classifications selected.\nUse ALL points?"):
                return
            selected = None

        try:
            mx_d = self.max_dist.get()
        except tk.TclError:
            messagebox.showerror("Error", "Invalid Max Distance value.")
            return

        if mx_d <= 0:
            messagebox.showerror("Error", "Max Distance must be positive.")
            return

        self.generate_btn["state"] = tk.DISABLED
        finish_cb = lambda s, m: self.root.after(0, lambda: self._on_finish(s, m))

        # ── Elevation update mode ─────────────────────────────────────────────
        if mode == "elev":
            dxf_pts_path = self.elev_dxf_path.get()
            want_xyz = self.elev_out_xyz.get()
            want_dxf = self.elev_out_dxf.get()

            if not want_xyz and not want_dxf:
                messagebox.showwarning("Warning", "Select at least one output format (XYZ CSV or DXF).")
                self.generate_btn["state"] = tk.NORMAL
                return

            out_xyz = out_dxf = None
            base = os.path.splitext(dxf_pts_path)[0]

            if want_xyz:
                out_xyz = filedialog.asksaveasfilename(
                    title="Save XYZ CSV as…",
                    defaultextension=".csv",
                    filetypes=[("CSV Files", "*.csv")],
                    initialfile=os.path.basename(base) + "_elev_updated.csv",
                )
                if not out_xyz:
                    self.generate_btn["state"] = tk.NORMAL
                    return

            if want_dxf:
                out_dxf = filedialog.asksaveasfilename(
                    title="Save updated DXF as…",
                    defaultextension=".dxf",
                    filetypes=[("DXF Files", "*.dxf")],
                    initialfile=os.path.basename(base) + "_elev_updated.dxf",
                )
                if not out_dxf:
                    self.generate_btn["state"] = tk.NORMAL
                    return

            threading.Thread(
                target=process_update_elevations,
                args=(
                    list(self._laz_files),
                    dxf_pts_path,
                    mx_d, selected,
                    out_xyz, out_dxf,
                    self._update_progress, finish_cb,
                ),
                daemon=True,
            ).start()
            return

        # ── Hybrid DTM mode ───────────────────────────────────────────────────
        if mode == "hybrid":
            idx = self._selected_bdy_poly.get()
            if idx < 0 or idx >= len(self._hybrid_bdy_polylines):
                messagebox.showwarning("Warning", "Please select the boundary polyline.")
                self.generate_btn["state"] = tk.NORMAL
                return

            boundary_poly = self._hybrid_bdy_polylines[idx]["vertices"].copy()
            # Ensure polygon is closed
            if not np.allclose(boundary_poly[0], boundary_poly[-1]):
                boundary_poly = np.vstack([boundary_poly, boundary_poly[0]])

            try:
                csv_pts = read_survey_csv(
                    self.hybrid_csv_path.get(),
                    col_x=self.hybrid_csv_col_x.get(),
                    col_y=self.hybrid_csv_col_y.get(),
                    col_z=self.hybrid_csv_col_z.get(),
                )
            except Exception as e:
                messagebox.showerror("CSV Error", str(e))
                self.generate_btn["state"] = tk.NORMAL
                return

            want_csv     = self.hybrid_out_csv.get()
            want_dxf_pts = self.hybrid_out_dxf_pts.get()
            want_landxml = self.hybrid_out_landxml.get()
            want_dxf_msh = self.hybrid_out_dxf_mesh.get()

            if not any([want_csv, want_dxf_pts, want_landxml, want_dxf_msh]):
                messagebox.showwarning("Warning", "Select at least one output format.")
                self.generate_btn["state"] = tk.NORMAL
                return

            try:
                gs  = self.hybrid_grid_spacing.get()
                cr  = self.hybrid_csv_radius.get()
                lr  = self.hybrid_laz_radius.get()
            except tk.TclError:
                messagebox.showerror("Error", "Invalid value in Hybrid DTM parameters.")
                self.generate_btn["state"] = tk.NORMAL
                return

            base_name = os.path.splitext(self.hybrid_csv_path.get())[0]
            h_csv = h_dxf_pts = h_landxml = h_dxf_msh = None

            if want_csv:
                h_csv = filedialog.asksaveasfilename(
                    title="Save DTM XYZ CSV as…",
                    defaultextension=".csv",
                    filetypes=[("CSV Files", "*.csv")],
                    initialfile=os.path.basename(base_name) + "_dtm.csv",
                )
                if not h_csv:
                    self.generate_btn["state"] = tk.NORMAL; return

            if want_dxf_pts:
                h_dxf_pts = filedialog.asksaveasfilename(
                    title="Save DTM DXF Points as…",
                    defaultextension=".dxf",
                    filetypes=[("DXF Files", "*.dxf")],
                    initialfile=os.path.basename(base_name) + "_dtm_pts.dxf",
                )
                if not h_dxf_pts:
                    self.generate_btn["state"] = tk.NORMAL; return

            if want_landxml:
                h_landxml = filedialog.asksaveasfilename(
                    title="Save LandXML TIN as…",
                    defaultextension=".xml",
                    filetypes=[("LandXML", "*.xml"), ("All Files", "*.*")],
                    initialfile=os.path.basename(base_name) + "_dtm.xml",
                )
                if not h_landxml:
                    self.generate_btn["state"] = tk.NORMAL; return

            if want_dxf_msh:
                h_dxf_msh = filedialog.asksaveasfilename(
                    title="Save DXF TIN Mesh as…",
                    defaultextension=".dxf",
                    filetypes=[("DXF Files", "*.dxf")],
                    initialfile=os.path.basename(base_name) + "_dtm_mesh.dxf",
                )
                if not h_dxf_msh:
                    self.generate_btn["state"] = tk.NORMAL; return

            threading.Thread(
                target=process_hybrid_dtm,
                args=(
                    list(self._laz_files),
                    boundary_poly,
                    csv_pts,
                    gs, cr, lr,
                    selected,
                    h_csv, h_dxf_pts, h_landxml, h_dxf_msh,
                    self._update_progress, finish_cb,
                ),
                daemon=True,
            ).start()
            return

        # ── Grid generation modes ─────────────────────────────────────────────
        try:
            grid_s = self.grid_size.get()
            ang    = self.angle.get()
            ch_sp  = self.chainage_spacing.get()
            cr_w   = self.cross_width.get()
            cr_sp  = self.cross_spacing.get()
        except tk.TclError:
            messagebox.showerror("Error", "Invalid numeric value in parameters.")
            self.generate_btn["state"] = tk.NORMAL
            return

        if mode == "angle" and grid_s <= 0:
            messagebox.showerror("Error", "Grid Size must be positive.")
            self.generate_btn["state"] = tk.NORMAL
            return
        if mode == "dxf" and (ch_sp <= 0 or cr_w <= 0 or cr_sp <= 0):
            messagebox.showerror("Error", "Chainage/cross-section values must be positive.")
            self.generate_btn["state"] = tk.NORMAL
            return

        # ── DXF mode: collect selected polylines ──────────────────────────────
        if mode == "dxf":
            try:
                ox  = self.dxf_offset_x.get()
                oy  = self.dxf_offset_y.get()
                rot = self.dxf_rotation.get()
            except tk.TclError:
                messagebox.showerror("Error", "Invalid value in DXF UCS transform fields.")
                self.generate_btn["state"] = tk.NORMAL
                return

            selected_indices = [i for i, v in enumerate(self._poly_check_vars) if v.get()]
            if not selected_indices:
                messagebox.showwarning("Warning", "No polylines are ticked.")
                self.generate_btn["state"] = tk.NORMAL
                return

            # ── Group selected polylines by layer ─────────────────────────────
            from collections import OrderedDict
            groups_dict = OrderedDict()   # layer → list of {name, vertices}
            for idx in selected_indices:
                layer = self._dxf_polylines[idx]["layer"]
                pts = apply_ucs_transform(
                    self._dxf_polylines[idx]["vertices"].copy(), ox, oy, rot
                )
                cl_name = f"poly {idx+1}"
                if layer not in groups_dict:
                    groups_dict[layer] = []
                groups_dict[layer].append({"name": cl_name, "vertices": pts})

            n_layers = len(groups_dict)
            also_dxf = self.grid_out_dxf.get()

            # ── Single layer (or single poly) → one save-as dialog ───────────
            if n_layers == 1:
                layer_name = next(iter(groups_dict))
                output = filedialog.asksaveasfilename(
                    title="Save grid CSV as…",
                    defaultextension=".csv",
                    filetypes=[("CSV Files", "*.csv")],
                    initialfile="grid_output.csv",
                )
                if not output:
                    self.generate_btn["state"] = tk.NORMAL
                    return

                out_dxf_path = None
                if also_dxf:
                    base = os.path.splitext(output)[0]
                    out_dxf_path = filedialog.asksaveasfilename(
                        title="Save grid points DXF as…",
                        defaultextension=".dxf",
                        filetypes=[("DXF Files", "*.dxf")],
                        initialfile=os.path.basename(base) + "_grid.dxf",
                    )
                    if not out_dxf_path:
                        self.generate_btn["state"] = tk.NORMAL
                        return

                layer_groups = [{"layer": layer_name,
                                 "centerlines": groups_dict[layer_name],
                                 "out_csv": output,
                                 "out_dxf": out_dxf_path}]

            # ── Multiple layers → folder + stem, one file per layer ──────────
            else:
                n_cls = len(selected_indices)
                output_folder = filedialog.askdirectory(
                    title=f"Select output folder ({n_layers} layer(s), {n_cls} polyline(s))"
                )
                if not output_folder:
                    self.generate_btn["state"] = tk.NORMAL
                    return

                stem = _ask_string(
                    self.root,
                    "Output filename stem",
                    f"{n_layers} layers found — one CSV will be written per layer.\n"
                    "Files: <stem>_<layer>.csv\n\nEnter the stem (base name):",
                    initial="grid_cl",
                )
                if not stem:
                    self.generate_btn["state"] = tk.NORMAL
                    return

                layer_groups = []
                for layer, cls in groups_dict.items():
                    safe = re.sub(r'[^\w\-]', '_', layer)[:50].strip("_") or "layer"
                    out_csv = os.path.join(output_folder, f"{stem}_{safe}.csv")
                    out_dxf_path = (
                        os.path.join(output_folder, f"{stem}_{safe}_grid.dxf")
                        if also_dxf else None
                    )
                    layer_groups.append({"layer": layer, "centerlines": cls,
                                         "out_csv": out_csv, "out_dxf": out_dxf_path})

            threading.Thread(
                target=process_layer_groups,
                args=(
                    list(self._laz_files),
                    layer_groups,
                    ch_sp, cr_w, cr_sp,
                    mx_d, selected,
                    self._update_progress, finish_cb,
                ),
                daemon=True,
            ).start()

            return  # DXF mode handled above

        # ── Angle mode ────────────────────────────────────────────────────────
        output = filedialog.asksaveasfilename(
            title="Save grid CSV as…",
            defaultextension=".csv",
            filetypes=[("CSV Files", "*.csv")],
            initialfile="grid_output.csv",
        )
        if not output:
            self.generate_btn["state"] = tk.NORMAL
            return

        out_dxf = None
        if self.grid_out_dxf.get():
            base = os.path.splitext(output)[0]
            out_dxf = filedialog.asksaveasfilename(
                title="Save grid points DXF as…",
                defaultextension=".dxf",
                filetypes=[("DXF Files", "*.dxf")],
                initialfile=os.path.basename(base) + "_grid.dxf",
            )
            if not out_dxf:
                self.generate_btn["state"] = tk.NORMAL
                return

        threading.Thread(
            target=process,
            args=(
                list(self._laz_files), mode,
                grid_s, ang,
                None,
                ch_sp, cr_w, cr_sp,
                mx_d, selected,
                output, out_dxf,
                self._update_progress, finish_cb,
            ),
            kwargs={"clip_footprint": self.clip_footprint.get()},
            daemon=True,
        ).start()


# ---------------------------------------------------------------------------
# Simple string-input dialog (no tkinter.simpledialog dependency needed)
# ---------------------------------------------------------------------------

def _ask_string(parent, title, prompt, initial=""):
    result = {"value": None}
    dlg = tk.Toplevel(parent)
    dlg.title(title)
    dlg.resizable(False, False)
    dlg.grab_set()

    tk.Label(dlg, text=prompt, justify=tk.LEFT, padx=10, pady=8).pack(anchor="w")
    entry = tk.Entry(dlg, width=40)
    entry.insert(0, initial)
    entry.pack(padx=10, pady=(0, 8))
    entry.focus_set()
    entry.select_range(0, tk.END)

    def ok(_=None):
        result["value"] = entry.get().strip() or None
        dlg.destroy()

    def cancel(_=None):
        dlg.destroy()

    btn_row = tk.Frame(dlg)
    btn_row.pack(pady=(0, 10))
    tk.Button(btn_row, text="OK", width=8, command=ok).pack(side=tk.LEFT, padx=5)
    tk.Button(btn_row, text="Cancel", width=8, command=cancel).pack(side=tk.LEFT, padx=5)

    entry.bind("<Return>", ok)
    dlg.bind("<Escape>", cancel)
    parent.wait_window(dlg)
    return result["value"]


if __name__ == "__main__":
    root = tk.Tk()
    app = LazGridGenerator(root)
    root.mainloop()
