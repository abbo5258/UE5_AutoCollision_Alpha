#!/usr/bin/env python3
"""UBX voxel/greedy box decomposition worker.

Algorithm basis: rne_collision_bake (RobotNativeEngine), adapted from its
MIT OR Apache-2.0 licensed triangle/AABB SAT voxelization + deterministic
lexicographic greedy box merge implementation. Connected components are processed independently.

The worker writes box centers/sizes in the rebased source-object coordinate
space supplied by MaxScript. MaxScript reapplies the exact source objectTransform
(including Object Offset) when it creates native Box primitives. The requested
box count is a quality budget, not permission to coarsen the voxel grid and bridge gaps.
"""
from __future__ import annotations

import argparse
import json
import logging
import sys
import traceback
from collections import deque
from pathlib import Path

import numpy as np

MAX_VOXELS = 2_000_000


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Voxel + greedy merge UBX worker")
    p.add_argument("--input", required=True)
    p.add_argument("--output-dir", required=True)
    p.add_argument("--precision", type=int, default=5,
                   help="UBX quality level 1 (coarse/fewer boxes) to 10 (fine/more boxes); voxel resolution is selected automatically")
    p.add_argument("--progress-file", default="")
    p.add_argument("--log", default="")
    return p.parse_args()


def progress(path: str, value: int, stage: str, mode: str = "normal") -> None:
    if not path:
        return
    try:
        p = Path(path)
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(f"{max(0, min(100, int(value)))}|{stage}|{mode}\n", encoding="ascii")
    except Exception:
        pass


def setup_logging(log_path: str) -> None:
    handlers: list[logging.Handler] = [logging.StreamHandler(sys.stdout)]
    if log_path:
        Path(log_path).parent.mkdir(parents=True, exist_ok=True)
        handlers.append(logging.FileHandler(log_path, encoding="utf-8"))
    logging.basicConfig(level=logging.INFO, format="%(asctime)s [%(levelname)s] %(message)s",
                        handlers=handlers, force=True)


def read_obj_geometry(path: Path):
    vertices: list[tuple[float, float, float]] = []
    triangles: list[tuple[int, int, int]] = []
    text = path.read_text(encoding="utf-8-sig", errors="replace")
    for line_no, raw in enumerate(text.splitlines(), 1):
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        if line.startswith("v "):
            fields = line.split()
            if len(fields) >= 4:
                try:
                    vertices.append((float(fields[1]), float(fields[2]), float(fields[3])))
                except ValueError:
                    logging.warning("Skipping invalid vertex at line %d", line_no)
        elif line.startswith("f "):
            ids = []
            valid = True
            for token in line.split()[1:]:
                try:
                    raw_index = int(token.split("/", 1)[0])
                except ValueError:
                    valid = False
                    break
                if raw_index == 0:
                    valid = False
                    break
                idx = raw_index - 1 if raw_index > 0 else len(vertices) + raw_index
                if idx < 0 or idx >= len(vertices):
                    valid = False
                    break
                ids.append(idx)
            if valid and len(ids) >= 3:
                for i in range(1, len(ids) - 1):
                    triangles.append((ids[0], ids[i], ids[i + 1]))
            else:
                logging.warning("Skipping invalid face at line %d", line_no)
    if len(vertices) < 3 or len(triangles) < 1:
        raise ValueError(f"OBJ geometry too small: {len(vertices)} vertices / {len(triangles)} triangles")
    verts = np.asarray(vertices, dtype=np.float64)
    faces = np.asarray(triangles, dtype=np.int32)
    tri = verts[faces]
    area = np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1)
    faces = faces[area > 1e-12]
    if len(faces) == 0:
        raise ValueError("OBJ has no non-degenerate triangles")
    return verts, faces


def triangle_box_overlap_many(tri: np.ndarray, centers: np.ndarray, half: np.ndarray) -> np.ndarray:
    """Vectorized triangle/AABB SAT test with scale-relative tolerances.

    The earlier build used a fixed 1e-12 tolerance. At typical 3ds Max scene
    scales, dot products in the plane/edge tests can be 1e5-1e7, so floating
    point round-off rejected triangles that lie exactly on voxel planes. That
    left missing shell faces and made the subsequent fill/merge phase produce
    partial or oversized boxes.
    """
    if len(centers) == 0:
        return np.zeros(0, dtype=bool)
    v0, v1, v2 = tri
    tri_min = np.minimum(np.minimum(v0, v1), v2)
    tri_max = np.maximum(np.maximum(v0, v1), v2)

    spatial_scale = max(1.0, float(np.max(np.abs(tri_min))),
                        float(np.max(np.abs(tri_max))), float(np.max(half)))
    spatial_eps = 1e-10 * spatial_scale
    keep = np.all(tri_min[None, :] <= centers + half[None, :] + spatial_eps, axis=1)
    keep &= np.all(tri_max[None, :] >= centers - half[None, :] - spatial_eps, axis=1)
    if not np.any(keep):
        return keep

    # Triangle plane normal axis.
    normal = np.cross(v1 - v0, v2 - v0)
    nlen = float(np.linalg.norm(normal))
    if nlen > 1e-15:
        plane_origin = float(np.dot(v0, normal))
        distance = centers @ normal - plane_origin
        radius = float(np.dot(half, np.abs(normal)))
        plane_eps = 1e-10 * max(1.0, abs(plane_origin), radius,
                                float(np.max(np.abs(distance))))
        keep &= np.abs(distance) <= radius + plane_eps
        if not np.any(keep):
            return keep

    # Nine cross products between triangle edges and box axes.
    edges = (v1 - v0, v2 - v1, v0 - v2)
    unit_axes = (np.array([1.0, 0.0, 0.0]),
                 np.array([0.0, 1.0, 0.0]),
                 np.array([0.0, 0.0, 1.0]))
    for edge in edges:
        for axis in unit_axes:
            test_axis = np.cross(edge, axis)
            if float(np.dot(test_axis, test_axis)) <= 1e-24:
                continue
            p0 = float(np.dot(test_axis, v0))
            p1 = float(np.dot(test_axis, v1))
            p2 = float(np.dot(test_axis, v2))
            pmin, pmax = min(p0, p1, p2), max(p0, p1, p2)
            center_projection = centers @ test_axis
            radius = float(np.dot(half, np.abs(test_axis)))
            axis_eps = 1e-10 * max(1.0, abs(pmin), abs(pmax), radius,
                                   float(np.max(np.abs(center_projection))))
            keep &= (pmin - center_projection <= radius + axis_eps)
            keep &= (pmax - center_projection >= -radius - axis_eps)
            if not np.any(keep):
                return keep
    return keep



def is_closed_manifold(vertices: np.ndarray, faces: np.ndarray) -> bool:
    """Conservative edge-incidence test. It only enables solid fill when every edge is used twice."""
    # Weld exact/coincident OBJ vertices at a scale-relative tolerance so UV/normal seams do not
    # incorrectly make an otherwise closed mesh appear open.
    extent = float(np.max(vertices.max(axis=0) - vertices.min(axis=0)))
    tol = max(extent * 1e-8, 1e-10)
    quantized = np.round((vertices - vertices.min(axis=0)) / tol).astype(np.int64)
    _, welded = np.unique(quantized, axis=0, return_inverse=True)
    edge_counts: dict[tuple[int, int], int] = {}
    for a, b, c in welded[faces].tolist():
        for u, v in ((a, b), (b, c), (c, a)):
            edge = (u, v) if u < v else (v, u)
            edge_counts[edge] = edge_counts.get(edge, 0) + 1
    return bool(edge_counts) and all(count == 2 for count in edge_counts.values())


def connected_face_components(vertices: np.ndarray, faces: np.ndarray) -> list[tuple[np.ndarray, np.ndarray]]:
    """Split a mesh into topological connected components after welding coincident seam vertices.

    Each component is voxelized and filled independently. This prevents scanline parity filling
    from bridging separate closed pieces that happen to be far apart in one Max node.
    """
    extent = float(np.max(vertices.max(axis=0) - vertices.min(axis=0)))
    tol = max(extent * 1e-8, 1e-10)
    quantized = np.round((vertices - vertices.min(axis=0)) / tol).astype(np.int64)
    _, welded = np.unique(quantized, axis=0, return_inverse=True)
    parent = np.arange(int(welded.max()) + 1, dtype=np.int64)
    rank = np.zeros_like(parent, dtype=np.int8)

    def find(x: int) -> int:
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = int(parent[x])
        return x

    def union(a: int, b: int) -> None:
        ra, rb = find(a), find(b)
        if ra == rb:
            return
        if rank[ra] < rank[rb]:
            ra, rb = rb, ra
        parent[rb] = ra
        if rank[ra] == rank[rb]:
            rank[ra] += 1

    wf = welded[faces]
    for a, b, c in wf.tolist():
        union(int(a), int(b))
        union(int(b), int(c))

    roots = np.fromiter((find(int(v)) for v in wf[:, 0]), dtype=np.int64, count=len(faces))
    groups: dict[int, list[int]] = {}
    for face_index, root in enumerate(roots.tolist()):
        groups.setdefault(root, []).append(face_index)

    components: list[tuple[np.ndarray, np.ndarray]] = []
    for face_indices in groups.values():
        sub_faces_global = faces[np.asarray(face_indices, dtype=np.int64)]
        unique_vertices, inverse_indices = np.unique(sub_faces_global.reshape(-1), return_inverse=True)
        sub_vertices = vertices[unique_vertices]
        sub_faces = inverse_indices.reshape(-1, 3).astype(np.int32, copy=False)
        if len(sub_vertices) >= 3 and len(sub_faces) > 0:
            components.append((sub_vertices, sub_faces))

    components.sort(key=lambda item: tuple(np.round(item[0].min(axis=0), 9).tolist()))
    return components


def fill_axis_intervals(surface: np.ndarray, axis: int) -> np.ndarray:
    """Fill between paired boundary runs along one grid axis (parity-style scanline fill)."""
    moved = np.moveaxis(surface, axis, -1)
    filled = moved.copy()
    outer_shape = moved.shape[:-1]
    for line_index in np.ndindex(outer_shape):
        hit = np.flatnonzero(moved[line_index])
        if hit.size < 2:
            continue
        # Split boundary hits into contiguous surface runs. Pair runs from outside inward.
        split_points = np.flatnonzero(np.diff(hit) > 1) + 1
        runs = np.split(hit, split_points)
        for pair in range(0, len(runs) - 1, 2):
            start = int(runs[pair][0])
            end = int(runs[pair + 1][-1])
            if end >= start:
                filled[line_index][start:end + 1] = True
    return np.moveaxis(filled, -1, axis)

def fill_enclosed_by_exterior_flood(surface: np.ndarray, progress_file: str = "") -> np.ndarray:
    """Fill enclosed volume using 6-connected exterior flood fill.

    Unlike the old three-axis run-pair majority fill, this preserves genuine
    through-holes (e.g. window frames) because only empty cells unreachable from
    the grid boundary are classified as interior. Surface cells form the wall.
    """
    free = ~surface
    outside = np.zeros_like(surface, dtype=bool)
    nz, ny, nx = surface.shape

    boundary = np.zeros_like(surface, dtype=bool)
    boundary[0, :, :] = True
    boundary[-1, :, :] = True
    boundary[:, 0, :] = True
    boundary[:, -1, :] = True
    boundary[:, :, 0] = True
    boundary[:, :, -1] = True

    seeds = np.flatnonzero((boundary & free).ravel())
    if seeds.size == 0:
        logging.warning("Exterior flood fill has no empty boundary seed; skipping solid fill to avoid filling the component AABB")
        return surface.copy()
    outside_flat = outside.ravel()
    free_flat = free.ravel()
    outside_flat[seeds] = True
    queue = deque(int(v) for v in seeds)
    plane = ny * nx
    visited_count = 0

    while queue:
        idx = queue.popleft()
        z, rem = divmod(idx, plane)
        y, x = divmod(rem, nx)
        if x > 0:
            ni = idx - 1
            if free_flat[ni] and not outside_flat[ni]:
                outside_flat[ni] = True
                queue.append(ni)
        if x + 1 < nx:
            ni = idx + 1
            if free_flat[ni] and not outside_flat[ni]:
                outside_flat[ni] = True
                queue.append(ni)
        if y > 0:
            ni = idx - nx
            if free_flat[ni] and not outside_flat[ni]:
                outside_flat[ni] = True
                queue.append(ni)
        if y + 1 < ny:
            ni = idx + nx
            if free_flat[ni] and not outside_flat[ni]:
                outside_flat[ni] = True
                queue.append(ni)
        if z > 0:
            ni = idx - plane
            if free_flat[ni] and not outside_flat[ni]:
                outside_flat[ni] = True
                queue.append(ni)
        if z + 1 < nz:
            ni = idx + plane
            if free_flat[ni] and not outside_flat[ni]:
                outside_flat[ni] = True
                queue.append(ni)
        visited_count += 1
        if progress_file and visited_count % 50000 == 0:
            # The fill stage is reported as indeterminate in the UI; this keeps
            # the progress file fresh and documents that work is still ongoing.
            progress(progress_file, 62, "FILL", "marquee")

    if visited_count == 0:
        logging.warning("Exterior flood fill visited zero cells; keeping surface shell instead of filling the entire component AABB")
        return surface.copy()
    solid = ~outside
    added = int(solid.sum()) - int(surface.sum())
    logging.info("Exterior flood fill: visited %d exterior cells; added %d enclosed interior voxels",
                 visited_count, max(0, added))
    return solid

def row_free(occupied: np.ndarray, visited: np.ndarray, x0: int, x1: int, y: int, z: int) -> bool:
    return bool(np.all(occupied[z, y, x0:x1 + 1] & ~visited[z, y, x0:x1 + 1]))


def slab_free(occupied: np.ndarray, visited: np.ndarray, x0: int, x1: int,
              z0: int, z1: int, y: int) -> bool:
    block = occupied[z0:z1 + 1, y, x0:x1 + 1] & ~visited[z0:z1 + 1, y, x0:x1 + 1]
    return bool(np.all(block))


def choose_voxel_resolution(vertices: np.ndarray, faces: np.ndarray, precision: int) -> int:
    """Choose a per-component voxel resolution from the user-facing quality level.

    Precision is the only UBX quality control exposed in the Max UI. The worker
    adapts the actual grid to both that level and mesh complexity, so users do
    not need to tune voxel dimensions or box-count budgets.
    """
    level = max(1, min(10, int(precision)))
    base_resolution = 8.0 + (level - 1) * (88.0 / 9.0)
    triangle_count = max(1, int(len(faces)))
    # More complex components can use a slightly denser grid; the modifier is
    # deliberately bounded so complexity never overrides the chosen precision.
    complexity = min(1.0, np.log1p(triangle_count) / np.log1p(5000.0))
    complexity_factor = 0.90 + 0.20 * float(complexity)
    return max(8, min(96, int(round(base_resolution * complexity_factor))))


def voxelize_and_merge(vertices: np.ndarray, faces: np.ndarray, resolution: int,
                       progress_file: str):
    src_min = vertices.min(axis=0)
    src_max = vertices.max(axis=0)
    extent = src_max - src_min
    longest = float(np.max(extent))
    if longest <= 1e-12:
        raise ValueError("Degenerate model bounds")
    cell = longest / float(resolution)
    # Add one guaranteed-empty voxel layer on every side of the source bounds.
    # Flood fill must start in exterior space; without padding, a surface that
    # touches all six grid boundaries can leave no flood-fill seed at all.
    inner_dims = np.maximum(1, np.ceil(extent / cell).astype(np.int32))
    inner_dims = np.minimum(inner_dims, resolution)
    dims = inner_dims + 2
    grid_min = src_min - cell
    nx, ny, nz = int(dims[0]), int(dims[1]), int(dims[2])
    voxel_count = nx * ny * nz
    if voxel_count > MAX_VOXELS:
        raise ValueError(f"Voxel grid too large: {voxel_count:,} > {MAX_VOXELS:,}; lower UBX resolution")
    logging.info("UBX grid: %d x %d x %d (%d voxels; includes 1-cell exterior padding on all sides), requested longest-axis resolution=%d",
                 nx, ny, nz, voxel_count, resolution)
    occupied = np.zeros((nz, ny, nx), dtype=bool)
    half = np.array([cell * 0.5, cell * 0.5, cell * 0.5], dtype=np.float64)

    total_tri = len(faces)
    update_every = max(1, total_tri // 80)
    progress(progress_file, 14, "VOXEL")
    for ti, face in enumerate(faces):
        tri = vertices[face]
        # Include both cells when a triangle lies exactly on a voxel plane.
        # SAT then decides whether the triangle touches each candidate cell.
        # The previous floor/ceil-minus-one rule could produce high < low for
        # zero-thickness axis-aligned faces and silently drop those triangles.
        q_min = (tri.min(axis=0) - grid_min) / cell
        q_max = (tri.max(axis=0) - grid_min) / cell
        low_xyz = np.ceil(q_min - 1e-9).astype(np.int32) - 1
        high_xyz = np.floor(q_max + 1e-9).astype(np.int32)
        # Keep all geometry voxels inside the non-padding grid range [1, dims-2].
        # SAT is inclusive, so cells that merely touch a triangle on the source AABB
        # boundary must not consume the guaranteed-empty exterior padding layer.
        low_xyz = np.minimum(np.maximum(low_xyz, 1), dims - 2)
        high_xyz = np.minimum(np.maximum(high_xyz, 1), dims - 2)
        if np.any(high_xyz < low_xyz):
            continue
        ix, iy, iz = np.meshgrid(
            np.arange(low_xyz[0], high_xyz[0] + 1, dtype=np.int32),
            np.arange(low_xyz[1], high_xyz[1] + 1, dtype=np.int32),
            np.arange(low_xyz[2], high_xyz[2] + 1, dtype=np.int32),
            indexing="ij",
        )
        centers = np.column_stack((
            grid_min[0] + (ix.ravel() + 0.5) * cell,
            grid_min[1] + (iy.ravel() + 0.5) * cell,
            grid_min[2] + (iz.ravel() + 0.5) * cell,
        ))
        hit = triangle_box_overlap_many(tri, centers, half)
        if np.any(hit):
            occupied[iz.ravel()[hit], iy.ravel()[hit], ix.ravel()[hit]] = True
        if ti % update_every == 0 or ti == total_tri - 1:
            pct = 14 + int(48.0 * (ti + 1) / max(1, total_tri))
            progress(progress_file, pct, "VOXEL")

    surface_voxels = int(occupied.sum())
    if surface_voxels == 0:
        raise RuntimeError("Voxelization found no occupied cells; check exported OBJ geometry")
    logging.info("Occupied surface voxels: %d", surface_voxels)

    # Closed meshes use exterior flood fill. This is more robust than the old
    # three-axis parity vote, which could fill through-holes or fail to fill
    # thin/aspect-ratio boxes depending on which faces landed on grid planes.
    # Open/non-manifold meshes remain surface-only to avoid inventing volume.
    if is_closed_manifold(vertices, faces):
        occupied = fill_enclosed_by_exterior_flood(occupied, progress_file)
    else:
        logging.info("Open/non-manifold input: using conservative surface-shell voxels (no solid fill)")

    visited = np.zeros_like(occupied)
    boxes = []
    progress(progress_file, 64, "MERGE")
    for z in range(nz):
        for y in range(ny):
            for x in range(nx):
                if not occupied[z, y, x] or visited[z, y, x]:
                    continue
                end_x = x
                while end_x + 1 < nx and occupied[z, y, end_x + 1] and not visited[z, y, end_x + 1]:
                    end_x += 1
                end_z = z
                while end_z + 1 < nz and row_free(occupied, visited, x, end_x, y, end_z + 1):
                    end_z += 1
                end_y = y
                while end_y + 1 < ny and slab_free(occupied, visited, x, end_x, z, end_z, end_y + 1):
                    end_y += 1
                visited[z:end_z + 1, y:end_y + 1, x:end_x + 1] = True

                # Clip padding cells and voxel-grid rounding to the original AABB.
                # The exterior padding is only for flood-fill connectivity and
                # must never become part of an output collision box.
                bmin = grid_min + np.array([x, y, z], dtype=np.float64) * cell
                bmax = grid_min + np.array([end_x + 1, end_y + 1, end_z + 1], dtype=np.float64) * cell
                bmin = np.maximum(bmin, src_min)
                bmax = np.minimum(bmax, src_max)
                size = np.maximum(bmax - bmin, 1e-6)
                center = (bmin + bmax) * 0.5
                boxes.append((center, size, bmin, bmax))
        progress(progress_file, 64 + int(25.0 * (z + 1) / max(1, nz)), "MERGE")

    return boxes, surface_voxels, (nx, ny, nz)


def merge_exactly_adjacent_boxes(boxes, tolerance: float = 1e-8):
    """Losslessly merge same-component boxes only when their union is a cuboid.

    No empty space is added: the two boxes must have the same projection on the
    other two axes and share a face on the merge axis.
    Box tuple: (center, size, bmin, bmax, component_id).
    """
    merged = list(boxes)
    changed = True
    while changed:
        changed = False
        for i in range(len(merged)):
            if changed:
                break
            for j in range(i + 1, len(merged)):
                a = merged[i]
                b = merged[j]
                if a[4] != b[4]:
                    continue
                alo, ahi = a[2], a[3]
                blo, bhi = b[2], b[3]
                for axis in range(3):
                    other = [k for k in range(3) if k != axis]
                    same_projection = (
                        np.allclose(alo[other], blo[other], atol=tolerance, rtol=0.0)
                        and np.allclose(ahi[other], bhi[other], atol=tolerance, rtol=0.0)
                    )
                    face_touch = (
                        abs(float(ahi[axis] - blo[axis])) <= tolerance
                        or abs(float(bhi[axis] - alo[axis])) <= tolerance
                    )
                    if same_projection and face_touch:
                        new_lo = np.minimum(alo, blo)
                        new_hi = np.maximum(ahi, bhi)
                        new_size = np.maximum(new_hi - new_lo, 1e-9)
                        new_center = (new_lo + new_hi) * 0.5
                        replacement = (new_center, new_size, new_lo, new_hi, a[4])
                        merged[i] = replacement
                        merged.pop(j)
                        changed = True
                        break
                if changed:
                    break
    return merged


def main() -> int:
    args = parse_args()
    setup_logging(args.log)
    input_path = Path(args.input).resolve()
    output_dir = Path(args.output_dir).resolve()
    output_dir.mkdir(parents=True, exist_ok=True)
    progress(args.progress_file, 2, "START")
    try:
        if not input_path.is_file():
            raise FileNotFoundError(input_path)
        progress(args.progress_file, 8, "LOAD")
        vertices, faces = read_obj_geometry(input_path)
        logging.info("Input: %d vertices, %d triangles; bounds=%s..%s",
                     len(vertices), len(faces), vertices.min(axis=0).tolist(), vertices.max(axis=0).tolist())
        precision = max(1, min(10, int(args.precision)))
        components = connected_face_components(vertices, faces)
        if not components:
            raise RuntimeError("Mesh contains no connected triangle components")
        logging.info("Detected %d connected mesh component(s); each will be voxelized independently to prevent cross-gap filling",
                     len(components))

        # Select voxel resolution automatically for each connected component.
        # The precision control replaces both manual voxel resolution and the
        # old target-box budget; box count now follows the chosen detail level.
        boxes = []
        total_surface_voxels = 0
        component_grid_dims = []
        component_resolutions = []
        for component_index, (comp_vertices, comp_faces) in enumerate(components, start=1):
            logging.info("Component %d/%d: %d vertices, %d triangles, bounds=%s..%s",
                         component_index, len(components), len(comp_vertices), len(comp_faces),
                         comp_vertices.min(axis=0).tolist(), comp_vertices.max(axis=0).tolist())
            resolution = choose_voxel_resolution(comp_vertices, comp_faces, precision)
            logging.info("Component %d: automatic voxel resolution=%d (precision=%d/10, triangles=%d)",
                         component_index, resolution, precision, len(comp_faces))
            comp_boxes, comp_voxels, comp_dims = voxelize_and_merge(
                comp_vertices, comp_faces, resolution, args.progress_file)
            boxes.extend((center, size, bmin, bmax, component_index)
                         for center, size, bmin, bmax in comp_boxes)
            total_surface_voxels += comp_voxels
            component_grid_dims.append(list(comp_dims))
            component_resolutions.append(int(resolution))

        raw_box_count = len(boxes)
        boxes = merge_exactly_adjacent_boxes(boxes)
        logging.info("UBX precision=%d/10: generated %d boxes after lossless adjacent merging (raw=%d); per-component resolutions=%s",
                     precision, len(boxes), raw_box_count, component_resolutions)

        if not boxes:
            raise RuntimeError("No UBX boxes generated")
        csv_path = output_dir / "boxes.csv"
        with csv_path.open("w", encoding="ascii", newline="\n") as f:
            for center, size, bmin, bmax, component_id in boxes:
                values = [*center.tolist(), *size.tolist()]
                f.write(",".join(f"{float(v):.17g}" for v in values) + "\n")
        manifest = {
            "algorithm": "rne_collision_bake voxel/SAT + deterministic greedy merge (Python adaptation; adaptive per-component voxel resolution; exterior padding/flood fill; exact adjacent merge only)",
            "precision_level": precision,
            "resolution_selection": "automatic per connected component from precision level and triangle count",
            "component_resolutions": component_resolutions,
            "box_count_before_lossless_merge": raw_box_count,
            "box_count": len(boxes),
            "surface_voxels": total_surface_voxels,
            "component_count": len(components),
            "component_grid_dims": component_grid_dims,
            "input_vertices": int(len(vertices)),
            "input_triangles": int(len(faces)),
            "source_bounds_min": vertices.min(axis=0).tolist(),
            "source_bounds_max": vertices.max(axis=0).tolist(),
            "boxes": [{"center": c.tolist(), "size": s.tolist(), "bounds_min": lo.tolist(), "bounds_max": hi.tolist(), "component_id": int(cid)}
                      for c, s, lo, hi, cid in boxes],
        }
        (output_dir / "ubx_manifest.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")
        logging.info("UBX COMPLETE: %d boxes; precision=%d/10; component resolutions=%s; occupied voxels=%d; grid=%s",
                     len(boxes), precision, component_resolutions, total_surface_voxels, component_grid_dims)
        for i, (c, s, lo, hi, component_id) in enumerate(boxes[:25]):
            logging.info("BOX %03d component=%d center=%s size=%s", i, component_id, c.tolist(), s.tolist())
        if len(boxes) > 25:
            logging.info("... %d additional boxes listed in ubx_manifest.json", len(boxes) - 25)
        progress(args.progress_file, 100, "DONE")
        return 0
    except Exception as exc:
        logging.error("UBX worker failed: %s", exc)
        logging.error(traceback.format_exc())
        progress(args.progress_file, 100, "ERROR")
        return 10


if __name__ == "__main__":
    raise SystemExit(main())
