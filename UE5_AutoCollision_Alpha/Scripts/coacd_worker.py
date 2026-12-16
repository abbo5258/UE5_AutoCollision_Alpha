#!/usr/bin/env python3
"""CoACD UCX worker for the 3ds Max UE5 Auto Collision Generator.

The CoACD Python API does not currently expose a per-iteration progress callback.
This worker reports real pipeline stages and switches to an indeterminate RUN
state while the native CoACD call is executing. It never invents a percentage
for the native decomposition itself.
"""
from __future__ import annotations

import argparse
import json
import logging
import sys
import traceback
from collections import Counter
from pathlib import Path


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="CoACD convex decomposition worker")
    p.add_argument("--input", required=True)
    p.add_argument("--output-dir", required=True)
    p.add_argument("--max-hulls", type=int, default=100)
    p.add_argument("--threshold", type=float, default=0.01)
    p.add_argument("--prep-resolution", type=int, default=100)
    p.add_argument("--max-ch-vertex", type=int, default=16)
    p.add_argument("--progress-file", default="")
    p.add_argument("--log", default="")
    return p.parse_args()


def set_progress(path: str, percent: int, stage: str, mode: str = "normal") -> None:
    if not path:
        return
    try:
        p = Path(path)
        p.parent.mkdir(parents=True, exist_ok=True)
        # ASCII-only protocol so MaxScript can read it without locale/encoding issues.
        p.write_text(f"{max(0, min(100, int(percent)))}|{stage}|{mode}\n", encoding="ascii")
    except Exception:
        pass


def setup_logging(log_path: str) -> None:
    handlers: list[logging.Handler] = [logging.StreamHandler(sys.stdout)]
    if log_path:
        Path(log_path).parent.mkdir(parents=True, exist_ok=True)
        handlers.append(logging.FileHandler(log_path, encoding="utf-8"))
    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s [%(levelname)s] %(message)s",
        handlers=handlers,
        force=True,
    )


def read_obj_geometry(path: Path):
    """Read OBJ vertices/faces only; ignore MTL, materials and textures."""
    import numpy as np

    vertices: list[tuple[float, float, float]] = []
    triangles: list[tuple[int, int, int]] = []
    text = path.read_text(encoding="utf-8-sig", errors="replace")
    for line_no, raw in enumerate(text.splitlines(), 1):
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        if line.startswith("v "):
            fields = line.split()
            if len(fields) < 4:
                continue
            try:
                vertices.append((float(fields[1]), float(fields[2]), float(fields[3])))
            except ValueError:
                logging.warning("Skipping invalid vertex at OBJ line %d", line_no)
        elif line.startswith("f "):
            fields = line.split()[1:]
            if len(fields) < 3:
                continue
            ids: list[int] = []
            valid = True
            for token in fields:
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
            if not valid or len(ids) < 3:
                logging.warning("Skipping invalid face at OBJ line %d", line_no)
                continue
            for i in range(1, len(ids) - 1):
                triangles.append((ids[0], ids[i], ids[i + 1]))
    if len(vertices) < 4 or len(triangles) < 4:
        raise ValueError(f"OBJ has insufficient geometry: {len(vertices)} vertices, {len(triangles)} triangles")
    verts = np.asarray(vertices, dtype=np.float64)
    faces = np.asarray(triangles, dtype=np.int32)
    tri = verts[faces]
    area2 = np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1)
    faces = faces[area2 > 1e-12]
    if len(faces):
        canonical = np.sort(faces, axis=1)
        _, unique_ids = np.unique(canonical, axis=0, return_index=True)
        faces = faces[np.sort(unique_ids)]
    if len(faces) < 4:
        raise ValueError("OBJ has fewer than four non-degenerate triangles after cleanup")
    return verts, faces


def mesh_topology_stats(faces):
    edge_counts: Counter[tuple[int, int]] = Counter()
    for a, b, c in faces.tolist():
        for u, v in ((a, b), (b, c), (c, a)):
            edge_counts[(u, v) if u < v else (v, u)] += 1
    return sum(v == 1 for v in edge_counts.values()), sum(v > 2 for v in edge_counts.values())


def write_obj(path: Path, vertices, faces) -> None:
    with path.open("w", encoding="ascii", newline="\n") as f:
        f.write(f"o {path.stem}\n")
        for x, y, z in vertices:
            f.write(f"v {float(x):.9g} {float(y):.9g} {float(z):.9g}\n")
        for a, b, c in faces:
            f.write(f"f {int(a)+1} {int(b)+1} {int(c)+1}\n")


def main() -> int:
    args = parse_args()
    setup_logging(args.log)
    input_path = Path(args.input).resolve()
    output_dir = Path(args.output_dir).resolve()
    output_dir.mkdir(parents=True, exist_ok=True)
    set_progress(args.progress_file, 2, "START")

    try:
        import numpy as np
        import coacd
    except Exception as exc:
        logging.exception("Missing CoACD/NumPy dependency: %s", exc)
        set_progress(args.progress_file, 100, "ERROR")
        return 3

    try:
        if not input_path.is_file():
            raise FileNotFoundError(f"Input OBJ does not exist: {input_path}")
        set_progress(args.progress_file, 8, "LOAD")
        logging.info("Loading OBJ geometry only (MTL/materials/textures ignored): %s", input_path)
        vertices, faces = read_obj_geometry(input_path)
        src_min, src_max = vertices.min(axis=0), vertices.max(axis=0)
        src_size = src_max - src_min
        boundary_edges, nonmanifold_edges = mesh_topology_stats(faces)
        logging.info("Input geometry: %d vertices, %d triangles", len(vertices), len(faces))
        logging.info("Input bounds size=(%.6g, %.6g, %.6g)", *src_size.tolist())
        logging.info("Topology: boundary edges=%d, non-manifold edges=%d", boundary_edges, nonmanifold_edges)
        max_hulls = max(1, min(256, int(args.max_hulls)))
        threshold = max(0.01, min(1.0, float(args.threshold)))
        max_ch_vertex = max(4, min(64, int(args.max_ch_vertex)))
        prep_resolution = max(20, min(100, int(args.prep_resolution)))
        logging.info(
            "CoACD params: max_hulls=%d threshold=%.4f max_ch_vertex=%d prep_resolution=%d",
            max_hulls, threshold, max_ch_vertex, prep_resolution,
        )
        set_progress(args.progress_file, 18, "CHECK")
        mesh = coacd.Mesh(vertices, faces)
        set_progress(args.progress_file, 28, "PREP")
        logging.info("Starting native CoACD decomposition; native API has no per-iteration progress callback.")
        set_progress(args.progress_file, 32, "RUN", "marquee")
        parts = coacd.run_coacd(
            mesh,
            threshold=threshold,
            max_convex_hull=max_hulls,
            preprocess_mode="auto",
            preprocess_resolution=prep_resolution,
            resolution=2000,
            mcts_nodes=20,
            mcts_iterations=150,
            mcts_max_depth=3,
            pca=False,
            merge=True,
            decimate=True,
            max_ch_vertex=max_ch_vertex,
            extrude=False,
            extrude_margin=0.0,
            apx_mode="ch",
            seed=0,
        )
        if not parts:
            raise RuntimeError("CoACD returned no convex parts")
        set_progress(args.progress_file, 82, "OUTPUT")

        for old in output_dir.glob("part_*.obj"):
            try:
                old.unlink()
            except OSError:
                pass
        exported = []
        all_part_vertices = []
        total_vertices = 0
        total_triangles = 0
        for i, part in enumerate(parts):
            if not isinstance(part, (tuple, list)) or len(part) < 2:
                raise TypeError(f"Unexpected CoACD part format at index {i}")
            pv = np.asarray(part[0], dtype=np.float64)
            pf = np.asarray(part[1], dtype=np.int64)
            if pv.ndim != 2 or pv.shape[1] != 3 or pf.ndim != 2 or pf.shape[1] != 3:
                raise ValueError(f"Invalid part arrays at {i}: {pv.shape}, {pf.shape}")
            if len(pv) < 4 or len(pf) < 4 or pf.min() < 0 or pf.max() >= len(pv):
                logging.warning("Skipping invalid/degenerate convex part %d", i)
                continue
            name = f"part_{len(exported):03d}.obj"
            write_obj(output_dir / name, pv, pf)
            pmin, pmax = pv.min(axis=0), pv.max(axis=0)
            psize = pmax - pmin
            v_count, f_count = int(len(pv)), int(len(pf))
            total_vertices += v_count
            total_triangles += f_count
            all_part_vertices.append(pv)
            exported.append({"file": name, "vertices": v_count, "triangles": f_count,
                             "bounds_min": pmin.tolist(), "bounds_max": pmax.tolist(),
                             "bounds_size": psize.tolist()})
            logging.info("Wrote %s: vertices=%d triangles=%d bounds=%s", name, v_count, f_count, psize.tolist())

        if not exported:
            raise RuntimeError("No valid convex parts were exported")
        merged = np.vstack(all_part_vertices)
        out_min, out_max = merged.min(axis=0), merged.max(axis=0)
        denom = np.maximum(np.abs(src_size), 1e-9)
        overrun_pct = np.maximum(0.0, np.maximum(src_min - out_min, out_max - src_max)) / denom * 100.0
        logging.info("Aggregate output bounds size=%s; outside source bounds=%s%%", (out_max-out_min).tolist(), overrun_pct.tolist())
        logging.info("TOTAL: %d hulls, %d vertices, %d triangles; max vertices/hull=%d", len(exported), total_vertices, total_triangles, max_ch_vertex)
        manifest = {"input": str(input_path), "input_vertices": int(len(vertices)), "input_triangles": int(len(faces)),
                    "input_bounds_min": src_min.tolist(), "input_bounds_max": src_max.tolist(),
                    "boundary_edges": int(boundary_edges), "nonmanifold_edges": int(nonmanifold_edges),
                    "part_count": len(exported), "total_vertices": total_vertices, "total_triangles": total_triangles,
                    "prep_resolution": prep_resolution, "max_ch_vertex": max_ch_vertex, "parts": exported}
        (output_dir / "manifest.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")
        logging.info("Completed: %d convex parts exported", len(exported))
        set_progress(args.progress_file, 100, "DONE")
        return 0
    except Exception as exc:
        logging.error("CoACD worker failed: %s", exc)
        logging.error(traceback.format_exc())
        set_progress(args.progress_file, 100, "ERROR")
        return 10


if __name__ == "__main__":
    raise SystemExit(main())
