"""Gazebo world from a scanned triangle mesh (PLY), e.g. a phone room scan.

A raw scan is not directly usable in Gazebo:

* gz-common cannot load PLY, and its meshes carry no vertex colours.
* Scan drift leaves the floor uneven: rooms sit centimetres apart in
  height, with abrupt steps where scan chunks meet. The gait lifts its feet
  20 mm, so a drift step the robot cannot see coming stops it.
* Scans carry loose fragments, holes, uncoloured patches and far more
  triangles than physics needs.

``generate_scan_world`` turns one PLY into a self-contained world directory:

1. Rotate to z-up, drop small disconnected fragments, and yaw the scan so
   its walls run along x and y.
2. Level the floor: each scan chunk is shifted by a floor height map of
   its own (drift differs between chunks, so a drift step stays a step
   instead of becoming a ramp), and near-floor vertices are snapped to
   z = 0. Walls and
   furniture move with their chunk, so they keep standing on the floor.
3. Colour: per-face colour from the vertex colours, procedural noise where
   the scan has none (stereo matching needs texture), quantised to a
   palette with one OBJ material per colour.
4. Physics: a flat ground box at z = 0 for the feet, plus a decimated mesh
   of everything above the floor up to ``collision_max_height``. The visual
   floor is snapped to the same plane, so the depth camera and the feet see
   the same ground.
5. Spawn at the free floor point with the most clearance, facing the
   longest free direction.

Everything is deterministic for a given input and options.
"""

from __future__ import annotations

from dataclasses import dataclass
import hashlib
import json
import math
from pathlib import Path
from typing import Any
import xml.etree.ElementTree as ET

import numpy as np
from PIL import Image
import yaml
from scipy import ndimage
from scipy.cluster.vq import kmeans2
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree

from quadruped_gazebo.benchmark_generator import noise_texture


GENERATOR_VERSION = 6

DEFAULT_OPTIONS: dict[str, Any] = {
    # Seconds per physics step.
    "physics_step_size": 0.001,
    # Axis the scan treats as up: "y" (most phone scanners, glTF) or "z".
    "up_axis": "y",
    # Rotate about z so the dominant wall direction lies on x / y.
    "align_walls": True,
    # Disconnected pieces smaller than this (m^2) are scan debris.
    "min_component_area": 0.05,
    # Floor levelling grid (m) and median filter width (cells).
    "floor_cell": 0.10,
    "floor_filter_cells": 5,
    # A scan chunk with at least this much floor (m^2) is levelled by its
    # own height map (see _level_floor).
    "min_chunk_floor_area": 0.10,
    # Vertices on upward faces within this distance of the levelled floor
    # are snapped onto it (m).
    "floor_snap": 0.04,
    # Visual mesh clustering cell size (m). Zero retains the scanned mesh.
    "visual_cell": 0.0,
    # Collision mesh: faces entirely below floor_clearance are floor (the
    # ground box covers them); faces entirely above collision_max_height are
    # out of the robot's reach.
    "floor_clearance": 0.03,
    "collision_max_height": 1.0,
    "collision_cell": 0.04,
    # Per-face brightness jitter (relative std) on scanned colours: scan
    # colour is smooth at vertex spacing, and stereo matchers need texture.
    "color_jitter": 0.04,
    # Number of OBJ materials the face colours are quantised to.
    "palette_size": 256,
    # RGB (0..255) the scanner wrote for "no colour"; None detects it as
    # the single most frequent vertex colour when that colour covers more
    # than 5 % of the vertices.
    "uncolored_rgb": None,
    # Spawn override [x, y, yaw] in the generated world's frame; None picks
    # the free floor point with the most clearance.
    "spawn": None,
    # Boxes [x0, y0, x1, y1] (generated world frame) whose geometry below
    # flatten_max_height is pressed onto the floor: for scan artifacts the
    # low_bumps report points at. Real low obstacles look the same to the
    # generator, so this is a manual decision.
    "flatten_regions": [],
    "flatten_max_height": 0.15,
    "seed": 0,
}

# sRGB albedo for surfaces the scan left uncoloured.
FLOOR_COLOR = (0.55, 0.47, 0.38)
WALL_COLOR = (0.82, 0.80, 0.76)
SKY_COLOR = "0.70 0.75 0.80 1"
SPAWN_HEIGHT = 0.20


class ScanError(ValueError):
    """Raised when a scan cannot be turned into a world."""


@dataclass
class Mesh:
    vertices: np.ndarray  # (N, 3) float64
    faces: np.ndarray  # (M, 3) int64
    colors: np.ndarray | None  # (N, 3) uint8


# ── PLY ──────────────────────────────────────────────────────────────────

_PLY_TYPES = {
    "char": "i1", "int8": "i1", "uchar": "u1", "uint8": "u1",
    "short": "i2", "int16": "i2", "ushort": "u2", "uint16": "u2",
    "int": "i4", "int32": "i4", "uint": "u4", "uint32": "u4",
    "float": "f4", "float32": "f4", "double": "f8", "float64": "f8",
}


def read_ply(path: str | Path) -> Mesh:
    """Read a binary PLY triangle/polygon mesh (polygons are fan-triangulated)."""
    data = Path(path).read_bytes()
    marker = data.find(b"end_header")
    if not data.startswith(b"ply") or marker < 0:
        raise ScanError(f"{path} is not a PLY file")
    header_end = data.index(b"\n", marker) + 1
    fmt = None
    elements: list[tuple[str, int, list[tuple[str, Any]]]] = []
    for line in data[:header_end].decode("ascii", "replace").splitlines()[1:]:
        tokens = line.split()
        if not tokens or tokens[0] in {"comment", "obj_info", "end_header"}:
            continue
        if tokens[0] == "format":
            fmt = tokens[1]
        elif tokens[0] == "element":
            elements.append((tokens[1], int(tokens[2]), []))
        elif tokens[0] == "property":
            try:
                if tokens[1] == "list":
                    kind = ("list", _PLY_TYPES[tokens[2]], _PLY_TYPES[tokens[3]])
                    elements[-1][2].append((tokens[4], kind))
                else:
                    elements[-1][2].append((tokens[2], _PLY_TYPES[tokens[1]]))
            except (KeyError, IndexError) as error:
                raise ScanError(f"unsupported PLY property line: {line}") from error
    if fmt not in {"binary_little_endian", "binary_big_endian"}:
        raise ScanError(
            f"PLY format {fmt!r} is not supported; save the scan as binary PLY"
        )
    endian = "<" if fmt == "binary_little_endian" else ">"

    offset = header_end
    arrays: dict[str, Any] = {}
    for name, count, props in elements:
        if any(isinstance(kind, tuple) for _, kind in props):
            arrays[name], offset = _read_list_element(
                data, offset, count, props, endian
            )
        else:
            dtype = np.dtype([(prop, endian + kind) for prop, kind in props])
            arrays[name] = np.frombuffer(data, dtype, count, offset)
            offset += dtype.itemsize * count

    vertex = arrays.get("vertex")
    if vertex is None or not {"x", "y", "z"} <= set(vertex.dtype.names):
        raise ScanError("PLY has no vertex positions")
    if "face" not in arrays:
        raise ScanError("PLY has no faces; a point cloud cannot be used as a world")
    vertices = np.stack([vertex[a].astype(np.float64) for a in "xyz"], axis=1)
    colors = None
    for keys in (("red", "green", "blue"), ("diffuse_red", "diffuse_green", "diffuse_blue")):
        if set(keys) <= set(vertex.dtype.names):
            channels = [vertex[key] for key in keys]
            if channels[0].dtype.kind == "f":
                channels = [np.clip(np.rint(c * 255.0), 0, 255) for c in channels]
            colors = np.stack(channels, axis=1).astype(np.uint8)
            break
    faces = arrays["face"].astype(np.int64)
    if faces.size and (faces.min() < 0 or faces.max() >= len(vertices)):
        raise ScanError("PLY face indices are out of range")
    return Mesh(vertices, faces, colors)


def _read_list_element(
    data: bytes,
    offset: int,
    count: int,
    props: list[tuple[str, Any]],
    endian: str,
) -> tuple[np.ndarray, int]:
    """Read a face element; return (M, 3) triangles and the new offset."""
    lists = [index for index, (_, kind) in enumerate(props) if isinstance(kind, tuple)]
    if len(lists) != 1 or props[lists[0]][0] not in {"vertex_indices", "vertex_index"}:
        raise ScanError("PLY face element must have exactly one vertex index list")
    list_index = lists[0]

    # Fast path: every face a triangle, so the element has a fixed layout.
    fields = []
    for index, (name, kind) in enumerate(props):
        if index == list_index:
            fields.append(("_n", endian + kind[1]))
            fields.append(("_i", endian + kind[2], (3,)))
        else:
            fields.append((name, endian + kind))
    dtype = np.dtype(fields)
    if offset + dtype.itemsize * count <= len(data):
        faces = np.frombuffer(data, dtype, count, offset)
        if np.all(faces["_n"] == 3):
            return faces["_i"].astype(np.int64), offset + dtype.itemsize * count

    # Slow path: variable polygon sizes, fan-triangulated.
    triangles: list[tuple[int, int, int]] = []
    for _ in range(count):
        for index, (_, kind) in enumerate(props):
            if index == list_index:
                size_type = np.dtype(endian + kind[1])
                item_type = np.dtype(endian + kind[2])
                n = int(np.frombuffer(data, size_type, 1, offset)[0])
                offset += size_type.itemsize
                polygon = np.frombuffer(data, item_type, n, offset)
                offset += item_type.itemsize * n
                for k in range(1, n - 1):
                    triangles.append((int(polygon[0]), int(polygon[k]), int(polygon[k + 1])))
            else:
                offset += np.dtype(endian + kind).itemsize
    return np.asarray(triangles, dtype=np.int64).reshape(-1, 3), offset


# ── Geometry helpers ─────────────────────────────────────────────────────


def _face_geometry(vertices: np.ndarray, faces: np.ndarray):
    """Return face centroids, unit normals and areas."""
    corners = vertices[faces]
    cross = np.cross(corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0])
    length = np.linalg.norm(cross, axis=1)
    normals = cross / np.maximum(length, 1e-12)[:, None]
    return corners.mean(axis=1), normals, 0.5 * length


def _to_z_up(vertices: np.ndarray, up_axis: str) -> np.ndarray:
    if up_axis == "z":
        return vertices.copy()
    if up_axis == "y":
        # +90 deg about x: (x, y, z) -> (x, -z, y). Right-handed, y becomes z.
        return np.stack([vertices[:, 0], -vertices[:, 2], vertices[:, 1]], axis=1)
    raise ScanError(f"up_axis must be 'y' or 'z', not {up_axis!r}")


def _component_filter(
    vertices: np.ndarray, faces: np.ndarray, areas: np.ndarray, min_area: float
) -> np.ndarray:
    """Keep faces whose connected piece has at least ``min_area``.

    Scanners write chunks with duplicated seam vertices, so vertices are
    welded at 1 mm for the connectivity test only.
    """
    _, welded = np.unique(
        np.round(vertices / 0.001).astype(np.int64), axis=0, return_inverse=True
    )
    welded = welded.ravel()
    wf = welded[faces]
    edges = np.concatenate([wf[:, [0, 1]], wf[:, [1, 2]], wf[:, [2, 0]]])
    count = int(welded.max()) + 1
    graph = coo_matrix(
        (np.ones(len(edges), dtype=np.int8), (edges[:, 0], edges[:, 1])),
        shape=(count, count),
    )
    _, labels = connected_components(graph, directed=False)
    face_label = labels[wf[:, 0]]
    piece_area = np.bincount(face_label, weights=areas)
    return piece_area[face_label] >= min_area


def _wall_yaw(normals: np.ndarray, areas: np.ndarray) -> float:
    """Dominant wall direction modulo 90 deg, in (-pi/4, pi/4]."""
    walls = np.abs(normals[:, 2]) < 0.2
    if not walls.any():
        return 0.0
    angle = 4.0 * np.arctan2(normals[walls, 1], normals[walls, 0])
    weight = areas[walls]
    return float(math.atan2(np.sum(weight * np.sin(angle)), np.sum(weight * np.cos(angle))) / 4.0)


def _rotate_z(vertices: np.ndarray, yaw: float) -> np.ndarray:
    c, s = math.cos(yaw), math.sin(yaw)
    out = vertices.copy()
    out[:, 0] = c * vertices[:, 0] - s * vertices[:, 1]
    out[:, 1] = s * vertices[:, 0] + c * vertices[:, 1]
    return out


def _cell_median(cells: np.ndarray, values: np.ndarray, size: int) -> np.ndarray:
    """Median of ``values`` per flat cell index; NaN where a cell is empty."""
    out = np.full(size, np.nan)
    if not len(cells):
        return out
    order = np.lexsort((values, cells))
    cells, values = cells[order], values[order]
    unique, start, counts = np.unique(cells, return_index=True, return_counts=True)
    out[unique] = values[start + (counts - 1) // 2]
    return out


def _fill_nearest(grid: np.ndarray) -> np.ndarray:
    missing = np.isnan(grid)
    if missing.all():
        raise ScanError("no floor found in the scan")
    if not missing.any():
        return grid
    _, (rows, cols) = ndimage.distance_transform_edt(missing, return_indices=True)
    return grid[rows, cols]


def _chunk_labels(vertex_count: int, faces: np.ndarray) -> np.ndarray:
    """Per-face label of the scanner's mesh chunks (unwelded connectivity).

    Scanners write the mesh as chunks with duplicated seam vertices, and
    drift is mostly constant within a chunk: each was fused at one moment.
    """
    edges = np.concatenate([faces[:, [0, 1]], faces[:, [1, 2]], faces[:, [2, 0]]])
    graph = coo_matrix(
        (np.ones(len(edges), dtype=np.int8), (edges[:, 0], edges[:, 1])),
        shape=(vertex_count, vertex_count),
    )
    _, labels = connected_components(graph, directed=False)
    return labels[faces[:, 0]]


def _level_floor(
    vertices: np.ndarray, faces: np.ndarray, options: dict[str, Any]
) -> tuple[np.ndarray, dict[str, Any]]:
    """Shift vertices so the floor becomes z = 0.

    1. A coarse floor height map (per-cell median of upward faces near the
       dominant floor height, median-filtered) separates floor from
       furniture tops.
    2. Every scan chunk with enough floor is shifted by its own height map,
       built, hole-filled and median-filtered from that chunk's floor only.
       One shared map cannot do this: where one chunk's floor pokes into
       another's as a small patch, the filter takes the neighbour's level
       and the patch stays raised. Chunks without floor (walls,
       furniture) follow the coarse map.

    Drift can also leave a lump inside one chunk, where the scanner fused
    the floor from two passes at different heights. That is geometry like
    any low object, so it is reported (``_find_low_bumps``), not removed.
    """
    centroids, normals, areas = _face_geometry(vertices, faces)
    up = normals[:, 2] > 0.9
    if not up.any():
        raise ScanError("no upward-facing surfaces; check up_axis")
    # Reference: the height holding the most upward-facing area.
    z_up = centroids[up, 2]
    bins = np.arange(z_up.min(), z_up.max() + 0.04, 0.02)
    histogram, edges = np.histogram(z_up, bins=bins, weights=areas[up])
    reference = float(edges[np.argmax(histogram)] + 0.01)

    cell = float(options["floor_cell"])
    lo = vertices[:, :2].min(axis=0) - cell
    shape = tuple(np.ceil((vertices[:, :2].max(axis=0) + cell - lo) / cell).astype(int) + 1)
    ij = np.floor((centroids[:, :2] - lo) / cell).astype(np.int64)
    flat = ij[:, 0] * shape[1] + ij[:, 1]
    size = int(options["floor_filter_cells"])

    def height_map(z: np.ndarray, candidates: np.ndarray) -> np.ndarray:
        grid = _cell_median(flat[candidates], z[candidates], shape[0] * shape[1])
        grid = _fill_nearest(grid.reshape(shape))
        return ndimage.median_filter(grid, size=size, mode="nearest")

    def sample(grid: np.ndarray, xy: np.ndarray) -> np.ndarray:
        coords = ((xy - lo) / cell - 0.5).T
        return ndimage.map_coordinates(grid, coords, order=1, mode="nearest")

    z = centroids[:, 2]
    xy = centroids[:, :2]
    coarse = height_map(z, up & (np.abs(z - reference) < 0.25))
    floor = up & (np.abs(z - sample(coarse, xy)) < 0.15)

    # Floor chunks get their own height map, filled and filtered only with
    # their own floor; other chunks (walls, furniture) follow the coarse map.
    shift = sample(coarse, vertices[:, :2])
    chunk = _chunk_labels(len(vertices), faces)
    floor_area = np.bincount(chunk[floor], weights=areas[floor], minlength=chunk.max() + 1)
    floor_chunks = np.flatnonzero(floor_area >= float(options["min_chunk_floor_area"]))
    vertex_chunk = np.full(len(vertices), -1, dtype=np.int64)
    vertex_chunk[faces.ravel()] = np.repeat(chunk, 3)
    chunk_floor = np.zeros(len(faces), dtype=bool)
    for label in floor_chunks:
        mine = chunk == label
        own = height_map(z, floor & mine)
        # Second pass: drop low furniture tops that sat inside the band.
        refined = floor & mine & (np.abs(z - sample(own, xy)) < 0.05)
        if refined.any():
            own = height_map(z, refined)
        chunk_floor |= refined
        members = vertex_chunk == label
        shift[members] = sample(own, vertices[members, :2])
    leveled = vertices.copy()
    leveled[:, 2] -= shift

    before = centroids[chunk_floor, 2]
    after = _face_geometry(leveled, faces)[0][chunk_floor, 2]
    stats = {
        "reference_height": reference,
        "grid_cell": cell,
        "floor_chunks": int(len(floor_chunks)),
        "correction_percentiles": {
            str(p): float(v - reference)
            for p, v in zip((1, 50, 99), np.percentile(shift[vertex_chunk >= 0], (1, 50, 99)))
        },
        "floor_area": float(areas[chunk_floor].sum()),
        "floor_rms_before": float(np.sqrt(np.mean((before - reference) ** 2))),
        "floor_rms_after": float(np.sqrt(np.mean(after**2))),
    }
    return leveled, stats


def _vertex_normals(vertices: np.ndarray, faces: np.ndarray) -> np.ndarray:
    corners = vertices[faces]
    cross = np.cross(corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0])
    normals = np.zeros_like(vertices)
    for k in range(3):
        np.add.at(normals, faces[:, k], cross)
    length = np.linalg.norm(normals, axis=1)
    normals[length < 1e-12] = (0.0, 0.0, 1.0)
    return normals / np.maximum(length, 1e-12)[:, None]


def _compact(vertices: np.ndarray, faces: np.ndarray):
    used, remap = np.unique(faces, return_inverse=True)
    return used, remap.reshape(faces.shape)


def _cluster_decimate(
    vertices: np.ndarray, faces: np.ndarray, cell: float
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Merge vertices per voxel and return the surviving source face indices."""
    _, cluster = np.unique(
        np.floor(vertices / cell).astype(np.int64), axis=0, return_inverse=True
    )
    cluster = cluster.ravel()
    count = int(cluster.max()) + 1
    centers = np.zeros((count, 3))
    np.add.at(centers, cluster, vertices)
    centers /= np.bincount(cluster, minlength=count)[:, None]
    merged = cluster[faces]
    keep = (
        (merged[:, 0] != merged[:, 1])
        & (merged[:, 1] != merged[:, 2])
        & (merged[:, 2] != merged[:, 0])
    )
    merged = merged[keep]
    # Drop duplicates, regardless of winding.
    _, first = np.unique(np.sort(merged, axis=1), axis=0, return_index=True)
    first = np.sort(first)
    merged = merged[first]
    used, remapped = _compact(centers, merged)
    return centers[used], remapped, np.flatnonzero(keep)[first]


# ── Colour ───────────────────────────────────────────────────────────────


def _detect_uncolored(colors: np.ndarray) -> np.ndarray | None:
    unique, counts = np.unique(colors, axis=0, return_counts=True)
    top = int(np.argmax(counts))
    if counts[top] > 0.05 * len(colors):
        return unique[top]
    return None


def _value_noise(points: np.ndarray, seed: int) -> np.ndarray:
    """Multi-octave 3D value noise, roughly zero-mean and unit-std."""
    rng = np.random.default_rng(seed)
    total = np.zeros(len(points))
    for scale, weight in ((0.60, 0.35), (0.20, 0.35), (0.06, 0.30)):
        table = rng.standard_normal((61, 67, 71))
        grid = points / scale
        base = np.floor(grid).astype(np.int64)
        frac = grid - base
        frac = frac * frac * (3.0 - 2.0 * frac)
        octave = np.zeros(len(points))
        for dx in (0, 1):
            for dy in (0, 1):
                for dz in (0, 1):
                    w = (
                        (frac[:, 0] if dx else 1.0 - frac[:, 0])
                        * (frac[:, 1] if dy else 1.0 - frac[:, 1])
                        * (frac[:, 2] if dz else 1.0 - frac[:, 2])
                    )
                    octave += w * table[
                        (base[:, 0] + dx) % 61, (base[:, 1] + dy) % 67, (base[:, 2] + dz) % 71
                    ]
        total += weight * octave / max(octave.std(), 1e-9)
    return total / max(total.std(), 1e-9)


def _face_colors(
    mesh_colors: np.ndarray | None,
    faces: np.ndarray,
    centroids: np.ndarray,
    is_floor: np.ndarray,
    uncolored: np.ndarray | None,
    seed: int,
    jitter: float,
) -> tuple[np.ndarray, np.ndarray]:
    """sRGB face colours (0..1) and the mask of procedurally coloured faces."""
    if mesh_colors is None:
        valid = np.zeros(faces.shape, dtype=bool)
        sums = np.zeros((len(faces), 3))
    else:
        corner = mesh_colors[faces].astype(np.float64) / 255.0
        valid = np.ones(faces.shape, dtype=bool)
        if uncolored is not None:
            valid = ~np.all(mesh_colors[faces] == uncolored, axis=2)
        sums = (corner * valid[..., None]).sum(axis=1)
    counts = valid.sum(axis=1)
    colors = sums / np.maximum(counts, 1)[:, None]

    procedural = counts == 0
    rng = np.random.default_rng(seed + 1)
    scanned = ~procedural
    colors[scanned] *= 1.0 + jitter * rng.standard_normal((int(scanned.sum()), 1))
    colors[scanned] = np.clip(colors[scanned], 0.0, 1.0)
    if procedural.any():
        base = np.where(is_floor[procedural, None], FLOOR_COLOR, WALL_COLOR)
        shade = 1.0 + 0.22 * _value_noise(centroids[procedural], seed)
        shade += 0.06 * rng.standard_normal(int(procedural.sum()))
        colors[procedural] = np.clip(base * shade[:, None], 0.0, 1.0)
    return colors, procedural


def _quantize(colors: np.ndarray, size: int, seed: int) -> tuple[np.ndarray, np.ndarray]:
    rng = np.random.default_rng(seed)
    sample = colors
    if len(colors) > 200_000:
        sample = colors[rng.choice(len(colors), 200_000, replace=False)]
    k = min(size, len(np.unique(sample, axis=0)))
    palette, _ = kmeans2(sample, k, minit="++", seed=rng)
    _, labels = cKDTree(palette).query(colors)
    return palette, labels


# ── Spawn ────────────────────────────────────────────────────────────────


def _surface_points(corners: np.ndarray, spacing: float) -> np.ndarray:
    """Points covering each triangle at most ``spacing`` apart (corners kept)."""
    edges = np.stack([
        np.linalg.norm(corners[:, 1] - corners[:, 0], axis=1),
        np.linalg.norm(corners[:, 2] - corners[:, 1], axis=1),
        np.linalg.norm(corners[:, 0] - corners[:, 2], axis=1),
    ], axis=1)
    steps = np.clip(np.ceil(edges.max(axis=1) / spacing), 1, 64).astype(int)
    points = [corners.reshape(-1, 3), corners.mean(axis=1)]
    for n in np.unique(steps[steps > 1]):
        i, j = np.meshgrid(np.arange(n + 1), np.arange(n + 1), indexing="ij")
        keep = i + j <= n
        weights = np.stack([i[keep], j[keep], n - i[keep] - j[keep]], axis=1) / n
        points.append(np.einsum("wk,tkd->twd", weights, corners[steps == n]).reshape(-1, 3))
    return np.concatenate(points)


def _find_low_bumps(
    vertices: np.ndarray,
    faces: np.ndarray,
    floor_clearance: float,
    max_height: float = 0.15,
    cell: float = 0.05,
) -> list[dict[str, Any]]:
    """Isolated low geometry on the floor, largest first.

    Patches between floor_clearance and max_height that are not part of a
    wall or furniture (no tall geometry within 15 cm). The gait clears
    20 mm, so each one blocks the robot. Drift artifacts in the scan look
    exactly like this; so do shoes and door sills.
    """
    corners = vertices[faces]
    top = corners[:, :, 2].max(axis=1)
    lo = vertices[:, :2].min(axis=0) - cell
    shape = tuple(np.ceil((vertices[:, :2].max(axis=0) + cell - lo) / cell).astype(int) + 1)

    def rasterize(mask: np.ndarray) -> np.ndarray:
        grid = np.zeros(shape, dtype=bool)
        points = _surface_points(corners[mask], cell / 2)
        ij = np.floor((points[:, :2] - lo) / cell).astype(int)
        grid[ij[:, 0], ij[:, 1]] = True
        return grid

    low = rasterize((top >= floor_clearance) & (top < max_height))
    tall = ndimage.binary_dilation(rasterize(top >= max_height), iterations=3)
    labels, count = ndimage.label(low & ~tall)
    bumps = []
    for index, region in enumerate(ndimage.find_objects(labels), start=1):
        cells = labels[region] == index
        if cells.sum() < 4:
            continue
        ij = np.argwhere(cells) + [region[0].start, region[1].start]
        center = lo + (ij.mean(axis=0) + 0.5) * cell
        # Padded by a cell, so the box can be passed to flatten_regions as is.
        x0, y0 = lo + (ij.min(axis=0) - 1) * cell
        x1, y1 = lo + (ij.max(axis=0) + 2) * cell
        near = (
            (corners[:, :, 0].mean(axis=1) >= x0) & (corners[:, :, 0].mean(axis=1) <= x1)
            & (corners[:, :, 1].mean(axis=1) >= y0) & (corners[:, :, 1].mean(axis=1) <= y1)
            & (top < max_height)
        )
        bumps.append({
            "center": [round(float(center[0]), 3), round(float(center[1]), 3)],
            "box": [round(float(v), 3) for v in (x0, y0, x1, y1)],
            "area": round(float(cells.sum() * cell * cell), 4),
            "max_height": round(float(top[near].max()), 3) if near.any() else None,
        })
    return sorted(bumps, key=lambda bump: -bump["area"])


def _pick_spawn(
    vertices: np.ndarray,
    faces: np.ndarray,
    floor_faces: np.ndarray,
    obstacle_faces: np.ndarray,
    cell: float = 0.05,
) -> dict[str, Any]:
    """The free floor point farthest from obstacles and floor holes."""
    lo = vertices[:, :2].min(axis=0) - 0.5
    shape = tuple(np.ceil((vertices[:, :2].max(axis=0) + 0.5 - lo) / cell).astype(int))

    def rasterize(face_mask: np.ndarray) -> np.ndarray:
        grid = np.zeros(shape, dtype=bool)
        points = _surface_points(vertices[faces[face_mask]], cell / 2)
        ij = np.floor((points[:, :2] - lo) / cell).astype(int)
        grid[ij[:, 0], ij[:, 1]] = True
        return grid

    floor = ndimage.binary_closing(rasterize(floor_faces), iterations=2)
    obstacle = ndimage.binary_dilation(rasterize(obstacle_faces), iterations=1)
    free = floor & ~obstacle
    if not free.any():
        raise ScanError("no free floor to spawn on; pass a spawn override")
    clearance = ndimage.distance_transform_edt(free) * cell
    i, j = np.unravel_index(int(np.argmax(clearance)), shape)
    x, y = lo + (np.array([i, j]) + 0.5) * cell

    # Face the direction with the longest free run (16 headings).
    best_yaw, best_run = 0.0, -1.0
    for heading in np.arange(16) * (2.0 * math.pi / 16):
        run = 0.0
        while run < 20.0:
            px = x + (run + cell) * math.cos(heading)
            py = y + (run + cell) * math.sin(heading)
            ci, cj = int((px - lo[0]) / cell), int((py - lo[1]) / cell)
            if not (0 <= ci < shape[0] and 0 <= cj < shape[1]) or not free[ci, cj]:
                break
            run += cell
        if run > best_run + 1e-9:
            best_yaw, best_run = float(heading), run
    return {
        "position": [float(x), float(y), SPAWN_HEIGHT],
        "yaw": best_yaw,
        "clearance": float(clearance[i, j]),
        "free_run": best_run,
        "_grid": (free, lo, cell, floor, obstacle),
    }


# ── Writers ──────────────────────────────────────────────────────────────


def _write_visual_obj(
    path: Path,
    vertices: np.ndarray,
    normals: np.ndarray,
    faces: np.ndarray,
    labels: np.ndarray,
    palette: np.ndarray,
) -> None:
    mtl = path.with_suffix(".mtl")
    with mtl.open("w", encoding="ascii") as stream:
        for k, (r, g, b) in enumerate(palette):
            stream.write(
                f"newmtl c{k:03d}\nKa {r:.4f} {g:.4f} {b:.4f}\n"
                f"Kd {r:.4f} {g:.4f} {b:.4f}\nKs 0 0 0\nd 1\nillum 1\n\n"
            )
    with path.open("w", encoding="ascii") as stream:
        stream.write(f"# Visual Paws scan world (generator v{GENERATOR_VERSION})\n")
        stream.write(f"mtllib {mtl.name}\n")
        np.savetxt(stream, vertices, fmt="v %.4f %.4f %.4f")
        np.savetxt(stream, normals, fmt="vn %.3f %.3f %.3f")
        # One object per material: gz-common's OBJ loader gives each shape
        # one material, so mixed-material shapes would lose their colours.
        order = np.argsort(labels, kind="stable")
        sorted_labels = labels[order]
        starts = np.flatnonzero(np.r_[True, sorted_labels[1:] != sorted_labels[:-1]])
        ends = np.r_[starts[1:], len(order)]
        for start, end in zip(starts, ends):
            k = int(sorted_labels[start])
            stream.write(f"o c{k:03d}\nusemtl c{k:03d}\n")
            group = faces[order[start:end]] + 1
            np.savetxt(stream, np.repeat(group, 2, axis=1), fmt="f %d//%d %d//%d %d//%d")


def _write_collision_obj(path: Path, vertices: np.ndarray, faces: np.ndarray) -> None:
    with path.open("w", encoding="ascii") as stream:
        stream.write(f"# Visual Paws scan world collision (generator v{GENERATOR_VERSION})\n")
        np.savetxt(stream, vertices, fmt="v %.4f %.4f %.4f")
        # DART drops (and gz-sim then crashes on) mesh shapes without
        # per-vertex normals, even for collision-only use.
        np.savetxt(stream, _vertex_normals(vertices, faces), fmt="vn %.3f %.3f %.3f")
        np.savetxt(stream, np.repeat(faces + 1, 2, axis=1), fmt="f %d//%d %d//%d %d//%d")


def _write_ground_obj(path: Path, bounds: np.ndarray, z: float, tile: float) -> None:
    (x0, y0), (x1, y1) = bounds
    corners = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
    lines = [f"v {x:.4f} {y:.4f} {z:.4f}\n" for x, y in corners]
    lines += [f"vt {x / tile:.4f} {y / tile:.4f}\n" for x, y in corners]
    lines += ["vn 0 0 1\n", "f 1/1/1 2/2/1 3/3/1\n", "f 1/1/1 3/3/1 4/4/1\n"]
    path.write_text("".join(lines), encoding="ascii")


def _text(parent: ET.Element, tag: str, value: Any) -> ET.Element:
    element = ET.SubElement(parent, tag)
    element.text = str(value)
    return element


def _mesh_geometry(parent: ET.Element, path: Path) -> None:
    mesh = ET.SubElement(ET.SubElement(parent, "geometry"), "mesh")
    _text(mesh, "uri", path.as_uri())


def _build_world_sdf(
    name: str,
    visual: Path,
    collision: Path,
    ground_visual: Path,
    ground_texture: Path,
    bounds: np.ndarray,
    physics_step_size: float,
) -> ET.Element:
    sdf = ET.Element("sdf", {"version": "1.10"})
    world = ET.SubElement(sdf, "world", {"name": name})

    step_name = f"{physics_step_size * 1000:g}ms"
    physics = ET.SubElement(world, "physics", {"name": step_name, "type": "ignored"})
    _text(physics, "max_step_size", str(physics_step_size))
    _text(physics, "real_time_factor", "1.0")
    _text(physics, "real_time_update_rate", f"{1 / physics_step_size:g}")
    _text(ET.SubElement(physics, "dart"), "collision_detector", "bullet")
    for filename, plugin in (
        ("gz-sim-physics-system", "gz::sim::systems::Physics"),
        ("gz-sim-user-commands-system", "gz::sim::systems::UserCommands"),
        ("gz-sim-scene-broadcaster-system", "gz::sim::systems::SceneBroadcaster"),
        ("gz-sim-contact-system", "gz::sim::systems::Contact"),
        ("gz-sim-imu-system", "gz::sim::systems::Imu"),
        ("gz-sim-forcetorque-system", "gz::sim::systems::ForceTorque"),
    ):
        ET.SubElement(world, "plugin", {"filename": filename, "name": plugin})
    sensors = ET.SubElement(
        world, "plugin",
        {"filename": "gz-sim-sensors-system", "name": "gz::sim::systems::Sensors"},
    )
    _text(sensors, "render_engine", "ogre2")

    # Indoors under a scanned ceiling: shadow-casting sunlight would leave
    # every room dark, so lights are shadowless with a strong ambient term.
    # Levels were set so rendered floor colours match the scan's.
    scene = ET.SubElement(world, "scene")
    _text(scene, "background", SKY_COLOR)
    _text(scene, "ambient", "0.38 0.38 0.38 1")
    _text(scene, "shadows", "false")
    for light_name, diffuse, direction in (
        ("key", "0.50 0.49 0.47 1", "-0.4 0.25 -0.88"),
        ("fill", "0.24 0.24 0.27 1", "0.5 -0.35 -0.8"),
    ):
        light = ET.SubElement(world, "light", {"type": "directional", "name": light_name})
        _text(light, "cast_shadows", "false")
        _text(light, "pose", "0 0 10 0 0 0")
        _text(light, "diffuse", diffuse)
        _text(light, "specular", "0.05 0.05 0.05 1")
        _text(light, "direction", direction)

    # Ground: flat collision box with its top at z = 0, and a textured
    # visual plane just below the snapped scan floor, showing through holes.
    (x0, y0), (x1, y1) = bounds
    ground = ET.SubElement(world, "model", {"name": "ground"})
    _text(ground, "static", "true")
    link = ET.SubElement(ground, "link", {"name": "link"})
    box_collision = ET.SubElement(link, "collision", {"name": "collision"})
    _text(box_collision, "pose", f"{(x0 + x1) / 2:.4f} {(y0 + y1) / 2:.4f} -0.1 0 0 0")
    box = ET.SubElement(ET.SubElement(box_collision, "geometry"), "box")
    _text(box, "size", f"{x1 - x0:.4f} {y1 - y0:.4f} 0.2")
    friction = ET.SubElement(ET.SubElement(ET.SubElement(box_collision, "surface"), "friction"), "ode")
    _text(friction, "mu", "1.0")
    _text(friction, "mu2", "1.0")
    ground_vis = ET.SubElement(link, "visual", {"name": "visual"})
    _mesh_geometry(ground_vis, ground_visual)
    material = ET.SubElement(ground_vis, "material")
    _text(material, "ambient", "1 1 1 1")
    _text(material, "diffuse", "1 1 1 1")
    _text(material, "specular", "0.05 0.05 0.05 1")
    metal = ET.SubElement(ET.SubElement(material, "pbr"), "metal")
    _text(metal, "albedo_map", str(ground_texture))
    _text(metal, "metalness", "0.0")
    _text(metal, "roughness", "0.9")

    scan = ET.SubElement(world, "model", {"name": "scan"})
    _text(scan, "static", "true")
    link = ET.SubElement(scan, "link", {"name": "link"})
    scan_collision = ET.SubElement(link, "collision", {"name": "collision"})
    _mesh_geometry(scan_collision, collision)
    friction = ET.SubElement(ET.SubElement(ET.SubElement(scan_collision, "surface"), "friction"), "ode")
    _text(friction, "mu", "0.8")
    _text(friction, "mu2", "0.8")
    _mesh_geometry(ET.SubElement(link, "visual", {"name": "visual"}), visual)
    return sdf


def _write_preview(path: Path, spawn: dict[str, Any], bumps: list[dict[str, Any]]) -> None:
    free, lo, cell, floor, obstacle = spawn["_grid"]
    image = np.full(free.shape + (3,), 255, dtype=np.uint8)
    image[floor] = (200, 220, 200)
    image[obstacle] = (60, 60, 60)
    image[free] = (150, 200, 150)
    for bump in bumps:
        x0, y0, x1, y1 = bump["box"]
        i0, j0 = np.floor((np.array([x0, y0]) - lo) / cell).astype(int)
        i1, j1 = np.ceil((np.array([x1, y1]) - lo) / cell).astype(int)
        image[max(i0, 0):i1, max(j0, 0):j1] = (240, 150, 20)
    x, y = spawn["position"][:2]
    i, j = int((x - lo[0]) / cell), int((y - lo[1]) / cell)
    for r in range(-4, 5):
        for c in range(-4, 5):
            if r * r + c * c <= 16 and 0 <= i + r < free.shape[0] and 0 <= j + c < free.shape[1]:
                image[i + r, j + c] = (220, 30, 30)
    for step in range(1, 16):
        hi = int(i + step * math.cos(spawn["yaw"]))
        hj = int(j + step * math.sin(spawn["yaw"]))
        if 0 <= hi < free.shape[0] and 0 <= hj < free.shape[1]:
            image[hi, hj] = (220, 30, 30)
    # Rows are x, columns y; transpose and flip so +x is right and +y is up.
    Image.fromarray(np.ascontiguousarray(image.transpose(1, 0, 2)[::-1])).save(path)


# ── Entry point ──────────────────────────────────────────────────────────


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def sidecar_path(scan_path: str | Path) -> Path:
    """Per-scan options file: ``house.ply`` -> ``house.yaml`` next to it."""
    return Path(scan_path).with_suffix(".yaml")


def resolve_options(
    overrides: dict[str, Any] | None = None, scan_path: str | Path | None = None
) -> dict[str, Any]:
    """Defaults, then the scan's sidecar YAML (if any), then ``overrides``.

    The sidecar keeps settings that belong to one scan (flatten regions,
    spawn) next to it, outside the repository.
    """
    layers = []
    if scan_path is not None and sidecar_path(scan_path).is_file():
        sidecar = yaml.safe_load(sidecar_path(scan_path).read_text(encoding="utf-8")) or {}
        if not isinstance(sidecar, dict):
            raise ScanError(f"{sidecar_path(scan_path)} must be a mapping")
        layers.append(sidecar)
    layers.append(overrides or {})
    options = dict(DEFAULT_OPTIONS)
    for layer in layers:
        for key, value in layer.items():
            if key not in options:
                raise ScanError(f"unknown option {key!r}")
            options[key] = value
    step = options["physics_step_size"]
    if type(step) not in (int, float) or not math.isfinite(step) or step <= 0:
        raise ScanError("physics_step_size must be a finite positive duration in seconds")
    visual_cell = options["visual_cell"]
    if not isinstance(visual_cell, (float, int)) or not math.isfinite(visual_cell) or visual_cell < 0:
        raise ScanError("visual_cell must be a finite non-negative distance in metres")
    return options


def generate_scan_world(
    scan_path: str | Path,
    output_dir: str | Path,
    options: dict[str, Any] | None = None,
    force: bool = False,
) -> dict[str, Any]:
    """Generate (or reuse) a world directory for ``scan_path``.

    Returns the paths, the spawn pose and whether the cached world was
    reused. The cache is keyed on the scan's hash, the options, the
    generator version and the output directory (the SDF holds absolute
    paths, so a world moved elsewhere is regenerated).
    """
    scan_path = Path(scan_path).resolve()
    output = Path(output_dir).resolve()
    options = resolve_options(options, scan_path)
    if not scan_path.is_file():
        raise ScanError(f"scan not found: {scan_path}")
    scan_hash = _sha256(scan_path)
    cache_key = hashlib.sha256(
        json.dumps(
            [GENERATOR_VERSION, scan_hash, options, str(output)], sort_keys=True
        ).encode()
    ).hexdigest()
    manifest_path = output / "manifest.json"
    world_path = output / "world.sdf"
    if not force and manifest_path.is_file() and world_path.is_file():
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
        if manifest.get("cache_key") == cache_key:
            return {"world": world_path, "manifest": manifest_path, "spawn": manifest["spawn"], "reused": True}

    output.mkdir(parents=True, exist_ok=True)
    mesh = read_ply(scan_path)
    vertices = _to_z_up(mesh.vertices, options["up_axis"])
    faces = mesh.faces
    report: dict[str, Any] = {"input_vertices": len(vertices), "input_faces": len(faces)}

    _, normals, areas = _face_geometry(vertices, faces)
    nondegenerate = areas > 1e-10
    keep = nondegenerate & _component_filter(vertices, faces, areas, float(options["min_component_area"]))
    report["degenerate_faces"] = int((~nondegenerate).sum())
    report["fragment_faces_removed"] = int((nondegenerate & ~keep).sum())
    faces = faces[keep]
    normals, areas = normals[keep], areas[keep]

    yaw = _wall_yaw(normals, areas) if options["align_walls"] else 0.0
    vertices = _rotate_z(vertices, -yaw)
    report["wall_alignment_yaw_rad"] = -yaw

    vertices, report["floor"] = _level_floor(vertices, faces, options)
    for x0, y0, x1, y1 in options["flatten_regions"]:
        inside = (
            (vertices[:, 0] >= x0) & (vertices[:, 0] <= x1)
            & (vertices[:, 1] >= y0) & (vertices[:, 1] <= y1)
            & (vertices[:, 2] < float(options["flatten_max_height"]))
        )
        vertices[inside, 2] = 0.0

    # Snap the floor and drop what lies below it.
    centroids, normals, areas = _face_geometry(vertices, faces)
    snap = float(options["floor_snap"])
    floor_faces = (normals[:, 2] > 0.9) & np.all(np.abs(vertices[faces][:, :, 2]) < snap, axis=1)
    vertices[np.unique(faces[floor_faces]), 2] = 0.0
    below = vertices[faces][:, :, 2].max(axis=1) < -snap
    report["below_floor_faces_removed"] = int(below.sum())
    faces, floor_faces, centroids = faces[~below], floor_faces[~below], centroids[~below]
    used, faces = _compact(vertices, faces)
    vertices = vertices[used]
    colors = mesh.colors[used] if mesh.colors is not None else None

    # Colour.
    uncolored = options["uncolored_rgb"]
    if uncolored is None and colors is not None:
        uncolored = _detect_uncolored(colors)
    uncolored = None if uncolored is None else np.asarray(uncolored, dtype=np.uint8)
    face_rgb, procedural = _face_colors(
        colors, faces, centroids, floor_faces, uncolored, int(options["seed"]),
        float(options["color_jitter"]),
    )
    palette, labels = _quantize(face_rgb, int(options["palette_size"]), int(options["seed"]))
    report["uncolored_rgb"] = None if uncolored is None else uncolored.tolist()
    report["procedural_face_fraction"] = float(procedural.mean())
    report["palette_size"] = len(palette)

    # Collision: above the floor, within the robot's reach, decimated.
    z = vertices[faces][:, :, 2]
    solid = (z.max(axis=1) >= float(options["floor_clearance"])) & (
        z.min(axis=1) <= float(options["collision_max_height"])
    )
    collision_vertices, collision_faces, _ = _cluster_decimate(
        vertices, faces[solid], float(options["collision_cell"])
    )
    visual_vertices, visual_faces = vertices, faces
    if options["visual_cell"] > 0:
        visual_vertices, visual_faces, source_faces = _cluster_decimate(
            vertices, faces, options["visual_cell"]
        )
        if not len(visual_faces):
            raise ScanError("visual_cell collapsed the whole visual mesh; choose a smaller cell")
        labels = labels[source_faces]
    report["visual_faces"] = len(visual_faces)
    report["collision_faces"] = len(collision_faces)

    # Spawn.
    # Anything above floor_clearance counts: the gait clears only 20 mm.
    obstacle = solid & (z.min(axis=1) <= 0.6)
    spawn = _pick_spawn(vertices, faces, floor_faces, obstacle)
    if options["spawn"] is not None:
        sx, sy, syaw = (float(v) for v in options["spawn"])
        spawn.update(position=[sx, sy, SPAWN_HEIGHT], yaw=syaw, clearance=None, free_run=None)

    # Write.
    margin = 1.0
    bounds = np.stack([vertices[:, :2].min(axis=0) - margin, vertices[:, :2].max(axis=0) + margin])
    visual_path = output / "scan_visual.obj"
    collision_path = output / "scan_collision.obj"
    ground_path = output / "ground.obj"
    texture_path = output / "ground.png"
    # Gazebo's ogre2 cameras output material colours without a gamma
    # stage, so the scan's sRGB values go into the MTL as they are
    # (converting to linear rendered visibly darker and oversaturated).
    _write_visual_obj(
        visual_path, visual_vertices, _vertex_normals(visual_vertices, visual_faces),
        visual_faces, labels, palette
    )
    _write_collision_obj(collision_path, collision_vertices, collision_faces)
    _write_ground_obj(ground_path, bounds, -0.003, tile=2.0)
    Image.fromarray(
        noise_texture(int(options["seed"]) + 7, FLOOR_COLOR, 1024, 0.45)
    ).save(texture_path, compress_level=6)
    world_name = "scan_" + "".join(ch if ch.isalnum() else "_" for ch in scan_path.stem)
    world = _build_world_sdf(
        world_name, visual_path, collision_path, ground_path, texture_path, bounds,
        options["physics_step_size"],
    )
    ET.indent(world, space="  ")
    ET.ElementTree(world).write(world_path, encoding="utf-8", xml_declaration=True)
    preview_path = output / "preview.png"
    bumps = _find_low_bumps(vertices, faces, float(options["floor_clearance"]))
    report["low_bumps"] = bumps
    _write_preview(preview_path, spawn, bumps)

    spawn.pop("_grid")
    manifest = {
        "generator_version": GENERATOR_VERSION,
        "cache_key": cache_key,
        "scan": {"path": str(scan_path), "sha256": scan_hash},
        "options": options,
        "world_name": world_name,
        "bounds": bounds.tolist(),
        "spawn": spawn,
        "report": report,
        "files": {
            p.name: _sha256(p)
            for p in (world_path, visual_path, visual_path.with_suffix(".mtl"),
                      collision_path, ground_path, texture_path, preview_path)
        },
    }
    manifest_path.write_text(json.dumps(manifest, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    return {"world": world_path, "manifest": manifest_path, "spawn": spawn, "reused": False}
