"""Tests for scan (PLY) -> Gazebo world conversion."""

import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from quadruped_gazebo.scan_world import (
    ScanError,
    generate_scan_world,
    read_ply,
)


SENTINEL = (158, 158, 163)
YAW = math.radians(20.0)
STEP = 0.06  # Drift step between the two floor halves (above floor_snap).
FLOOR_Z = -1.6  # Scanner origin at eye height, as phone scans have it.


def _grid(x0, x1, y0, y1, z, step=0.1):
    """Upward-facing triangle grid in z-up coordinates."""
    xs = np.arange(x0, x1 + 1e-9, step)
    ys = np.arange(y0, y1 + 1e-9, step)
    gx, gy = np.meshgrid(xs, ys, indexing="ij")
    vertices = np.stack([gx.ravel(), gy.ravel(), np.full(gx.size, z)], axis=1)
    n = len(ys)
    faces = []
    for i in range(len(xs) - 1):
        for j in range(n - 1):
            a, b, c, d = i * n + j, (i + 1) * n + j, (i + 1) * n + j + 1, i * n + j + 1
            faces += [(a, b, c), (a, c, d)]
    return vertices, np.asarray(faces)


def _quad(p0, p1, p2, p3):
    return np.asarray([p0, p1, p2, p3], float), np.asarray([(0, 1, 2), (0, 2, 3)])


def _box(cx, cy, z0, size, height):
    h = size / 2
    corners = np.asarray(
        [(cx + sx * h, cy + sy * h, z0 + sz * height) for sz in (0, 1) for sy in (-1, 1) for sx in (-1, 1)]
    )
    faces = [(0, 2, 1), (1, 2, 3), (4, 5, 6), (5, 7, 6), (0, 1, 5), (0, 5, 4),
             (2, 6, 7), (2, 7, 3), (0, 4, 6), (0, 6, 2), (1, 3, 7), (1, 7, 5)]
    return corners, np.asarray(faces)


def _scene():
    """A 4 m x 4 m room, z-up, before the y-up export and the yaw."""
    parts = [
        # Left half at the reference level, right half STEP higher (drift).
        _grid(-2.0, 0.0, -2.0, 2.0, FLOOR_Z),
        _grid(0.0, 2.0, -2.0, 2.0, FLOOR_Z + STEP),
        _box(1.2, 1.2, FLOOR_Z + STEP, 0.4, 0.4),
        # A low lump in open floor (8 cm): reported, flattened on request.
        _box(-1.0, -1.0, FLOOR_Z, 0.3, 0.08),
        # A floating scrap: 0.01 m^2, far below min_component_area.
        _quad((0, 0, 0), (0.1, 0, 0), (0.1, 0.1, 0), (0, 0.1, 0)),
    ]
    for (x0, y0), (x1, y1) in (((-2, -2), (2, -2)), ((2, -2), (2, 2)),
                               ((2, 2), (-2, 2)), ((-2, 2), (-2, -2))):
        parts.append(_quad((x0, y0, FLOOR_Z), (x1, y1, FLOOR_Z),
                           (x1, y1, FLOOR_Z + 0.8), (x0, y0, FLOOR_Z + 0.8)))
    vertices, faces, offset = [], [], 0
    for v, f in parts:
        vertices.append(v)
        faces.append(f + offset)
        offset += len(v)
    vertices = np.concatenate(vertices)
    faces = np.concatenate(faces)
    c, s = math.cos(YAW), math.sin(YAW)
    rotated = vertices.copy()
    rotated[:, 0] = c * vertices[:, 0] - s * vertices[:, 1]
    rotated[:, 1] = s * vertices[:, 0] + c * vertices[:, 1]
    # Real scans have varied colours; only the "no colour" sentinel repeats.
    rng = np.random.default_rng(3)
    colors = rng.integers(40, 220, (len(vertices), 3)).astype(np.uint8)
    colors[rotated[:, 0] < -1.0] = SENTINEL  # an uncoloured patch
    # z-up -> y-up: (x, y, z) -> (x, z, -y), the inverse of the loader's turn.
    y_up = np.stack([rotated[:, 0], rotated[:, 2], -rotated[:, 1]], axis=1)
    return y_up, faces, colors


def _write_ply(path: Path, vertices, faces, colors, polygons=None) -> None:
    polygons = polygons if polygons is not None else [list(f) for f in faces]
    header = (
        "ply\nformat binary_little_endian 1.0\ncomment synthetic\n"
        f"element vertex {len(vertices)}\nproperty float x\nproperty float y\n"
        "property float z\nproperty uchar red\nproperty uchar green\n"
        f"property uchar blue\nelement face {len(polygons)}\n"
        "property list uchar int vertex_indices\nend_header\n"
    )
    vt = np.dtype([("p", "<f4", 3), ("c", "u1", 3)])
    vertex = np.empty(len(vertices), vt)
    vertex["p"], vertex["c"] = vertices, colors
    body = bytearray(vertex.tobytes())
    for polygon in polygons:
        body += np.uint8(len(polygon)).tobytes() + np.asarray(polygon, "<i4").tobytes()
    path.write_bytes(header.encode() + bytes(body))


def _obj_vertices(path: Path) -> np.ndarray:
    rows = [line.split()[1:4] for line in path.read_text().splitlines() if line.startswith("v ")]
    return np.asarray(rows, float)


@pytest.fixture(scope="module")
def world(tmp_path_factory):
    root = tmp_path_factory.mktemp("scan")
    scan = root / "room.ply"
    _write_ply(scan, *_scene())
    return scan, root / "out", generate_scan_world(scan, root / "out")


def test_read_ply_triangulates_polygons(tmp_path: Path) -> None:
    vertices = np.asarray([(0, 0, 0), (1, 0, 0), (1, 1, 0), (0, 1, 0)], float)
    path = tmp_path / "quad.ply"
    _write_ply(path, vertices, None, np.zeros((4, 3), np.uint8), polygons=[[0, 1, 2, 3]])
    mesh = read_ply(path)
    assert mesh.faces.tolist() == [[0, 1, 2], [0, 2, 3]]
    assert mesh.colors.shape == (4, 3)


def test_read_ply_rejects_ascii(tmp_path: Path) -> None:
    path = tmp_path / "ascii.ply"
    path.write_text("ply\nformat ascii 1.0\nelement vertex 0\nend_header\n")
    with pytest.raises(ScanError, match="binary"):
        read_ply(path)


def test_floor_is_leveled_and_snapped(world) -> None:
    _, out, _ = world
    vertices = _obj_vertices(out / "scan_visual.obj")
    # The scan's floor (both drift levels) ends at z = 0, not at -1.6 / -1.54.
    # Interior only: the synthetic walls start at the lower drift level, so
    # their corners on the raised half rightly end STEP below the floor.
    interior = (np.abs(vertices[:, :2]) < 1.95).all(axis=1)
    interior &= np.hypot(vertices[:, 0] + 1.0, vertices[:, 1] + 1.0) > 0.3  # the lump
    low = vertices[interior & (vertices[:, 2] < 0.2)]
    assert np.mean(low[:, 2] == 0.0) > 0.95
    assert np.abs(low[:, 2]).max() < STEP
    manifest = json.loads((out / "manifest.json").read_text())
    floor = manifest["report"]["floor"]
    # Both drift levels hold the same area; either may be the reference.
    assert min(abs(floor["reference_height"] - level) for level in (FLOOR_Z, FLOOR_Z + STEP)) < 0.02
    assert floor["floor_rms_after"] < floor["floor_rms_before"]


def test_walls_aligned_and_fragment_removed(world) -> None:
    _, out, _ = world
    report = json.loads((out / "manifest.json").read_text())["report"]
    assert report["wall_alignment_yaw_rad"] == pytest.approx(-YAW, abs=math.radians(1))
    assert report["fragment_faces_removed"] == 2
    vertices = _obj_vertices(out / "scan_visual.obj")
    # Aligned room: walls on x, y = +-2.
    assert vertices[:, 0].min() == pytest.approx(-2.0, abs=0.01)
    assert vertices[:, 1].max() == pytest.approx(2.0, abs=0.01)


def test_collision_keeps_obstacles_and_drops_floor(world) -> None:
    _, out, _ = world
    collision = _obj_vertices(out / "scan_collision.obj")
    box = np.hypot(collision[:, 0] - 1.2, collision[:, 1] - 1.2) < 0.4
    assert collision[box, 2].max() == pytest.approx(0.4, abs=0.05)
    # Floor triangles are not in the collision mesh: the ground box is.
    centre = (np.abs(collision[:, 0]) < 0.6) & (np.abs(collision[:, 1]) < 0.6)
    assert not centre.any()


def test_spawn_is_clear_of_the_box(world) -> None:
    _, _, result = world
    x, y, z = result["spawn"]["position"]
    # The box sits near (+1.2, +1.2) in the room; the yaw rotation is undone.
    assert math.hypot(x - 1.2, y - 1.2) > 0.8
    assert abs(x) < 2.0 and abs(y) < 2.0
    assert result["spawn"]["clearance"] > 0.5


def test_uncoloured_patch_gets_procedural_colour(world) -> None:
    _, out, _ = world
    report = json.loads((out / "manifest.json").read_text())["report"]
    assert report["uncolored_rgb"] == list(SENTINEL)
    assert 0.1 < report["procedural_face_fraction"] < 0.5
    assert len((out / "scan_visual.mtl").read_text().split("newmtl")) > 3


def test_world_references_existing_files(world) -> None:
    _, out, result = world
    root = ET.parse(result["world"]).getroot()
    uris = [element.text for element in root.iter("uri")]
    assert len(uris) == 3
    for uri in uris:
        assert Path(uri.removeprefix("file://")).is_file()
    assert {m.get("name") for m in root.iter("model")} == {"ground", "scan"}


def test_visual_decimation_keeps_materials_and_collision(world, tmp_path: Path) -> None:
    scan, out, original = world
    reduced = generate_scan_world(scan, tmp_path, {"visual_cell": 0.20})
    before = json.loads((out / "manifest.json").read_text())
    after = json.loads(reduced["manifest"].read_text())
    obj = (tmp_path / "scan_visual.obj").read_text().splitlines()
    faces = sum(line.startswith("f ") for line in obj)
    assert 0 < faces == after["report"]["visual_faces"] < before["report"]["visual_faces"]
    assert sum(line.startswith("usemtl ") for line in obj) > 1
    assert after["files"]["scan_collision.obj"] == before["files"]["scan_collision.obj"]
    assert reduced["spawn"] == original["spawn"]


def test_low_bump_reported_and_flattened(world, tmp_path: Path) -> None:
    scan, out, _ = world
    bumps = json.loads((out / "manifest.json").read_text())["report"]["low_bumps"]
    assert len(bumps) == 1
    assert bumps[0]["center"] == pytest.approx([-1.0, -1.0], abs=0.06)
    assert bumps[0]["max_height"] == pytest.approx(0.08, abs=0.01)

    flat = generate_scan_world(
        scan, tmp_path / "flat", {"flatten_regions": [bumps[0]["box"]]}
    )
    report = json.loads(flat["manifest"].read_text())["report"]
    assert report["low_bumps"] == []
    collision = _obj_vertices(tmp_path / "flat" / "scan_collision.obj")
    near = np.hypot(collision[:, 0] + 1.0, collision[:, 1] + 1.0) < 0.3
    assert not near.any()


def test_sidecar_options_apply_and_yield_to_overrides(world, tmp_path: Path) -> None:
    scan, _, _ = world
    copy = tmp_path / "room.ply"
    copy.write_bytes(scan.read_bytes())
    (tmp_path / "room.yaml").write_text("spawn: [0.5, -0.5, 0.0]\n")
    from_sidecar = generate_scan_world(copy, tmp_path / "a")
    assert from_sidecar["spawn"]["position"][:2] == [0.5, -0.5]
    overridden = generate_scan_world(copy, tmp_path / "b", {"spawn": [0.0, 0.0, 0.0]})
    assert overridden["spawn"]["position"][:2] == [0.0, 0.0]
    (tmp_path / "room.yaml").write_text("no_such_option: 1\n")
    with pytest.raises(ScanError, match="no_such_option"):
        generate_scan_world(copy, tmp_path / "c")


def test_physics_step_sidecar_invalidates_cache(world, tmp_path: Path) -> None:
    scan, _, _ = world
    copy = tmp_path / "room.ply"
    copy.write_bytes(scan.read_bytes())
    output = tmp_path / "generated"
    default = generate_scan_world(copy, output)
    physics = ET.parse(default["world"]).find("world/physics")
    assert physics.findtext("max_step_size") == "0.001"
    assert physics.findtext("real_time_update_rate") == "1000"

    copy.with_suffix(".yaml").write_text("physics_step_size: 0.002\n")
    updated = generate_scan_world(copy, output)
    assert not updated["reused"]
    physics = ET.parse(updated["world"]).find("world/physics")
    assert physics.findtext("max_step_size") == "0.002"
    assert physics.findtext("real_time_update_rate") == "500"
    with pytest.raises(ScanError, match="physics_step_size"):
        generate_scan_world(copy, output, {"physics_step_size": 0})


def test_cache_and_determinism(world) -> None:
    scan, out, first = world
    again = generate_scan_world(scan, out)
    assert again["reused"]
    files = json.loads((out / "manifest.json").read_text())["files"]
    forced = generate_scan_world(scan, out, force=True)
    assert not forced["reused"]
    assert json.loads((out / "manifest.json").read_text())["files"] == files
    changed = generate_scan_world(scan, out, {"spawn": [0.0, 0.0, 1.0]})
    assert not changed["reused"]
    assert changed["spawn"]["position"][:2] == [0.0, 0.0]
