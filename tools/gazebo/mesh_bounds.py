"""
Measure Gazebo models' bounding boxes from their meshes (COLLADA / OBJ).

Used once to build `make_big_city.py`'s footprint and height table:

    python -m tools.gazebo.mesh_bounds office_building police_station ...

For each model it reads `model.sdf`, takes every `<visual>` mesh (with its `<scale>`
and the visual's `<pose>` translation), and walks the mesh: COLLADA through its
scene graph (`<matrix>`, `<translate>`, `<rotate>`, `<scale>` per node, the asset's
`<unit>` and `<up_axis>`), OBJ through its `v` lines. Prints `(x_min, x_max, y_min,
y_max, z_max)` in model coordinates (metres).
"""

from __future__ import annotations

import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import TYPE_CHECKING

import numpy as np

if TYPE_CHECKING:
    from numpy.typing import NDArray

MODELS_DIR = Path.home() / ".gazebo" / "models"
_NS = "{http://www.collada.org/2005/11/COLLADASchema}"

Bounds = tuple[float, float, float, float, float]  # x_min x_max y_min y_max z_max


def _floats(text: str | None) -> list[float]:
    return [float(v) for v in (text or "").split()]


def _node_matrix(node: ET.Element) -> NDArray[np.float64]:
    """Local 4×4 transform of a COLLADA `<node>` (its transform children in order)."""
    m = np.eye(4)
    for child in node:
        tag = child.tag.replace(_NS, "")
        vals = _floats(child.text)
        if tag == "matrix" and len(vals) == 16:
            m = m @ np.array(vals).reshape(4, 4)
        elif tag == "translate" and len(vals) == 3:
            t = np.eye(4)
            t[:3, 3] = vals
            m = m @ t
        elif tag == "scale" and len(vals) == 3:
            m = m @ np.diag([*vals, 1.0])
        elif tag == "rotate" and len(vals) == 4:
            ax = np.array(vals[:3]) / (np.linalg.norm(vals[:3]) or 1.0)
            a = math.radians(vals[3])
            k = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
            r = np.eye(4)
            r[:3, :3] = np.eye(3) + math.sin(a) * k + (1 - math.cos(a)) * k @ k
            m = m @ r
    return m


def _collada_points(path: Path) -> NDArray[np.float64]:
    """All mesh vertices of a COLLADA file, in metres, Z up."""
    root = ET.parse(path).getroot()
    asset = root.find(f"{_NS}asset")
    unit = 1.0
    up = "Z_UP"
    if asset is not None:
        u = asset.find(f"{_NS}unit")
        if u is not None:
            unit = float(u.get("meter", "1"))
        up = asset.findtext(f"{_NS}up_axis") or up
    geometries: dict[str, NDArray[np.float64]] = {}
    for geom in root.iter(f"{_NS}geometry"):
        mesh = geom.find(f"{_NS}mesh")
        if mesh is None:
            continue
        vertices = mesh.find(f"{_NS}vertices")
        if vertices is None:
            continue
        src_ref = next(
            (
                i.get("source", "")[1:]
                for i in vertices.findall(f"{_NS}input")
                if i.get("semantic") == "POSITION"
            ),
            "",
        )
        for src in mesh.findall(f"{_NS}source"):
            if src.get("id") == src_ref:
                arr = _floats(src.findtext(f"{_NS}float_array"))
                geometries[geom.get("id", "")] = np.array(arr).reshape(-1, 3)
    points: list[NDArray[np.float64]] = []
    # Reusable nodes (SketchUp exports components this way): `<instance_node>`.
    library = {n.get("id", ""): n for n in root.iter(f"{_NS}node") if n.get("id")}

    def walk(node: ET.Element, parent: NDArray[np.float64], depth: int = 0) -> None:
        if depth > 64:
            return
        m = parent @ _node_matrix(node)
        for inst in node.findall(f"{_NS}instance_geometry"):
            pts = geometries.get(inst.get("url", "")[1:])
            if pts is not None:
                h = np.c_[pts, np.ones(len(pts))] @ m.T
                points.append(h[:, :3])
        for inst in node.findall(f"{_NS}instance_node"):
            ref = library.get(inst.get("url", "")[1:])
            if ref is not None:
                walk(ref, m, depth + 1)
        for child in node.findall(f"{_NS}node"):
            walk(child, m, depth + 1)

    scenes = list(root.iter(f"{_NS}visual_scene"))
    if scenes:
        for node in scenes[0].findall(f"{_NS}node"):
            walk(node, np.eye(4))
    else:
        points.extend(geometries.values())
    if not points:
        return np.zeros((0, 3))
    pts = np.vstack(points) * unit
    if up == "Y_UP":  # (x, y, z) Y-up -> (x, -z, y) Z-up
        pts = np.c_[pts[:, 0], -pts[:, 2], pts[:, 1]]
    elif up == "X_UP":
        pts = np.c_[-pts[:, 1], pts[:, 2], pts[:, 0]]
    return pts


def _obj_points(path: Path) -> NDArray[np.float64]:
    rows = [
        _floats(line[2:])[:3]
        for line in path.read_text(errors="ignore").splitlines()
        if line.startswith("v ")
    ]
    return np.array(rows) if rows else np.zeros((0, 3))


def model_bounds(name: str, models_dir: Path = MODELS_DIR) -> Bounds:
    """Bounding box of a model's visual meshes in model coordinates (metres)."""
    sdf = ET.parse(models_dir / name / "model.sdf").getroot()
    all_pts: list[NDArray[np.float64]] = []
    for visual in sdf.iter("visual"):
        mesh = visual.find("geometry/mesh")
        if mesh is None:
            continue
        uri = mesh.findtext("uri", "")
        rel = uri.replace("model://", "")
        path = models_dir / rel
        scale = np.array(_floats(mesh.findtext("scale")) or [1.0, 1.0, 1.0])
        pose = _floats(visual.findtext("pose"))
        offset = np.array(pose[:3]) if len(pose) >= 3 else np.zeros(3)
        if path.suffix.lower() == ".dae":
            pts = _collada_points(path)
        elif path.suffix.lower() == ".obj":
            pts = _obj_points(path)
        else:
            continue
        if len(pts):
            all_pts.append(pts * scale + offset)
    if not all_pts:
        raise ValueError(f"{name}: no mesh visuals found")
    pts = np.vstack(all_pts)
    lo, hi = pts.min(axis=0), pts.max(axis=0)
    return (float(lo[0]), float(hi[0]), float(lo[1]), float(hi[1]), float(hi[2]))


if __name__ == "__main__":
    for model in sys.argv[1:]:
        b = model_bounds(model)
        print(
            f'    "{model}": ({b[0]:.1f}, {b[1]:.1f}, {b[2]:.1f}, {b[3]:.1f}, '
            f"{b[4]:.1f}),"
        )
