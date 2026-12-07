"""
Generate `big_city.world`: a 2 km × 2 km city for the full-scale Doppler game.

    python -m tools.gazebo.make_big_city            # writes the world + layout JSON
    python -m tools.gazebo.make_big_city --density 0.6

The city is built from official Gazebo models (the same family as
`small_city_demo.world`; fetch them with `tools/gazebo/fetch_city_models.sh`):

- **Old town** (centre): the small city's models, copied at their coordinates, minus
  its 44 m radio tower (moved to the edge) so the core stays low.
- **Street grid**: 125 m blocks centred on the old town's paved square; 12 m roads,
  20 m avenues through the old town.
- **Districts** by distance from the centre (block centre, Chebyshev):
  downtown (civic and offices, every model ≤ `CORE_MAX_HEIGHT_M`) within
  `CORE_HALF_M`, with a central park; residential belts with a commercial strip on
  the avenues; an outer ring of suburbs and woods, with an industrial corner
  (power plant, parking garage, crane, construction site), an emergency block
  (collapsed house with fire truck and ambulance) and tall landmarks at the corners.
- **Clear pads** (`PADS`): circles left empty for the notebook's take-off points.
- **Ground**: one flat layer at z = 0 tiled without overlaps (roads, block interiors,
  grass around the city). Coplanar or nearly coplanar planes z-fight when the camera
  is far away (hundreds of metres), whatever small height offsets they get.

Everything is static. The output is deterministic (`SEED`). Next to the world it
writes `big_city_layout.json`: roads, blocks, every model's footprint and height,
`core_max_height_m`, landmarks and pads, for notebooks (floor check, top view).
"""

from __future__ import annotations

import argparse
import json
import math
import random
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

from tools.gazebo.mesh_bounds import MODELS_DIR

REPO = Path(__file__).resolve().parents[2]
WORLDS = REPO / "simulator" / "visualizer" / "gazebo" / "worlds"
BASE_WORLD = WORLDS / "doppler_arena.world"
OLD_TOWN_WORLD = WORLDS / "small_city_demo.world"
OUT_WORLD = WORLDS / "big_city.world"
OUT_LAYOUT = WORLDS / "big_city_layout.json"

SEED = 2026
BLOCK_M = 125.0  # street grid pitch
ROAD_M = 12.0
AVENUE_M = 20.0
SIDEWALK_M = 4.0  # kept free inside each block, along the roads
ORIGIN = (23.72, 2.15)  # centre of the old town's paved square (a block centre)
BLOCKS = range(-8, 8)  # 16 × 16 blocks: about ±1000 m
CORE_HALF_M = 500.0  # the low core: |x|, |y| ≤ this
CORE_MAX_HEIGHT_M = 25.0
# Take-off pads kept clear (x, y, radius): the big-city notebook's start points.
PADS: list[tuple[float, float, float]] = [
    # The arena notebook's homes, so the big-city game replicates the arena run:
    # the spoofer at the origin (in the old town), the observers at the game
    # suite's offsets from it (~220 m).
    (0.0, 0.0, 12.0),
    (220.0, 0.0, 15.0),
    (-110.0, 190.0, 15.0),
    (-110.0, -180.0, 15.0),
]
GROUND_HALF_M = 2000.0  # the arena's 4 km ground plane

# Model bounds in model coordinates: (x_min, x_max, y_min, y_max, height), metres,
# measured from the meshes (`python -m tools.gazebo.mesh_bounds <model> ...`).
BOUNDS: dict[str, tuple[float, float, float, float, float]] = {
    "ambulance": (-1.5, 1.5, -3.8, 3.7, 2.9),
    "apartment": (-10.1, 10.1, -11.1, 11.1, 14.8),
    "bus": (-1.4, 1.4, -6.3, 6.2, 3.7),
    "bus_stop": (-1.7, 1.7, -0.9, 0.9, 3.4),
    "cafe": (-5.1, 27.0, -12.2, 13.3, 11.7),
    "collapsed_house": (-8.1, 8.1, -6.5, 6.5, 5.8),
    "collapsed_industrial": (-10.7, 12.4, -8.9, 10.8, 24.0),
    "construction_barrel": (-0.5, 0.5, -0.5, 0.5, 1.6),
    "construction_cone": (-0.3, 0.3, -0.3, 0.3, 1.1),
    "dumpster": (-1.3, 1.3, -0.8, 0.8, 1.8),
    "fast_food": (-14.1, 11.0, -8.3, 8.3, 7.9),
    "fire_hydrant": (-0.2, 0.2, -0.2, 0.2, 0.9),
    "fire_station": (-10.7, 10.7, -5.7, 6.1, 11.4),
    "fire_truck": (-1.8, 1.8, -6.5, 5.9, 3.4),
    "fountain": (-0.9, 0.9, -0.9, 0.9, 2.7),
    "gas_station": (-10.3, 10.3, -24.2, 5.8, 9.0),
    "grocery_store": (-16.3, 16.6, -9.1, 12.9, 10.3),
    "hatchback": (-1.1, 1.1, -2.3, 1.7, 1.6),
    "house_1": (-8.6, 7.8, -6.8, 6.1, 7.7),
    "house_2": (-5.1, 7.6, -4.1, 5.7, 7.2),
    "house_3": (-7.1, 6.1, -4.4, 4.3, 9.2),
    "jersey_barrier": (-2.0, 2.0, -0.4, 0.4, 1.1),
    "lamp_post": (-0.2, 0.2, -3.1, 0.1, 9.3),
    "law_office": (-3.5, 3.5, -3.4, 2.8, 13.9),
    "mailbox": (-0.1, 0.1, -0.2, 0.2, 1.1),
    "oak_tree": (-5.9, 4.7, -4.2, 4.3, 6.5),
    "office_building": (-8.8, 8.8, -8.8, 8.8, 18.7),
    "parking_garage": (-30.2, 30.2, -21.2, 20.3, 45.9),
    "person_standing": (-0.3, 0.3, -0.3, 0.1, 1.9),
    "pickup": (-1.2, 1.2, -3.0, 2.7, 1.9),
    "pine_tree": (-1.6, 1.6, -1.6, 1.6, 5.1),
    "playground": (-5.8, 5.8, -3.3, 3.3, 6.0),
    "police_station": (-6.8, 6.8, -9.8, 9.8, 8.6),
    "post_office": (-5.2, 5.2, -2.2, 5.1, 3.9),
    "powerplant": (-52.5, 46.6, -29.1, 35.5, 48.0),
    "radio_tower": (-5.9, 5.9, -6.7, 6.7, 44.2),
    "salon": (-3.8, 3.8, -3.5, 2.7, 13.1),
    "school": (-16.5, 16.5, -11.1, 6.4, 14.2),
    "stop_sign": (-0.3, 0.3, -0.0, 0.0, 1.8),
    "suv": (-1.3, 1.3, -2.4, 2.6, 2.1),
    "thrift_shop": (-3.8, 3.8, -3.5, 2.7, 13.1),
    "tower_crane": (-3.3, 3.3, -27.4, 11.7, 35.0),
    "water_tower": (-3.1, 3.1, -3.1, 3.1, 23.2),
}

# What each district builds: (model, weight) for the buildings of its lots.
DOWNTOWN = [
    ("office_building", 5),
    ("apartment", 4),
    ("law_office", 2),
    ("post_office", 1),
    ("cafe", 2),
    ("grocery_store", 2),
    ("thrift_shop", 2),
    ("salon", 1),
    ("fire_station", 1),
]
RESIDENTIAL = [("house_1", 4), ("house_2", 4), ("house_3", 4), ("salon", 1)]
COMMERCIAL = [("fast_food", 3), ("gas_station", 2), ("grocery_store", 2), ("cafe", 1)]
SUBURB = [("house_1", 2), ("house_2", 2), ("house_3", 2)]
CARS = ["suv", "hatchback", "pickup"]


@dataclass
class Placed:
    """One model instance: where it is, and its rotated footprint."""

    name: str
    model: str
    x: float
    y: float
    yaw: float
    district: str

    @property
    def height(self) -> float:
        """Model height (m)."""
        return BOUNDS[self.model][4]

    def corners(self) -> list[tuple[float, float]]:
        """Footprint corners in world coordinates."""
        x0, x1, y0, y1, _ = BOUNDS[self.model]
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return [
            (round(self.x + c * px - s * py, 2), round(self.y + s * px + c * py, 2))
            for px, py in ((x0, y0), (x1, y0), (x1, y1), (x0, y1))
        ]

    def aabb(self) -> tuple[float, float, float, float]:
        """Axis-aligned footprint box: x_min, x_max, y_min, y_max."""
        xs, ys = zip(*self.corners(), strict=True)
        return min(xs), max(xs), min(ys), max(ys)


def _overlaps(
    a: tuple[float, float, float, float],
    b: tuple[float, float, float, float],
    gap: float,
) -> bool:
    return not (
        a[1] + gap <= b[0]
        or b[1] + gap <= a[0]
        or a[3] + gap <= b[2]
        or b[3] + gap <= a[2]
    )


class City:
    """Places models without overlaps (axis-aligned footprints plus a gap)."""

    def __init__(self, rng: random.Random, density: float) -> None:
        self.rng = rng
        self.density = density
        self.placed: list[Placed] = []
        self._count: dict[str, int] = {}
        self._grid: dict[tuple[int, int], list[Placed]] = {}  # spatial index

    _CELL = 50.0

    def _cells(
        self, box: tuple[float, float, float, float], pad: float
    ) -> list[tuple[int, int]]:
        c = self._CELL
        return [
            (a, b)
            for a in range(
                math.floor((box[0] - pad) / c), math.floor((box[1] + pad) / c) + 1
            )
            for b in range(
                math.floor((box[2] - pad) / c), math.floor((box[3] + pad) / c) + 1
            )
        ]

    def _name(self, model: str) -> str:
        n = self._count.get(model, 0)
        self._count[model] = n + 1
        return f"{model}_{n}"

    def free(self, item: Placed, gap: float) -> bool:
        """Whether `item` clears the pads and every placed model by `gap`."""
        box = item.aabb()
        for px, py, r in PADS:
            if _overlaps(box, (px - r, px + r, py - r, py + r), 0.0):
                return False
        near = {
            id(p): p for cell in self._cells(box, gap) for p in self._grid.get(cell, [])
        }
        return all(not _overlaps(box, p.aabb(), gap) for p in near.values())

    def put(
        self,
        model: str,
        x: float,
        y: float,
        yaw: float,
        district: str,
        gap: float = 3.0,
        within: tuple[float, float, float, float] | None = None,
    ) -> Placed | None:
        """Place `model` if it fits; return it, or None."""
        item = Placed("", model, round(x, 2), round(y, 2), yaw, district)
        if within is not None:
            bx = item.aabb()
            if (
                bx[0] < within[0]
                or bx[1] > within[1]
                or bx[2] < within[2]
                or bx[3] > within[3]
            ):
                return None
        if not self.free(item, gap):
            return None
        item.name = self._name(model)
        self.placed.append(item)
        for cell in self._cells(item.aabb(), 0.0):
            self._grid.setdefault(cell, []).append(item)
        return item

    def pick(self, palette: list[tuple[str, int]]) -> str:
        """Draw a model name from a weighted palette."""
        models, weights = zip(*palette, strict=True)
        return self.rng.choices(models, weights=weights)[0]


def block_centre(i: int, j: int) -> tuple[float, float]:
    """World coordinates of block (i, j)'s centre."""
    return ORIGIN[0] + BLOCK_M * i, ORIGIN[1] + BLOCK_M * j


def road_width(k: int) -> float:
    """Width of the road on the west/south edge of block column/row `k`."""
    return AVENUE_M if k in (0, 1) else ROAD_M  # the two roads around the old town


def block_inner(i: int, j: int) -> tuple[float, float, float, float]:
    """Buildable area of block (i, j): inside the roads and sidewalks."""
    cx, cy = block_centre(i, j)
    h = BLOCK_M / 2
    return (
        cx - h + road_width(i) / 2 + SIDEWALK_M,
        cx + h - road_width(i + 1) / 2 - SIDEWALK_M,
        cy - h + road_width(j) / 2 + SIDEWALK_M,
        cy + h - road_width(j + 1) / 2 - SIDEWALK_M,
    )


def district_of(i: int, j: int) -> str:
    """District of block (i, j)."""
    cx, cy = block_centre(i, j)
    d = max(abs(cx), abs(cy))
    if (i, j) == (0, 0):
        return "old_town"
    if (i, j) in ((0, 1), (-1, 0)):
        return "park"
    if d <= CORE_HALF_M - BLOCK_M / 2:
        return "downtown"
    if i in (-6, 6) and j in (-6, 6):
        return "landmark"
    if (i, j) in ((5, -6), (6, -5), (5, -5), (6, -4)):
        return "industrial"
    if (i, j) == (-5, 5):
        return "emergency"
    if d <= 760:
        return "commercial" if i in (0, -1) or j in (0, -1) else "residential"
    return "suburb"


def facing_yaw(x: float, y: float, box: tuple[float, float, float, float]) -> float:
    """Yaw (multiple of 90°) that turns a model's front (-y) to the nearest road."""
    d = {
        -math.pi / 2: x - box[0],  # west
        math.pi / 2: box[1] - x,  # east
        0.0: y - box[2],  # south
        math.pi: box[3] - y,  # north
    }
    return min(d, key=lambda k: d[k])


def fill_lots(
    city: City, i: int, j: int, palette: list[tuple[str, int]], lots: int, district: str
) -> None:
    """Place buildings on a lots × lots grid inside block (i, j)."""
    box = block_inner(i, j)
    w = (box[1] - box[0]) / lots
    h = (box[3] - box[2]) / lots
    for a in range(lots):
        for b in range(lots):
            if city.rng.random() > city.density:
                continue
            lx = box[0] + (a + 0.5) * w + city.rng.uniform(-0.15, 0.15) * w
            ly = box[2] + (b + 0.5) * h + city.rng.uniform(-0.15, 0.15) * h
            yaw = facing_yaw(lx, ly, box)
            for _ in range(4):  # try smaller options if the pick does not fit
                model = city.pick(palette)
                if city.put(model, lx, ly, yaw, district, within=box):
                    break


def scatter(
    city: City,
    i: int,
    j: int,
    models: list[str],
    n: int,
    district: str,
    gap: float = 2.0,
) -> None:
    """Scatter `n` small models (trees, props) in block (i, j)."""
    box = block_inner(i, j)
    for _ in range(round(n * city.density)):
        for _ in range(6):
            x = city.rng.uniform(box[0], box[1])
            y = city.rng.uniform(box[2], box[3])
            yaw = city.rng.uniform(-math.pi, math.pi)
            if city.put(
                city.rng.choice(models), x, y, yaw, district, gap=gap, within=box
            ):
                break


def street_props(city: City, i: int, j: int, district: str) -> None:
    """Put a lamp post and a parked car along the block's south edge."""
    box = block_inner(i, j)
    city.put("lamp_post", (box[0] + box[1]) / 2, box[2] + 1.0, 0.0, district, gap=1.0)
    car = city.rng.choice(CARS)
    city.put(
        car,
        box[0] + city.rng.uniform(15, 90),
        box[2] + 2.5,
        math.pi / 2,
        district,
        gap=1.0,
    )


def build(density: float) -> City:
    """Place every generated model (deterministic for a given density)."""
    rng = random.Random(SEED)
    city = City(rng, density)
    # A police station downtown, by the park: the spoofer's claimed position.
    px, py = block_centre(1, 1)
    city.put("police_station", px, py, 0.0, "downtown", gap=1.0)
    for i in BLOCKS:
        for j in BLOCKS:
            kind = district_of(i, j)
            box = block_inner(i, j)
            cx, cy = (box[0] + box[1]) / 2, (box[2] + box[3]) / 2
            if kind == "old_town":
                continue  # copied from small_city_demo.world
            if kind == "park":
                city.put("fountain", cx, cy, 0.0, kind)
                city.put("playground", cx + 25, cy - 20, 0.0, kind)
                for dx, dy in ((-8, 6), (5, -7), (10, 9)):
                    city.put(
                        "person_standing",
                        cx + dx,
                        cy + dy,
                        rng.uniform(-3, 3),
                        kind,
                        gap=0.5,
                    )
                scatter(city, i, j, ["oak_tree", "pine_tree"], 10, kind)
            elif kind == "downtown":
                fill_lots(city, i, j, DOWNTOWN, 2, kind)
                street_props(city, i, j, kind)
                scatter(city, i, j, ["oak_tree"], 1, kind)
            elif kind == "commercial":
                fill_lots(city, i, j, COMMERCIAL, 2, kind)
                city.put("bus_stop", cx, box[2] + 1.5, 0.0, kind, gap=1.0)
                street_props(city, i, j, kind)
            elif kind == "residential":
                fill_lots(city, i, j, RESIDENTIAL, 2, kind)
                scatter(city, i, j, ["oak_tree", "pine_tree"], 2, kind)
                city.put("mailbox", box[0] + 3, box[2] + 1, 0.0, kind, gap=0.5)
            elif kind == "suburb":
                fill_lots(city, i, j, SUBURB, 1, kind)
                scatter(city, i, j, ["pine_tree", "oak_tree"], 2, kind)
            elif kind == "industrial":
                if (i, j) == (6, -5):
                    city.put("powerplant", cx, cy, 0.0, kind)
                elif (i, j) == (5, -5):
                    city.put("parking_garage", cx, cy, 0.0, kind)
                elif (i, j) == (5, -6):  # construction site
                    city.put("collapsed_industrial", cx - 20, cy, 0.0, kind)
                    city.put("tower_crane", cx + 25, cy + 5, 0.0, kind)
                    scatter(
                        city,
                        i,
                        j,
                        ["construction_cone", "construction_barrel", "jersey_barrier"],
                        15,
                        kind,
                        gap=1.0,
                    )
                else:  # depot
                    city.put("water_tower", cx + 30, cy + 30, 0.0, kind)
                    scatter(
                        city,
                        i,
                        j,
                        ["dumpster", "jersey_barrier", "pickup"],
                        14,
                        kind,
                        gap=1.5,
                    )
            elif kind == "emergency":
                city.put("collapsed_house", cx, cy, 0.0, kind)
                city.put("fire_truck", cx + 15, cy - 10, 0.3, kind)
                city.put("ambulance", cx - 15, cy - 12, -0.2, kind)
                city.put("fire_station", cx, cy + 35, math.pi, kind)
                scatter(
                    city,
                    i,
                    j,
                    ["construction_cone", "person_standing"],
                    10,
                    kind,
                    gap=1.0,
                )
            elif kind == "landmark":
                tall = {
                    (6, 6): "radio_tower",
                    (-6, -6): "water_tower",
                    (-6, 6): "radio_tower",
                    (6, -6): "water_tower",
                }
                city.put(tall[(i, j)], cx, cy, 0.0, kind)
                scatter(city, i, j, ["pine_tree", "oak_tree"], 4, kind)
    # Stop signs at the avenue intersections of the core (the official
    # stop_light_post model has duplicate element names: invalid SDF).
    for k in range(-3, 5):
        for road_x, road_y in (
            (ORIGIN[0] - BLOCK_M / 2 + BLOCK_M * k, ORIGIN[1] - BLOCK_M / 2),
            (ORIGIN[0] - BLOCK_M / 2, ORIGIN[1] - BLOCK_M / 2 + BLOCK_M * k),
        ):
            city.put(
                "stop_sign",
                road_x + AVENUE_M / 2 + 1,
                road_y + AVENUE_M / 2 + 1,
                0.0,
                "downtown",
                gap=0.5,
            )
    return city


def _strip(
    name: str, x: float, y: float, sx: float, sy: float, z: float, material: str
) -> str:
    return (
        f"        <visual name='{name}'>\n"
        f"          <pose>{x:.3f} {y:.3f} {z} 0 0 0</pose>\n"
        "          <cast_shadows>0</cast_shadows>\n"
        "          <geometry><plane><normal>0 0 1</normal>"
        f"<size>{sx:.3f} {sy:.3f}</size></plane></geometry>\n"
        "          <material><script><uri>file://media/materials/scripts/gazebo.material</uri>"
        f"<name>{material}</name></script></material>\n"
        "        </visual>"
    )


def ground_visuals(
    city_blocks: list[tuple[int, int, str]],
) -> tuple[str, list[dict[str, object]]]:
    """
    Tile the ground: roads, block interiors and the grass around the city.

    Every tile lies at z = 0 and no two tiles of different materials overlap (the
    crossing roads share one material), so nothing z-fights from afar.
    """
    lo_x = ORIGIN[0] - BLOCK_M / 2 + BLOCK_M * BLOCKS.start
    hi_x = ORIGIN[0] - BLOCK_M / 2 + BLOCK_M * BLOCKS.stop
    lo_y = ORIGIN[1] - BLOCK_M / 2 + BLOCK_M * BLOCKS.start
    hi_y = ORIGIN[1] - BLOCK_M / 2 + BLOCK_M * BLOCKS.stop
    # The city's outer edge: the outermost roads' outer sides.
    edge_lo_x = lo_x - road_width(BLOCKS.start) / 2
    edge_hi_x = hi_x + road_width(BLOCKS.stop) / 2
    edge_lo_y = lo_y - road_width(BLOCKS.start) / 2
    edge_hi_y = hi_y + road_width(BLOCKS.stop) / 2
    parts: list[str] = []
    roads: list[dict[str, object]] = []
    for k in range(BLOCKS.start, BLOCKS.stop + 1):
        w = road_width(k)
        x = ORIGIN[0] - BLOCK_M / 2 + BLOCK_M * k
        y = ORIGIN[1] - BLOCK_M / 2 + BLOCK_M * k
        parts.append(
            _strip(
                f"road_ns_{k}",
                x,
                (edge_lo_y + edge_hi_y) / 2,
                w,
                edge_hi_y - edge_lo_y,
                0.0,
                "Gazebo/DarkGrey",
            )
        )
        parts.append(
            _strip(
                f"road_ew_{k}",
                (edge_lo_x + edge_hi_x) / 2,
                y,
                edge_hi_x - edge_lo_x,
                w,
                0.0,
                "Gazebo/DarkGrey",
            )
        )
        roads.append({"axis": "x", "at": round(x, 2), "width": w})
        roads.append({"axis": "y", "at": round(y, 2), "width": w})
    for i, j, kind in city_blocks:
        cx, cy = block_centre(i, j)
        h = BLOCK_M / 2
        x0, x1 = cx - h + road_width(i) / 2, cx + h - road_width(i + 1) / 2
        y0, y1 = cy - h + road_width(j) / 2, cy + h - road_width(j + 1) / 2
        paved = kind in ("downtown", "commercial", "industrial", "old_town")
        parts.append(
            _strip(
                f"block_{i}_{j}",
                (x0 + x1) / 2,
                (y0 + y1) / 2,
                x1 - x0,
                y1 - y0,
                0.0,
                "Gazebo/Grey" if paved else "Gazebo/Grass",
            )
        )
    g = GROUND_HALF_M
    outside = [  # (name, x0, x1, y0, y1): west, east, south, north of the city
        ("west", -g, edge_lo_x, -g, g),
        ("east", edge_hi_x, g, -g, g),
        ("south", edge_lo_x, edge_hi_x, -g, edge_lo_y),
        ("north", edge_lo_x, edge_hi_x, edge_hi_y, g),
    ]
    for name, x0, x1, y0, y1 in outside:
        parts.append(
            _strip(
                f"grass_{name}",
                (x0 + x1) / 2,
                (y0 + y1) / 2,
                x1 - x0,
                y1 - y0,
                0.0,
                "Gazebo/Grass",
            )
        )
    return "\n".join(parts), roads


def old_town_models() -> list[ET.Element]:
    """
    Return the small city's models, without its grounds and radio tower.

    Its grey square (`ground_plane_0`) is replaced by the old-town block's paved tile.
    """
    world = ET.parse(OLD_TOWN_WORLD).getroot().find("world")
    assert world is not None
    keep = []
    for model in world.findall("model"):
        if model.get("name") in ("ground_plane", "ground_plane_0", "radio_tower"):
            continue
        model.set("name", f"old_town_{model.get('name', '').replace(' ', '_').lower()}")
        keep.append(model)
    return keep


def old_town_footprints() -> list[dict[str, object]]:
    """Approximate footprints of the old town's buildings (city notebook's table)."""
    table = {
        "apartment": (16, -6.5, 20, 22, 14.8),
        "house": (1.3, -7.0, 13, 14.8, 7.7),
        "salon": (3, 11.5, 5, 4.5, 13.1),
        "school": (7, -37.7, 16, 8.5, 14.2),
        "fast food": (55, -9, 17, 28, 7.9),
    }
    return [
        {
            "name": f"old_town_{k.replace(' ', '_')}",
            "model": k,
            "district": "old_town",
            "height": h,
            "corners": [[x, y], [x + w, y], [x + w, y + d], [x, y + d]],
        }
        for k, (x, y, w, d, h) in table.items()
    ]


def write(city: City) -> None:
    """Write big_city.world and big_city_layout.json."""
    base = BASE_WORLD.read_text()
    blocks = [(i, j, district_of(i, j)) for i in BLOCKS for j in BLOCKS]
    ground, roads = ground_visuals(blocks)
    # Replace the arena's grass and painted grid with the city's tiled ground.
    start = base.index("        <visual name='grass'>")
    end = base.index("        <self_collide>")
    world_text = base[:start] + ground + "\n" + base[end:]
    world_text = world_text.replace(
        world_text[world_text.index("<!--") : world_text.index("-->") + 3],
        "<!--\n  Big city: generated by tools/gazebo/make_big_city.py "
        "(do not edit by hand;\n"
        "  change the generator and re-run it). "
        "Models: tools/gazebo/fetch_city_models.sh.\n-->",
    )
    root = ET.fromstring(world_text)
    world = root.find("world")
    assert world is not None
    for model in old_town_models():
        world.append(model)
    for p in sorted(city.placed, key=lambda q: q.name):
        inc = ET.SubElement(world, "include")
        ET.SubElement(inc, "name").text = p.name
        ET.SubElement(inc, "uri").text = f"model://{p.model}"
        ET.SubElement(inc, "pose").text = f"{p.x:.2f} {p.y:.2f} 0 0 0 {p.yaw:.4f}"
        ET.SubElement(inc, "static").text = "true"
    ET.indent(root, space="  ")
    OUT_WORLD.write_text(
        "<?xml version='1.0'?>\n" + ET.tostring(root, encoding="unicode") + "\n"
    )

    def in_core(corners: list[tuple[float, float]] | list[list[float]]) -> bool:
        return any(abs(x) <= CORE_HALF_M and abs(y) <= CORE_HALF_M for x, y in corners)

    models: list[dict[str, object]] = [
        {
            "name": p.name,
            "model": p.model,
            "district": p.district,
            "x": p.x,
            "y": p.y,
            "yaw": round(p.yaw, 4),
            "height": p.height,
            "corners": [list(c) for c in p.corners()],
        }
        for p in sorted(city.placed, key=lambda q: q.name)
    ] + old_town_footprints()
    core_heights = [float(m["height"]) for m in models if in_core(m["corners"])]  # type: ignore[arg-type]
    police = next(p for p in city.placed if p.model == "police_station")
    layout = {
        "generator": "tools/gazebo/make_big_city.py",
        "seed": SEED,
        "block_m": BLOCK_M,
        "origin": list(ORIGIN),
        "extent_m": [
            ORIGIN[0] - BLOCK_M / 2 + BLOCK_M * BLOCKS.start,
            ORIGIN[0] - BLOCK_M / 2 + BLOCK_M * BLOCKS.stop,
        ],
        "core_half_m": CORE_HALF_M,
        "core_max_height_m": max(core_heights),
        "max_height_m": max(float(m["height"]) for m in models),  # type: ignore[arg-type]
        "pads": [list(p) for p in PADS],
        "landmarks": {"police_station": [police.x, police.y, police.height]},
        "roads": roads,
        "blocks": [
            {"i": i, "j": j, "district": k, "centre": list(block_centre(i, j))}
            for i, j, k in blocks
        ],
        "models": models,
    }
    OUT_LAYOUT.write_text(json.dumps(layout, indent=1) + "\n")


def check(city: City) -> None:
    """Refuse a city that breaks the rules: tall core, missing models, overlaps."""
    for p in city.placed:
        if not (MODELS_DIR / p.model / "model.config").exists():
            raise SystemExit(
                f"model {p.model!r} missing: run tools/gazebo/fetch_city_models.sh"
            )
        if p.height > CORE_MAX_HEIGHT_M and any(
            abs(x) <= CORE_HALF_M and abs(y) <= CORE_HALF_M for x, y in p.corners()
        ):
            raise SystemExit(f"{p.name} ({p.height} m) is taller than the core allows")


def main() -> None:
    """Generate, check and write the city."""
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument(
        "--density", type=float, default=0.6, help="0..1: lots/props kept"
    )
    args = parser.parse_args()
    city = build(args.density)
    check(city)
    write(city)
    by_district: dict[str, int] = {}
    for p in city.placed:
        by_district[p.district] = by_district.get(p.district, 0) + 1
    print(f"{OUT_WORLD.name}: {len(city.placed)} models (+ old town) {by_district}")


if __name__ == "__main__":
    main()
