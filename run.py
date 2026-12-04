"""
Multi-UAV Mission Launcher.

This script mirrors the `4-GCSs_many_uavs` notebook but exposes a CLI switch to
pick between the lightweight run (default), Gazebo, or QGroundControl
visualizers. Each color is one GCS owning its block of vehicles; every vehicle
flies a small square `AutoPlan` and lands.

Usage:
    python run.py --visualizer novis|gazebo|QGroundControl
"""

from __future__ import annotations

import argparse
from typing import TYPE_CHECKING

from simulator import Oracle, Simulator
from simulator.config import Color, Model
from simulator.entities import SimGCS, SimVehicle
from simulator.helpers import SimProcess, clean
from simulator.helpers.coordinates import ENUPose, GRAPose
from simulator.planner import AutoPlan, Plan
from simulator.visualizer import QGC, Gazebo, GazMarker, NoVisualizer, QGCMarker

if TYPE_CHECKING:
    from collections.abc import Callable

    from simulator.entities import VehT
    from simulator.visualizer import Visualizer

VISUALIZER_CHOICES = ("novis", "gazebo", "QGroundControl")
GAZEBO_WORLD = "simulator/visualizer/gazebo/worlds/runway.world"
TIMEOUT_S = 300.0  # sim seconds; a hung vehicle ends the run instead of blocking

# Home of vehicle j of GCS i, as (east, north, up, heading) relative to the origin.
vis_trajs: dict[str, Callable[[int, int, float], tuple[float, float, float, float]]]
vis_trajs = {
    "novis": lambda i, j, side_len: (i * 50 * side_len, j * 50 * side_len, 0.0, 0.0),
    "QGroundControl": lambda i, j, side_len: (
        (i - 4) * 1.5 * side_len,
        j * side_len,
        0.0,
        0.0,
    ),
    "gazebo": lambda i, j, side_len: (
        ((i - 1) - 0.25) * 1.75 * side_len,
        j * 3 * side_len,
        0.0,
        0.0,
    ),
}

vis_gcs_colors: dict[str, list[Color]] = {
    "novis": [Color.RED, Color.ORANGE, Color.GREEN, Color.BLUE],
    "QGroundControl": [Color.RED, Color.ORANGE, Color.GREEN, Color.BLUE],
    "gazebo": [Color.RED, Color.GREEN, Color.BLUE],
}
vis_uavs_per_gcs: dict[str, int] = {
    "novis": 60,
    "QGroundControl": 25,
    "gazebo": 3,
}


def parse_args() -> argparse.Namespace:
    """Parse command-line arguments."""
    parser = argparse.ArgumentParser(description="Launch many-UAV mission runs")
    parser.add_argument(
        "--visualizer",
        choices=VISUALIZER_CHOICES,
        default="novis",
        help="Visualizer to use (default: novis/headless)",
    )
    return parser.parse_args()


def make_gazebo(gra_origin: GRAPose, enu_origin: ENUPose) -> Gazebo:
    """Create Gazebo on the runway world, with an origin marker."""
    gaz = Gazebo(gra_origin, world_path=GAZEBO_WORLD)
    gaz.markers.append(
        GazMarker(
            name="origin", group="origin", pos=enu_origin.unpose(), color=Color.WHITE
        )
    )
    return gaz


def make_qgc(gra_origin: GRAPose) -> QGC:
    """Create QGroundControl with an origin marker."""
    qgc = QGC(gra_origin)
    qgc.markers.append(
        QGCMarker(name="origin", pos=gra_origin.unpose(), color=Color.WHITE)
    )
    return qgc


def build_scenario(visualizer: str, gra_origin: GRAPose, enu_origin: ENUPose) -> Oracle:
    """One GCS per color, each owning its block of square-mission vehicles."""
    gcs_colors = vis_gcs_colors[visualizer]
    n_uavs_per_gcs = vis_uavs_per_gcs[visualizer]
    layout = vis_trajs[visualizer]
    side_len = 8
    altitude = 5
    model = Model.IRIS

    orac = Oracle(rid_enabled=False)
    sysid = 0
    for i, color in enumerate(gcs_colors):
        gcs = SimGCS(name=f"{color.name}_{color.emoji}")
        for j in range(n_uavs_per_gcs):
            sysid += 1
            base_home = ENUPose(*layout(i, j, side_len))
            plan = AutoPlan.square_traj(
                side_len=side_len,
                alt=altitude,
                name="simple_auto_plan",
                sysid=sysid,
                gra_origin=gra_origin,
                relative_home=base_home,
                firmware=model.firmware,
            )
            veh = SimVehicle.from_relative(
                sysid=sysid,
                plan=plan,
                color=color,
                enu_origin=enu_origin,
                relative_home=base_home,
                relative_path=Plan.create_square_path(side_len=side_len, alt=altitude),
                model=model,
            )
            gcs.own(veh)
        orac.add_gcs(gcs)
    return orac


def run_with(visualizer: Visualizer[VehT], orac: Oracle) -> None:
    """Launch the scenario in `orac` with `visualizer` and fly until done."""
    simulator = Simulator(
        oracle=orac,
        visualizer=visualizer,
        terminals=[SimProcess.GCS],
        verbose=1,
    )
    simulator.run(timeout=TIMEOUT_S)


def main() -> None:
    """Launch a multi-UAV simulation and monitor mission completion."""
    args = parse_args()
    clean()

    gra_origin = GRAPose(lat=-35.3633280, lon=149.1652241, alt=0, heading=0)
    enu_origin = ENUPose(x=0, y=0, z=gra_origin.alt, heading=gra_origin.heading)
    orac = build_scenario(args.visualizer, gra_origin, enu_origin)

    # One branch per visualizer: `Simulator` is generic in its vehicle type.
    match args.visualizer:
        case "gazebo":
            run_with(make_gazebo(gra_origin, enu_origin), orac)
        case "QGroundControl":
            run_with(make_qgc(gra_origin), orac)
        case _:
            run_with(NoVisualizer(gra_origin), orac)


if __name__ == "__main__":
    main()
