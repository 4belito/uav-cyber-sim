"""
Gazebo Simulator Module.

This module defines a Gazebo-based simulator that extends the base Simulator class.
It dynamically generates Vehicle model files, launches ArduPilot and logic processes,
and modifies Gazebo world files to include vehicles and waypoint markers.

Main Features:
- Supports custom models and color-coded Vehicles
- Dynamically generates `model.sdf` files for each Vehicle
- Updates existing Gazebo world files to include Vehicles and waypoint markers
- Launches Gazebo with the customized world file

"""

from __future__ import annotations

import logging
import os
import re
import shutil
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path
from typing import TYPE_CHECKING

import jinja2

from simulator.config import (
    ARDUPILOT_GAZEBO_MODELS,
    RUNTIME_GAZEBO_MODELS,
    RUNTIME_GAZEBO_WORLDS,
    Color,
)
from simulator.entities.simvehicle import SimVehicle, Vehicle
from simulator.helpers.coordinates import XYZRPY, ENUPose, GRAPose
from simulator.helpers.math import heading_to_yaw
from simulator.helpers.processes import create_process
from simulator.runtime.manifest import VisualizerClockManifest, git_describe
from simulator.visualizer.gazebo.preview import GazMarker, GazMarkers, show_markers
from simulator.visualizer.visualizer import Visualizer

if TYPE_CHECKING:
    from collections.abc import Iterable
    from contextlib import AbstractContextManager

    from simulator.oracle import Oracle
    from simulator.visualizer.gazebo.live_markers import LiveOverlay

# Gazebo's physics step when a world sets no <max_step_size>.
_DEFAULT_STEP_S = 0.001
# A string only an ArduPilotPlugin built with strict lockstep contains.
_LOCKSTEP_PLUGIN_MARK = b"strict lockstep: every step waits for ArduPilot"

Trace = tuple[
    list[float], list[float], list[float], list[float], list[float], list[str]
]


COLOR_MAP: dict[Color, str] = {
    Color.BLUE: "0.0 0.0 1.0 1",
    Color.GREEN: "0.306 0.604 0.024 1",
    Color.RED: "0.8 0.0 0.0 1",
    Color.ORANGE: "1.0 0.5 0.0 1",
    Color.YELLOW: "1.0 1.0 0.0 1",
    Color.WHITE: "1.0 1.0 1.0 1",
    Color.BLACK: "0.0 0.0 0.0 1",
}


@dataclass
class GazVehicle(Vehicle):
    """Represents a vehicle with a model and a trajectory."""

    home: ENUPose
    color: Color
    mtraj: GazMarkers


class Gazebo(Visualizer[GazVehicle]):
    """
    Gazebo-specific simulator that launches Vehicles in a Gazebo world.
    It configures vehicle models, world markers, and coordinates with ArduPilot logic.

    Live overlays, drawn while `Simulator.run()` flies (see `overlays`):

    `show_localization` draws each localizing GCS's estimates (on by default; it
    only shows when a GCS has localization configured);
    `show_localization_ranges` additionally draws observer range spheres.
    `show_traces` draws each vehicle's flown path, in its color: `False`
    (default) for none, `True` for every vehicle, or an iterable of sysids for
    only those (e.g. `[1, 255]`). The path is the true one, so a Remote ID
    spoofer is traced where it really flies.
    """

    def __init__(
        self,
        gra_origin: GRAPose,
        world_path: str,
        show_localization: bool = True,
        show_localization_ranges: bool = False,
        show_traces: bool | Iterable[int] = False,
    ) -> None:
        super().__init__(gra_origin)
        self.world_path = Path(world_path)
        self.markers: GazMarkers = []
        self.show_localization = show_localization
        self.show_localization_ranges = show_localization_ranges
        self.show_traces: bool | frozenset[int] = (
            show_traces if isinstance(show_traces, bool) else frozenset(show_traces)
        )
        self.physics_step_s = _DEFAULT_STEP_S  # read from the world at launch

    @property
    def name(self) -> str:
        """Name of the visualizer."""
        return "Gazebo"

    @property
    def shares_physics(self) -> bool:
        """Gazebo simulates every vehicle in one world."""
        return True

    def gra_home(self, vehicle: SimVehicle) -> GRAPose:
        """Return the home position for a given Vehicle."""
        return self.gra_origin.unpose().pose(vehicle.home.heading)

    def launch(self, port_offsets: dict[int, int]):
        """Launch the Gazebo simulator with the specified Vehicle and waypoints."""
        self._generate_vehicle_models_from_bases(
            base_port_in=9002, port_offsets=port_offsets
        )
        updated_world = self._update_world(self.world_path)

        # Seeded: --lockstep updates sensors (the IMU ArduPilot reads) in step
        # with physics instead of in their own thread, and --seed fixes
        # Gazebo's random numbers. Its time is held by the plugins' lockstep.
        seeded_args = "" if self.seed is None else f"--lockstep --seed {self.seed} "
        env = self._build_gazebo_env()
        if self.seed is not None:
            self._check_lockstep_plugin(env["GAZEBO_PLUGIN_PATH"])
        create_process(
            f"gazebo {seeded_args}{updated_world}",
            visible=False,
            suppress_output=True,
            env=env,
            # Own process group, so a Jupyter-kernel interrupt doesn't kill the
            # Gazebo window; Simulator.stop()/clean() tear it down explicitly.
            new_process_group=True,
            role="gazebo",
        )
        logging.info(
            "🖥️  Gazebo launched for realistic simulation and 3D visualization."
        )

    @staticmethod
    def _check_lockstep_plugin(plugin_path: str) -> None:
        """
        Refuse a seeded run if Gazebo would load a plugin without strict lockstep.

        An older libArduPilotPlugin.so ignores `<lockstep>` and lets the world
        run on the wall clock, so the run would only look reproducible.
        """
        for folder in plugin_path.split(":"):
            lib = Path(folder) / "libArduPilotPlugin.so"
            if lib.is_file():  # the first one on the path is the one loaded
                if _LOCKSTEP_PLUGIN_MARK in lib.read_bytes():
                    return
                raise RuntimeError(
                    f"{lib} has no strict lockstep, which a seeded Gazebo run "
                    "needs: rebuild and install ardupilot_gazebo "
                    "(cd ardupilot_gazebo/build && make && sudo make install)."
                )
        raise RuntimeError(f"libArduPilotPlugin.so not found in {plugin_path}")

    def clock_manifest(self) -> VisualizerClockManifest | None:
        """Describe Gazebo's part in a seeded run (None in a free run)."""
        if self.seed is None:
            return None
        return {
            "name": self.name,
            "seed": self.seed,
            "physics_step_s": self.physics_step_s,
            "source": git_describe("ardupilot_gazebo"),
        }

    def overlays(self, oracle: Oracle) -> list[AbstractContextManager[object]]:
        """Return the live overlays the `show_*` options ask for."""
        overlays: list[AbstractContextManager[object]] = []
        if self.show_localization:
            overlays += self._localization_overlays(oracle)
        overlays += self._trace_overlays(oracle)
        return overlays

    def _localization_overlays(self, oracle: Oracle) -> list[LiveOverlay]:
        """One overlay per GCS with localization configured and observers."""
        from simulator.localization.config import LocalizationSpec
        from simulator.visualizer.gazebo.live_markers import LocalizationOverlay

        overlays: list[LiveOverlay] = []
        for gcs in oracle.gcss.values():
            if not any(isinstance(c, LocalizationSpec) for c in gcs.controllers):
                continue
            observers = {
                vehicle.sysid: vehicle.color
                for vehicle in gcs.vehicles
                if vehicle.report_rid_rx
            }
            if not observers:
                continue
            overlays.append(
                LocalizationOverlay(
                    oracle,
                    gcs,
                    observers,
                    show_ranges=self.show_localization_ranges,
                )
            )
        return overlays

    def _trace_overlays(self, oracle: Oracle) -> list[LiveOverlay]:
        """One overlay tracing the vehicles `show_traces` names (none if none)."""
        from simulator.visualizer.gazebo.live_markers import TraceOverlay

        vehicles = oracle.vehicles
        if self.show_traces is True:
            sysids = sorted(vehicles)
        elif self.show_traces is False:
            return []
        else:
            unknown = self.show_traces - vehicles.keys()
            if unknown:
                logging.warning(
                    f"🖍️  show_traces: no vehicle with sysid {sorted(unknown)}"
                )
            sysids = sorted(self.show_traces & vehicles.keys())
        return [TraceOverlay(oracle, sysids)] if sysids else []

    def preview(
        self,
        title: str = "Trajectories",
        frames: tuple[float, float, float] = (0.2, 0.2, 0.2),
        ground: float | None = 0,
    ) -> None:
        """Render a 3D interactive plot of waypoint trajectories using Plotly."""
        show_markers(self.markers, title=title, frames=frames, ground=ground)

    def get_visvehicle(
        self,
        vehicle: SimVehicle,
        radius: float = 0.2,
        alpha: float = 0.05,
    ) -> GazVehicle:
        """Convert a Vehicle to a GazVehicle with markers for its trajectory."""
        markertraj: GazMarkers = []
        for i, pos in enumerate(vehicle.waypoints):
            gaz_marker = GazMarker(
                name=str(i),
                group=f"traj_{vehicle.sysid}",
                pos=pos,
                color=vehicle.color,
                radius=radius,
                alpha=alpha,
            )
            markertraj.append(gaz_marker)
            self.markers.append(gaz_marker)
        return GazVehicle(
            model=vehicle.model,
            color=vehicle.color,
            home=vehicle.home,
            mtraj=markertraj,
        )

    def _build_gazebo_env(self) -> dict[str, str]:
        runtime = str(RUNTIME_GAZEBO_MODELS)
        base = str(ARDUPILOT_GAZEBO_MODELS)

        env = os.environ.copy()
        env.update(
            {
                "GAZEBO_MODEL_PATH": f"{runtime}:{base}",
                "GAZEBO_PLUGIN_PATH": "/usr/lib/x86_64-linux-gnu/gazebo-11/plugins",
                "GAZEBO_RESOURCE_PATH": "/usr/share/gazebo-11",
                "LD_LIBRARY_PATH": "/usr/lib/x86_64-linux-gnu/gazebo-11/plugins",
            }
        )

        return env

    @staticmethod
    def _render_color_model(model_name: str, color: Color) -> None:
        """
        Render all color_template/*.j2 files into runtime_models/{model}/{color}/.

        Preserves subdirectory structure; strips the .j2 suffix from output names.
        Non-template files (e.g. model.config) are copied as-is.
        Called only when color_template/ exists. Models with hand-crafted per-color
        SDFs don't need this.
        """
        src = ARDUPILOT_GAZEBO_MODELS / model_name / "color_template"
        out = RUNTIME_GAZEBO_MODELS / model_name / color.value

        env = jinja2.Environment(loader=jinja2.FileSystemLoader(str(src)))
        context = {"color": color.value}

        for path in src.rglob("*"):
            if not path.is_file():
                continue
            rel = path.relative_to(src)
            if path.suffix == ".j2":
                dest = out / rel.with_suffix("")
                dest.parent.mkdir(parents=True, exist_ok=True)
                dest.write_text(
                    env.get_template(rel.as_posix()).render(**context),
                    encoding="utf-8",
                )
            else:
                dest = out / rel
                dest.parent.mkdir(parents=True, exist_ok=True)
                shutil.copy(path, dest)

    def _generate_vehicle_models_from_bases(
        self,
        port_offsets: dict[int, int],
        base_port_in: int = 9002,
    ) -> None:

        RUNTIME_GAZEBO_MODELS.mkdir(parents=True, exist_ok=True)

        seen: set[tuple[str, Color]] = set()
        for veh in self.vehicles.values():
            model_name = veh.model(self.name)
            key = (model_name, veh.color)
            if key not in seen:
                seen.add(key)
                template = ARDUPILOT_GAZEBO_MODELS / model_name / "color_template"
                if template.exists():
                    self._render_color_model(model_name, veh.color)

        for sysid, veh in self.vehicles.items():
            model_name = veh.model(self.name)
            template_path = ARDUPILOT_GAZEBO_MODELS / model_name / "ardupilot"
            name = f"vehicle_{sysid}"
            new_model_path = RUNTIME_GAZEBO_MODELS / name
            if new_model_path.exists():
                shutil.rmtree(new_model_path)
            shutil.copytree(template_path, new_model_path)

            sdf_path = new_model_path / "model.sdf"
            with open(sdf_path, encoding="utf-8") as f:
                sdf = f.read()

            sdf = re.sub(r'<model name="[^"]+">', f'<model name="{name}">', sdf)
            sdf = sdf.replace(
                f"<uri>model://{model_name}/physics</uri>",
                f"<uri>model://{model_name}/{veh.color.value}</uri>",
            )

            port_in = base_port_in + port_offsets[sysid]
            port_out = port_in + 1
            sdf = re.sub(
                r"<fdm_port_in>\d+</fdm_port_in>",
                f"<fdm_port_in>{port_in}</fdm_port_in>",
                sdf,
            )
            sdf = re.sub(
                r"<fdm_port_out>\d+</fdm_port_out>",
                f"<fdm_port_out>{port_out}</fdm_port_out>",
                sdf,
            )
            if self.seed is not None:
                # Seeded: every physics step waits for this vehicle's SITL, so
                # the world only moves on the conductor's clock.
                sdf = re.sub(
                    r"(<fdm_port_out>\d+</fdm_port_out>)",
                    r"\1\n      <lockstep>1</lockstep>",
                    sdf,
                )

            with open(sdf_path, "w", encoding="utf-8") as f:
                f.write(sdf)

    def _update_world(self, world_path: Path) -> Path:
        RUNTIME_GAZEBO_WORLDS.mkdir(parents=True, exist_ok=True)
        out_path = RUNTIME_GAZEBO_WORLDS / world_path.name
        tree = ET.parse(world_path)
        root = tree.getroot()
        world_elem = root.find("world")

        if world_elem is None:
            raise ValueError("Could not find 'world' element in the XML.")

        self._read_physics(world_elem)
        self._add_markers_elements(world_elem)
        self._add_vehicle_elements(world_elem)

        tree.write(out_path)
        return out_path

    def _read_physics(self, world_elem: ET.Element) -> None:
        """Read the physics step; in a seeded run, let the conductor pace."""
        physics = world_elem.find("physics")
        step = None if physics is None else physics.findtext("max_step_size")
        self.physics_step_s = _DEFAULT_STEP_S if step is None else float(step)
        if self.seed is None or physics is None:
            return
        # Pacing only (never results): a throttled world would slow the run
        # below the conductor's `speedup`; 0 runs as fast as the gate allows.
        rate = physics.find("real_time_update_rate")
        if rate is not None and float(rate.text or "0") > 0:
            rate.text = "0"
        if self.clock_step_s is not None:
            steps = self.clock_step_s / self.physics_step_s
            if abs(steps - round(steps)) > 1e-9:
                logging.warning(
                    f"Gazebo step {self.physics_step_s:g} s does not divide the "
                    f"clock step {self.clock_step_s:g} s: each clock step then "
                    "ends up to one physics step late (still reproducible)."
                )

    def _add_markers_elements(self, world_elem: ET.Element):
        for mark in self.markers:
            marker_elem = self._generate_waypoint_element(mark)
            world_elem.append(marker_elem)

    def _generate_waypoint_element(self, w: GazMarker) -> ET.Element:
        model = ET.Element("model", name=f"{w.group}.{w.name}")
        x, y, z = w.pos

        ET.SubElement(model, "pose").text = f"{x} {y} {z} 0 0 0"
        link = ET.SubElement(model, "link", name="link")

        self._add_inertial(link)
        self._add_link_flags(link)
        ET.SubElement(link, "pose").text = "0 0 0 0 -0 0"

        visual = ET.SubElement(link, "visual", name="visual")
        self._add_visual(visual, w)

        ET.SubElement(model, "static").text = "0"
        ET.SubElement(model, "allow_auto_disable").text = "1"
        return model

    def _add_vehicle_elements(self, world_elem: ET.Element) -> None:
        for sysid, veh in self.vehicles.items():
            x, y, z, h = veh.home
            pose = XYZRPY(x, y, z, 0, 0, heading_to_yaw(h))
            vehicle_elem = self._generate_vehicle_element(f"vehicle_{sysid}", pose)
            world_elem.append(vehicle_elem)

    def _add_inertial(self, link: ET.Element) -> None:
        inertial = ET.SubElement(link, "inertial")
        inertia = ET.SubElement(inertial, "inertia")
        for tag, value in {
            "mass": "1",
            "ixx": "0.1",
            "ixy": "0",
            "ixz": "0",
            "iyy": "0.1",
            "iyz": "0",
            "izz": "0.1",
        }.items():
            target = inertial if tag == "mass" else inertia
            ET.SubElement(target, tag).text = value
        ET.SubElement(inertial, "pose").text = "0 0 0 0 -0 0"

    def _add_link_flags(self, link: ET.Element) -> None:
        for tag in ["self_collide", "enable_wind", "kinematic", "gravity"]:
            ET.SubElement(link, tag).text = "0"

    def _add_visual(self, visual: ET.Element, w: GazMarker) -> None:
        geometry = ET.SubElement(visual, "geometry")
        sphere = ET.SubElement(geometry, "sphere")
        ET.SubElement(sphere, "radius").text = str(w.radius)

        material = ET.SubElement(visual, "material")
        script = ET.SubElement(material, "script")
        ET.SubElement(script, "name").text = "Gazebo/Grey"
        ET.SubElement(
            script, "uri"
        ).text = "file://media/materials/scripts/gazebo.material"

        shader = ET.SubElement(material, "shader", type="pixel")
        ET.SubElement(shader, "normal_map").text = "__default__"
        ET.SubElement(material, "ambient").text = "0.3 0.3 0.3 1"
        ET.SubElement(material, "diffuse").text = COLOR_MAP.get(w.color)
        ET.SubElement(material, "specular").text = "0.01 0.01 0.01 1"
        ET.SubElement(material, "emissive").text = "0 0 0 1"

        ET.SubElement(visual, "pose").text = "0 0 0 0 -0 0"
        ET.SubElement(visual, "transparency").text = str(w.alpha)
        ET.SubElement(visual, "cast_shadows").text = "1"

    def _generate_vehicle_element(self, instance_name: str, pose: XYZRPY) -> ET.Element:
        model = ET.Element("model", name=instance_name)
        ET.SubElement(model, "pose").text = f"{pose}"
        include = ET.SubElement(model, "include")
        ET.SubElement(include, "uri").text = f"model://{instance_name}"
        return model
