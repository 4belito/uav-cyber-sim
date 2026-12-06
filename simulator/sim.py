"""
Launches multi-Vehicle simulation with ArduPilot SITL, logic, and optional
visualization.
"""

from __future__ import annotations

import json
import logging
import os
import socket
import subprocess
import time
from contextlib import ExitStack
from datetime import UTC, datetime
from functools import cache
from typing import TYPE_CHECKING, ClassVar, Generic

from simulator.clock import ClockSettings, Conductor, Role
from simulator.clock.participants import (
    ORACLE_PID,
    ClockConfig,
    VehRole,
    derive_seed,
    gcs_pids,
    sitl_gate_arg,
    vehicle_participants,
    vehicle_pid,
)
from simulator.config import (
    ARDU_LOGS_PATH,
    DATA_PATH,
    ENV_CMD_PYT,
    GCS_TELEM_WINDOW,
    LOGS_PATH,
    SITL_INSTANCE_STRIDE,
    SimPort,
    SitlPort,
    VehPort,
)
from simulator.entities import VehT
from simulator.external.sitl import resolve_sitl_build
from simulator.helpers.cleanup import clean_adsb_ptys, reset_run_outputs
from simulator.helpers.logging.setup_log import setup_logging
from simulator.helpers.math import connection_id
from simulator.helpers.processes import (
    OWNER_PID_ENV,
    SimProcess,
    create_process,
    stop_registered,
    terminate_groups,
    terminate_marked,
)
from simulator.runtime.manifest import (
    RunManifest,
    build_manifest,
    clock_manifest,
    write_manifest,
)
from simulator.runtime.vehicle_launcher import launch_vehicle

if TYPE_CHECKING:
    from collections.abc import Container, Iterable, Sequence
    from pathlib import Path
    from subprocess import Popen

    from simulator.configs import GCSConfig, GCSVehicleConfig, LogicConfig
    from simulator.oracle import Oracle
    from simulator.visualizer import Visualizer

# Keys of the streams derived from a seeded run's master seed (`derive_seed`).
_SITL_SEED_KEY = 1  # + sysid: each SITL's sensor noise
_NOISE_SEED_KEY = 2  # the Oracle's Remote ID channel noise

# Seeded runs' default SITL start time. Without `--start-time` SITL takes its
# GPS date and time from the host clock at launch, so same-seed runs would
# report different dates (SYSTEM_TIME, GPS time).
SEEDED_START_TIME = datetime(2026, 1, 1, tzinfo=UTC)


class Simulator(Generic[VehT]):
    """
    Manages a full multi-Vehicle simulation, including SITL, logic, proxy, GCS,
    and visualization.
    """

    oracle_name: str = "Oracle ⚪"
    logic_dir = DATA_PATH / "logic"
    gcs_dir = DATA_PATH / "gcs"
    # One atomic per-vehicle block, claimed at `base + offset`: our ports, plus
    # the GCS telemetry window expanded to one entry per slot (the allocator
    # probes one port per base), plus SitlPort — SITL binds those itself, so the
    # block isn't really free unless they are.
    veh_base_ports: ClassVar[list[int]] = [
        VehPort.ARP_SERIAL0,
        VehPort.LOGIC_ADSB,
        VehPort.ARP_SERIAL1,
        VehPort.ARP_SERIAL2,
        VehPort.LOGIC_RID,
        VehPort.ORC_RID,
        VehPort.LOGIC_CMD,
        VehPort.MITM_TELEM,
        VehPort.MITM_CMD,
        *range(GCS_TELEM_WINDOW, GCS_TELEM_WINDOW + SITL_INSTANCE_STRIDE),
        *SitlPort,
    ]
    max_gcss_per_veh: ClassVar[int] = SITL_INSTANCE_STRIDE

    def __init__(
        self,
        visualizer: Visualizer[VehT],
        oracle: Oracle,
        terminals: list[SimProcess] | None = None,
        suppress_output: list[SimProcess] | None = None,
        verbose: int = 1,
        speedup: float = 1.0,
        seed: int | None = None,
        clock_step_s: float = 0.01,
        start_time: datetime | None = None,
    ):
        """
        Configure how the scenario held by `oracle` is executed.

        `seed` makes the run reproducible: the same scenario and seed give the
        same data, however loaded the host is and whatever `speedup`. Every
        process then follows one shared sim clock (`simulator.clock`), stepped
        `clock_step_s` at a time — each message between two processes takes
        exactly one step — and the seed sets ArduPilot's sensor noise and the
        Oracle's channel noise. `None` (the default) runs free, on the wall
        clock, exactly as before. `speedup` only paces a seeded run.

        `start_time` is the date and time the vehicles' GPS reports at launch,
        e.g. `datetime(2026, 1, 1, tzinfo=UTC)`; it must carry a timezone (a
        naive one would mean different instants on different machines). Seeded
        runs default to `SEEDED_START_TIME`, so it is the same every run; free
        runs default to the host clock, as before.
        """
        if terminals is None:
            terminals = []
        if suppress_output is None:
            suppress_output = [SimProcess.ARDUPILOT, SimProcess.ADSB_SOCAT]
        self.visualizer = visualizer
        self.oracle = oracle
        self.gra_origin = self.visualizer.gra_origin
        self.terminals = terminals
        self.suppress = suppress_output
        self.veh_telem_ports: dict[int, list[int]] = {}
        self.unassigned_procs: dict[int, dict[SimProcess, Popen[bytes]]] = {}
        self.orc_port_offset: int
        self.verbose = verbose
        self.speedup = speedup  # SITL clock multiplier: how fast, not what
        self.seed = seed
        self.clock_step_us = round(clock_step_s * 1e6)
        if start_time is not None and start_time.tzinfo is None:
            raise ValueError(
                "start_time needs a timezone, e.g. datetime(2026, 1, 1, tzinfo=UTC)"
            )
        if start_time is None and seed is not None:
            start_time = SEEDED_START_TIME
        self.start_time = start_time
        self.conductor: Conductor | None = None
        self.manifest: RunManifest | None = None
        setup_logging(
            LOGS_PATH / f"{self.oracle_name}.log", verbose=verbose, console_output=True
        )

    def launch(self) -> None:
        """
        Launch the vehicles, the visualizer and the GCSs.

        Binds `self.oracle` to the run as its last step, so `simulator.oracle`
        (or the Oracle you passed in) is ready to `run()` when this returns.

        Simulation-wide ports are claimed first (few, and QGC's is fixed), then
        the vehicle search excludes them, so the two groups stay disjoint however
        far the vehicle blocks climb.

        Every GCS's controllers are validated first (`SimGCS.check_controllers`),
        so a misconfigured one fails before any process starts.

        Processes this kernel launched for an earlier run that are still up (a
        visualizer left on screen), and any orphaned by a kernel that crashed or
        restarted, are stopped first, so they hold no ports or locks. Every
        process launched from here on carries this process's pid as the run
        owner: they stop themselves if it dies. The previous run's outputs in
        `data/`, `logs/` and the SITL logs are then deleted (mission files are
        kept), so each launch writes a fresh, unmixed set; the scenario is
        recorded in `data/manifest.json`.
        """
        if self.seed is not None:
            self._check_seeded_scenario()
        from simulator.visualizer.QGroundControl.qgc import QGC

        if isinstance(self.visualizer, QGC):
            # Seeded: QGC only watches, through a one-way relay (no SITL input).
            self.visualizer.read_only = self.seed is not None
        self._prepare_run()
        orc_ports = [SimPort.ORC_DONE]
        veh_ports = self.veh_base_ports
        if self.seed is not None:
            orc_ports.append(SimPort.ORC_CLOCK)
            veh_ports = [*veh_ports, VehPort.ADSB_SERIAL5]
        self.orc_port_offset = self._find_port_offsets(
            orc_ports, 1, {int(SimPort.QGC_TELEM)}
        )[0]
        sim_ports = {
            int(SimPort.QGC_TELEM),
            *(port + self.orc_port_offset for port in orc_ports),
        }
        self._sync_visualizer()
        port_offsets = self._find_port_offsets(
            veh_ports, len(self.oracle.vehicles), sim_ports
        )
        port_offsets_dict: dict[int, int] = {}
        for sysid, offset in zip(
            sorted(self.oracle.vehicles), port_offsets, strict=True
        ):
            port_offsets_dict[sysid] = offset
            self.oracle.vehicles[sysid].port_offset = offset
        self._assign_telem_ports()
        if self.seed is not None:
            self.conductor = self._open_conductor()
        self._save_logic_configs()
        self._save_gcs_configs()
        self.visualizer.launch(port_offsets_dict)
        self._launch_gcses()
        self._launch_unassigned_vehicles()
        # Wired up here: the Oracle's dependencies exist only now.
        noise_seed = 0
        if self.seed is not None:
            noise_seed = (
                derive_seed(self.seed, _NOISE_SEED_KEY)
                if self.oracle.seed is None
                else self.oracle.seed
            )
        self.oracle.bind(
            self.gra_origin,
            port_offset=self.orc_port_offset,
            conductor=self.conductor,
            noise_seed=noise_seed,
        )
        self.manifest = build_manifest(
            self.oracle, visualizer=self.visualizer.name, speedup=self.speedup
        )
        if self.seed is not None:
            self.manifest["clock"] = clock_manifest(
                self.seed, self.clock_step_us / 1e6, self.start_time
            )
        write_manifest(self.manifest)

    # -- seeded runs ---------------------------------------------------------

    def _check_seeded_scenario(self) -> None:
        """Reject, before anything starts, what a seeded run cannot clock yet."""
        from simulator.localization.game.observer import ObserverGame
        from simulator.planner.plans.game import GamePlan

        unsupported: list[str] = []
        if self.visualizer.name == "Gazebo":
            unsupported.append("the Gazebo visualizer (no Gazebo clock gate yet)")
        if self.oracle.network_sim:
            unsupported.append("Oracle(network_sim=True)")
        for sysid, veh in sorted(self.oracle.vehicles.items()):
            if veh.mitm is not None:
                unsupported.append(f"vehicle {sysid}'s MITM proxy")
            if isinstance(veh.plan, GamePlan):
                unsupported.append(f"vehicle {sysid}'s GamePlan")
        for name, gcs in self.oracle.gcss.items():
            if any(isinstance(spec, ObserverGame) for spec in gcs.controllers):
                unsupported.append(f"GCS {name}'s ObserverGame controller")
        if unsupported:
            raise NotImplementedError(
                "A seeded (reproducible) run does not support yet: "
                + "; ".join(unsupported)
                + ". Run it with seed=None."
            )

    def _open_conductor(self) -> Conductor:
        """Bind the run's clock; `Oracle.run` drives it."""
        expected: dict[int, Role] = {ORACLE_PID: Role.SOFTWARE}
        for sysid in self.oracle.vehicles:
            expected.update(vehicle_participants(sysid))
        for pid in gcs_pids(self.oracle.gcss).values():
            expected[pid] = Role.SOFTWARE
        settings = ClockSettings(step_us=self.clock_step_us, speedup=self.speedup)
        conductor = Conductor(
            expected,
            port=SimPort.ORC_CLOCK + self.orc_port_offset,
            settings=settings,
        )
        logging.info(
            f"🎲 Seeded run (seed {self.seed}): {len(expected)} processes on one "
            f"clock, {self.clock_step_us / 1000:g} ms steps"
        )
        return conductor

    def _clock_config(self, pid: int) -> ClockConfig:
        """Return what process `pid` needs to join this run's clock."""
        if self.conductor is None:
            raise RuntimeError("not a seeded run")
        host, port = self.conductor.address
        return {"host": host, "port": port, "pid": pid, "step_us": self.clock_step_us}

    def _prepare_run(self) -> None:
        """Validate configuration and prepare a clean run environment."""
        for gcs in self.oracle.gcss.values():
            gcs.check_controllers()
        stop_registered(dead_owners_only=True)
        stop_registered(owners={os.getpid()})
        # Every run starts from empty output folders, so a re-run in the same
        # kernel never appends to the last run's files; this kernel's log file
        # is reopened inside the fresh `logs/`.
        reset_run_outputs()
        setup_logging(
            LOGS_PATH / f"{self.oracle_name}.log",
            verbose=self.verbose,
            console_output=True,
        )
        os.environ[OWNER_PID_ENV] = str(os.getpid())

    def preview(self):
        """
        Render a static preview of the configured simulation
        before launch.
        """
        self._sync_visualizer()
        self.visualizer.preview()

    def _sync_visualizer(self) -> None:
        """
        Register the scenario's vehicles with the visualizer.

        Done here rather than when a vehicle is added, so the Oracle can own the
        scenario without needing to know about the visualizer, and vehicles may
        be added before or after the Simulator is built.
        """
        for veh in self.oracle.vehicles.values():
            self.visualizer.add_vehicle(veh)

    def _launch_gcses(self):
        """Launch each GCS process; a GCS then spawns the vehicles it owns."""
        for gcs_name, gcs in self.oracle.gcss.items():
            terminals = self.terminals if gcs.terminals is None else gcs.terminals
            suppress = self.suppress if gcs.suppress is None else gcs.suppress
            verbose = self.verbose if gcs.verbose is None else gcs.verbose
            gcs_config_path = self.gcs_dir / f"gcs_config_{gcs_name}.json"
            gcs_cmd = (
                f'python3 -m simulator.gcs --config-path "{gcs_config_path}"'
                f" --verbose {verbose}"
            )
            p = create_process(
                gcs_cmd,
                after="exec bash",
                visible=SimProcess.GCS in terminals,
                suppress_output=SimProcess.GCS in suppress,
                title=f"GCS: {gcs_name}",
                env_cmd=ENV_CMD_PYT,
                role=SimProcess.GCS,
            )
            logging.info(f"🚀 GCS {gcs_name} launched (PID {p.pid})")

    def run(self, timeout: float | None = None) -> bool:
        """
        Launch the simulation and block until every mission completes.

        Convenience for the usual `launch()` then `oracle.run()` pairing. Call
        the two separately when you need to do something in between — inspect
        the spawned processes, or watch the visualizer come up before flying.

        `timeout` is a cap in **sim seconds** (the vehicles' telemetry clock, so
        `speedup` doesn't change it) on the flying, and the way to run a scenario
        with no ending of its own — a pursuit where nobody is caught, drones told
        to hover forever, a plan that wedges. When it expires the run is torn
        down by `stop()` rather than left hanging, and so it is on Ctrl-C or any
        error; a run that finishes on its own is left up, as before, so the
        visualizer stays on screen. The default `None` waits forever.

        Returns True when every mission completed, False when the timeout
        stopped the run first. The outcome is added to `data/manifest.json`.
        """
        self.launch()
        t0 = time.monotonic()
        try:
            with ExitStack() as overlays:
                self._enter_localization_overlays(overlays)
                completed = self.oracle.run(timeout=timeout)
        except BaseException:
            # Ctrl-C too: a half-stopped run holds ports and fails the next launch.
            self._record_outcome(None, timeout, t0)
            self.stop()
            raise
        if completed:
            # GCS-owned vehicles were torn down by their GCS; these have none.
            self._stop_unassigned_vehicles()
        else:
            self.stop()
        self._record_outcome(completed, timeout, t0)
        return completed

    def _enter_localization_overlays(self, stack: ExitStack) -> None:
        """Start live Gazebo overlays for GCSs with localization configured."""
        if self.visualizer.name != "Gazebo":
            return
        from simulator.visualizer.gazebo.gazebo import Gazebo

        visualizer = self.visualizer
        if not isinstance(visualizer, Gazebo) or not visualizer.show_localization:
            return

        from simulator.localization.config import LocalizationSpec
        from simulator.visualizer.gazebo.live_markers import LocalizationOverlay

        for gcs in self.oracle.gcss.values():
            if not any(isinstance(c, LocalizationSpec) for c in gcs.controllers):
                continue
            observers = {
                vehicle.sysid: vehicle.color
                for vehicle in gcs.vehicles
                if vehicle.report_rid_rx
            }
            if not observers:
                continue
            stack.enter_context(
                LocalizationOverlay(
                    self.oracle,
                    gcs,
                    observers,
                    show_ranges=visualizer.show_localization_ranges,
                )
            )

    def _record_outcome(
        self, completed: bool | None, timeout: float | None, t0: float
    ) -> None:
        """Add how the run ended to the manifest (`completed=None`: aborted)."""
        if self.manifest is None:
            return
        self.manifest["run"] = {
            "completed": completed,
            "timeout_s": timeout,
            "wall_time_s": round(time.monotonic() - t0, 3),
        }
        write_manifest(self.manifest)

    def _stop_unassigned_vehicles(self) -> None:
        """Stop the processes of vehicles no GCS owns (their missions are over)."""
        backends = {SimProcess.ARDUPILOT, SimProcess.ADSB_SOCAT}
        roles = [
            (r, p) for veh in self.unassigned_procs.values() for r, p in veh.items()
        ]
        terminate_groups(p.pid for r, p in roles if r not in backends)
        terminate_groups(p.pid for r, p in roles if r in backends)
        for _, proc in roles:
            proc.poll()
        self.unassigned_procs.clear()

    def stop(self) -> None:
        """
        Stop the simulation, in whatever state it is in.

        Winds down the Oracle's threads, closes its sockets, then kills every
        process the run spawned — SITL, logic, MITM, ADS-B, the GCSs and the
        visualizer — and removes the ADS-B PTY links. Data and log folders are
        left untouched, so trajectories recorded so far stay plottable; `clean()`
        is the one that wipes those, and is still what you want before a *new*
        run in the same kernel.

        Every process this run launched (it is in the process registry, see
        `simulator.helpers.processes`) is stopped as a whole process group, all
        at once and *gracefully* first (SIGTERM): the GCS, Logic, MITM and ADS-B
        processes flush their data (see `ManagedProcess`), and QGroundControl /
        Gazebo exit cleanly; only what ignores SIGTERM for 2 s is SIGKILLed.
        This returns as soon as everything is gone. A sweep by run marker then
        catches anything unregistered that *this* run launched (e.g. the inner
        process of a visible terminal), the same way (`terminate_marked`).

        Only this run is touched: another kernel's simulation, and any process the
        simulator did not start, keep running.
        """
        # Release the Oracle's in-process sockets before hunting port holders;
        # the clock's too, in case the launch failed before the Oracle got it.
        self.oracle.close()
        if self.conductor is not None:
            self.conductor.close()
        self.visualizer.stop()
        n = stop_registered(owners={os.getpid()})
        self.unassigned_procs.clear()
        terminate_marked(owners={os.getpid()})
        clean_adsb_ptys(sysids=self.oracle.vehicles)
        logging.info(f"🛑 Simulation stopped ({n} process groups)")

    def _launch_unassigned_vehicles(self) -> None:
        """
        Launch the vehicles no GCS monitors.

        A vehicle's processes are normally spawned by its first GCS; one with no
        GCS at all still has to fly, so the Simulator owns it instead. It emits
        no telemetry (`gcs_telem_ports` is empty) and reports completion to the
        Oracle directly from its logic process.
        """
        for sysid, veh in self.oracle.vehicles.items():
            if veh.owner_gcs is not None:
                continue
            veh_config = self._build_veh_config(
                sysid,
                telem_port=GCS_TELEM_WINDOW + veh.port_offset_required,
                owner=True,
            )
            self.unassigned_procs[sysid] = launch_vehicle(
                veh_config, self.terminals, self.suppress
            )
            logging.info(f"🚀 Vehicle {sysid} launched (monitored by no GCS)")

    def _assign_telem_ports(self) -> None:
        """
        Assign one telemetry listener port per (vehicle, GCS) pair.

        A UDP port has a single binder, so each GCS watching a vehicle needs its
        own: the k-th takes `GCS_TELEM_WINDOW + k + offset` from the window
        already claimed with the rest of the vehicle's block. Every port is thus
        derivable from the vehicle's offset, and the list is aligned
        index-by-index with `veh.all_gcss` (owner first).
        """
        for sysid, veh in self.oracle.vehicles.items():
            offset = veh.port_offset_required
            n_gcss = len(veh.all_gcss)
            if n_gcss > self.max_gcss_per_veh:
                raise ValueError(
                    f"Vehicle {sysid} is monitored by {n_gcss} GCSs, but "
                    f"only {self.max_gcss_per_veh} telemetry ports fit in its "
                    f"window. The ceiling is ArduPilot's instance stride, which "
                    f"cannot be raised — a second window base "
                    f"would be needed instead."
                )
            self.veh_telem_ports[sysid] = [
                GCS_TELEM_WINDOW + k + offset for k in range(n_gcss)
            ]

    def _save_logic_configs(self):
        """Save the logic configurations for each Vehicle."""
        self.logic_dir.mkdir(parents=True, exist_ok=True)
        for sysid, veh in self.oracle.vehicles.items():
            home_heading = self.visualizer.gra_home(veh).heading
            logic_config: LogicConfig = {
                "sysid": sysid,
                "gra_origin_dict": self.gra_origin.unpose()._asdict(),
                "home_heading": home_heading,
                "veh_port_offset": veh.port_offset_required,
                "oracle_port_offset": self.orc_port_offset,
                "plan_spec": veh.plan.get_spec().to_dict(),
                "mitm": veh.mitm is not None,
                "gcs_telem_ports": self.veh_telem_ports[sysid],
                "rid_frequency": self.oracle.rid_frequency,
                "spoof": veh.spoof_spec(),
                "report_rid_rx": veh.report_rid_rx,
            }
            if self.conductor is not None:
                pid = vehicle_pid(sysid, VehRole.LOGIC)
                logic_config["clock"] = self._clock_config(pid)
                logic_config["owned_by_gcs"] = veh.owner_gcs is not None
            config_path = self.logic_dir / f"logic_config_{sysid}.json"
            with config_path.open("w") as f:
                json.dump(logic_config, f, indent=2)

    def _save_gcs_configs(self):
        self.gcs_dir.mkdir(parents=True, exist_ok=True)
        for gcs_name, gcs in self.oracle.gcss.items():
            terminals = self.terminals if gcs.terminals is None else gcs.terminals
            suppress = self.suppress if gcs.suppress is None else gcs.suppress
            veh_configs: list[GCSVehicleConfig] = []
            for veh in gcs.vehicles:
                # This GCS's index in veh.all_gcss -> telem port.
                idx = next(i for i, g in enumerate(veh.all_gcss) if g is gcs)
                veh_configs.append(
                    self._build_veh_config(
                        veh.sysid,
                        telem_port=self.veh_telem_ports[veh.sysid][idx],
                        # Not `idx == 0`: with no owner, the first *monitor* is
                        # at index 0, and the Simulator launches the vehicle too.
                        owner=veh.owner_gcs is gcs,
                    )
                )
            gcs_config: GCSConfig = {
                "name": gcs_name,
                "oracle_port_offset": self.orc_port_offset,
                "record_positions": gcs.record_positions,
                "controllers": [spec.to_dict() for spec in gcs.controllers],
                "vehicles": veh_configs,
                "terminals": terminals,
                "suppress": suppress,
                # For resolving an intervention's ENU waypoints to geodetic targets.
                "gra_origin": self.gra_origin.unpose()._asdict(),
            }
            if self.conductor is not None:
                pid = gcs_pids(self.oracle.gcss)[gcs_name]
                gcs_config["clock"] = self._clock_config(pid)

            config_path = self.gcs_dir / f"gcs_config_{gcs_name}.json"
            with config_path.open("w") as f:
                json.dump(gcs_config, f, indent=2)

    def _ports_available(self, ports: Iterable[int], reserved: Container[int]) -> bool:
        """
        Whether every one of `ports` is free to bind and unclaimed.

        Both transports are probed. A block mixes TCP users (SITL serials, the
        ZMQ sockets) with UDP ones (the GCS links, SITL's own RCIN/Gazebo
        ports), and testing only one would hand out a port another process
        already holds on the other.

        `reserved` names ports already spoken for but not yet bound, which the
        probe alone would wrongly report as free.
        """
        for port in ports:
            if port in reserved:
                return False
            for kind in (socket.SOCK_STREAM, socket.SOCK_DGRAM):
                with socket.socket(socket.AF_INET, kind) as sock:
                    sock.settimeout(0.01)
                    try:
                        sock.bind(("0.0.0.0", port))
                    except Exception:
                        return False
        return True

    def _find_port_offsets(
        self,
        base_ports: Sequence[int],
        n_ports: int,
        reserved: Container[int] = frozenset(),
    ) -> list[int]:
        """
        Find `n_ports` offsets whose whole per-vehicle block is available.

        An offset is taken only if *every* base port is free at it, so a
        vehicle's ports always come as one stride-wide block.
        """
        offsets: list[int] = []
        offset = 0
        while len(offsets) < n_ports:
            if self._ports_available((b + offset for b in base_ports), reserved):
                offsets.append(offset)
            offset += SITL_INSTANCE_STRIDE
        return offsets

    def _build_veh_config(
        self,
        sysid: int,
        telem_port: int,
        owner: bool,
    ) -> GCSVehicleConfig:
        veh = self.oracle.vehicles[sysid]

        port_offset = veh.port_offset_required
        eeprom_path = ARDU_LOGS_PATH / f"veh_{sysid}" / "eeprom.bin"
        if eeprom_path.exists():
            eeprom_path.unlink()
        inst = port_offset // SITL_INSTANCE_STRIDE
        frame = veh.model(self.visualizer.name)
        firmware = veh.model.firmware
        binary, sitl_model, default_params = resolve_sitl_build(frame, firmware)
        # Seeded: SERIAL5 reaches the ADS-B injector over TCP (ADSB_SERIAL5),
        # not through a socat PTY pair.
        serial5 = f"uart:/tmp/adsb_{sysid}_ardupilot:57600"
        if self.conductor is not None:
            serial5 = f"tcpclient:127.0.0.1:{VehPort.ADSB_SERIAL5 + port_offset}"
        arp_cmd = [
            str(binary),
            "--model",
            sitl_model,
            "-I" + str(inst),
            "--speedup",
            str(self.speedup),
            "--sysid",
            str(connection_id(sysid)),
            "--base-port",
            str(VehPort.ARP_SERIAL0 + port_offset),
            "--slave 0",
            "--sim-address=127.0.0.1",
            "--home",
            self.visualizer.gra_home(veh).to_str(),
            f"--serial5={serial5}",
            "--defaults",
            ",".join(
                default_params + veh.parms + self.visualizer.sitl_param_files(veh)
            ),
        ]
        socat_cmd = (
            f"socat -d -d"
            f" pty,raw,echo=0,link=/tmp/adsb_{sysid}_ardupilot"
            f" pty,raw,echo=0,link=/tmp/adsb_{sysid}_injector"
        )
        adsb_clock_arg = ""
        if self.conductor is not None and self.seed is not None:
            # Seeded: SITL joins the clock, with its own sensor-noise seed.
            _require_fork_options(binary)
            gate = self._clock_config(vehicle_pid(sysid, VehRole.SITL))
            sitl_seed = derive_seed(self.seed, _SITL_SEED_KEY, sysid)
            arp_cmd += [
                f"--clock-gate={sitl_gate_arg(gate)}",
                f"--seed={sitl_seed}",
            ]
            socat_cmd = ""
            adsb_clock = self._clock_config(vehicle_pid(sysid, VehRole.ADSB))
            adsb_clock_arg = f" --clock '{json.dumps(adsb_clock)}'"

        if self.start_time is not None:
            # SITL takes UNIX seconds.
            arp_cmd.append(f"--start-time={int(self.start_time.timestamp())}")
        arp_cmd.extend(self.visualizer.add_sitl_args(veh))
        logic_config_path = str(self.logic_dir / f"logic_config_{sysid}.json")
        mitm_strategy = veh.mitm
        mitm_enabled = mitm_strategy is not None
        # The MITM fans telemetry out, so it needs every monitoring GCS's port.
        telem_ports = ",".join(str(port) for port in self.veh_telem_ports[sysid])
        telem_ports_arg = f" --telem-ports {telem_ports}" if telem_ports else ""
        # Index-aligned with telem_ports, so a strategy can log GCS names, not indices.
        gcs_names = [g.name for g in veh.all_gcss]
        gcs_names_arg = f" --gcs-names '{json.dumps(gcs_names)}'" if gcs_names else ""
        mitm_cmd = (
            (
                f"python3 -m simulator.mitm"
                f" --sysid {sysid}"
                f" --port-offset {port_offset}"
                f" --spec '{json.dumps(mitm_strategy.get_spec().to_dict())}'"
                f"{telem_ports_arg}"
                f" --gra-origin '{json.dumps(self.gra_origin.unpose()._asdict())}'"
                f"{gcs_names_arg}"
                f" --verbose {self.verbose}"
            )
            if mitm_strategy is not None
            else ""
        )
        veh_config: GCSVehicleConfig = {
            "sysid": sysid,
            "veh_port_offset": port_offset,
            "telem_port": telem_port,
            "owner": owner,
            "ardupilot_cmd": " ".join(arp_cmd),
            "logic_cmd": (
                f"python3 -m simulator.logic"
                f' --config-path "{logic_config_path}"'
                f" --verbose {self.verbose}"
            ),
            "socat_cmd": socat_cmd,
            "adsb_cmd": (
                f"python3 -m simulator.adsb_injector"
                f" --sysid {sysid}"
                f" --port-offset {port_offset}"
                f"{adsb_clock_arg}"
                f" --verbose {self.verbose}"
            ),
            "mitm": mitm_enabled,
            "mitm_cmd": mitm_cmd,
        }
        return veh_config


@cache
def _require_fork_options(binary: Path) -> None:
    """
    Fail early if a SITL binary predates the fork's seeded-run options.

    `--clock-gate` (every seeded run) and `--active-serial` (QGC view-only)
    come from the same ArduPilot fork patch, so both are checked together.
    """
    try:
        out = subprocess.run(
            [str(binary), "--help"], capture_output=True, text=True, timeout=10
        )
        usage = out.stdout + out.stderr
    except (OSError, subprocess.TimeoutExpired) as exc:
        raise RuntimeError(f"Cannot run SITL binary {binary}: {exc}") from exc
    missing = [opt for opt in ("--clock-gate", "--active-serial") if opt not in usage]
    if missing:
        raise RuntimeError(
            f"{binary} has no {', '.join(missing)} option, which a seeded run "
            "needs: rebuild it from the ArduPilot fork (e.g. `./waf build "
            "--target bin/arducopter` in ardupilot/)."
        )
