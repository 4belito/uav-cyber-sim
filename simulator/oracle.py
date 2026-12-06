"""Oracle: Remote ID relay, position tracking, and mission-completion detection."""

from __future__ import annotations

import json
import logging
import pickle
import re
import subprocess
import threading
import time
import unicodedata
from contextlib import ExitStack
from typing import TYPE_CHECKING, ClassVar, Literal

import matplotlib.pyplot as plt
import numpy as np
import zmq
from matplotlib.colors import to_rgb

from simulator.clock import ClockClient, ClockStalled, run_stepped
from simulator.clock.participants import ORACLE_PID, VehRole, gcs_pids, vehicle_pid
from simulator.clock.zmq_link import EpochReceiver, EpochSender
from simulator.config import DATA_PATH, Color, SimPort, VehPort
from simulator.entities.riddata import RIDReception
from simulator.helpers.connections import create_zmq_socket, create_zmq_sockets
from simulator.helpers.connections.mavlink.streams import make_json_safe
from simulator.helpers.coordinates import ENU
from simulator.helpers.logging.data_logger import DataLogger
from simulator.helpers.logging.log_reader import read_true_track
from simulator.runtime.grid import Grid

if TYPE_CHECKING:
    from collections.abc import Callable, Iterable
    from contextlib import AbstractContextManager
    from pathlib import Path

    from matplotlib.figure import Figure
    from mpl_toolkits.mplot3d import Axes3D

    from simulator.clock import Conductor
    from simulator.entities import SimGCS, SimVehicle
    from simulator.entities.radio import RadioModel
    from simulator.entities.riddata import RIDData, RIDFrame
    from simulator.helpers.coordinates import GRA, ENUs, GRAPose, GRAs

# Ground-axis plot floor (m), so a straight-line flight isn't zoomed to noise.
MIN_PLOT_SPAN = 5.0
# Up-axis floor (m) — smaller, since altitude detail is worth seeing.
MIN_UP_SPAN = 1.0
GCS_MARKERS = ("^", "s", "D", "v", "P", "X", "*", "<", ">", "h")
COLOR_EMOJI_LABELS = {
    "🟦": "BLUE",
    "🟩": "GREEN",
    "🟥": "RED",
    "🟧": "ORANGE",
    "🟨": "YELLOW",
    "⬛": "BLACK",
    "⬜": "WHITE",
}

TX_LOOP_SLEEP = 0.01
RX_LOOP_SLEEP = 0.10
# A worker still busy past this is wedged; the run is ending anyway.
THREAD_JOIN_TIMEOUT = 2.0


def _legend_safe(name: str) -> str:
    """
    Return a plot-font-safe GCS label without losing color identity.

    GCS names often carry a colour emoji (`GCS_🟩🟦`), and matplotlib's default
    font has no glyph for those: it warns once per character and draws a
    placeholder box. Replace supported color emoji with ASCII tags such as
    `GCS [GREEN] [BLUE]`, then drop any other unsupported characters. The GCS
    keeps its real name everywhere else, including its trajectory file.
    """
    for emoji, color_name in COLOR_EMOJI_LABELS.items():
        name = re.sub(rf"[_\-\s]*{re.escape(emoji)}", f" [{color_name}]", name)
    kept = "".join(
        ch for ch in name if ord(ch) <= 0xFFFF and unicodedata.category(ch) != "So"
    ).strip(" _-·")
    return kept or name


class Oracle:
    """
    Oracle class for vehicle-to-vehicle communication and simulation coordination.

    Establishes and maintains MAVLink connections to Vehicle logic processes, retrieves
    positions, and listens for plan-completion signals.
    """

    _active: ClassVar[set[Oracle]] = set()

    def __init__(
        self,
        transmission_range: float = 100.0,
        record_positions: bool = True,
        network_sim: bool = False,
        rid_frequency: int = 5,
        rid_enabled: bool = True,
        radio: RadioModel | None = None,
        seed: int | None = None,
    ) -> None:
        """
        Configure an Oracle. It is not usable until `bind` supplies the
        launch-time wiring, which `Simulator.launch()` does for you.

        Everything the Oracle itself decides is an argument here:

        * `rid_enabled` — relay Remote ID between vehicles at all. Turn it off
          and no vehicle ever hears another, so nothing avoids anything; the
          Oracle still receives each vehicle's own beacons, so `record_positions`
          and the plots keep working.
        * `transmission_range` — inter-vehicle Remote ID range, in metres.
        * `rid_frequency` — how often each vehicle broadcasts Remote ID, in Hz.
          The transmit half of the same model as `transmission_range`; the
          Simulator passes it to each vehicle's logic process.
        * `record_positions` — keep each vehicle's Remote ID track for
          `plot_trajectories`; covers every vehicle, GCS-monitored or not. It
          also logs the Oracle's view of the radio channel to
          `data/oracle/veh_<sysid>.jsonl`: every beacon received from that
          vehicle (`rid_tx`: as broadcast, plus its true position/velocity)
          and, with a `radio` model, every copy delivered to a receiver
          (`rid_rx`: receiver, RSSI, Doppler).
        * `network_sim` — relay Remote ID through the external `uli-net-sim` RF
          model instead of the plain range check. Needs that tool installed at
          `/usr/uli-net-sim`; the range check is used when it is off.
        * `radio` — a `RadioModel` for the Remote ID physical layer: the
          physics of every link (one model for all vehicles). When set, each
          received `RIDReception` contains Oracle-computed RSSI and Doppler
          measurements, based on the *true* positions and velocities of both
          vehicles. These are separate from the possibly spoofed beacon. With
          no radio model, receptions have no measurements. Not supported
          together with `network_sim`. Whether a beacon is heard at all is
          still decided by `transmission_range` between *broadcast* positions.
        * `seed` — seeds the measurement noise (RSSI and Doppler) when the
          radio model has any.

        Settings that cross a process boundary (heartbeat and stream rates, SITL
        speedup) are not here — they live in `simulator.params.simulation`,
        because the vehicle, GCS and SITL processes read them, not the Oracle.
        """
        self.transmission_range = transmission_range
        self.record_positions = record_positions
        self.network_sim = network_sim
        self.rid_frequency = rid_frequency
        self.rid_enabled = rid_enabled
        if radio is not None and network_sim:
            raise ValueError("`radio` is not supported together with `network_sim`")
        self.radio = radio
        self.seed = seed
        self._rng = np.random.default_rng(seed)
        # Latest *true* position and velocity of each vehicle, from its
        # `RIDFrame`s; the channel model needs them and nothing else may see them.
        self._true_pos: dict[int, ENU] = {}
        self._true_vel: dict[int, ENU] = {}
        # `paths` is the *transmitted* RID track (an attacker's spoofed position);
        # `true_paths` is the real one, filled on demand by `load_true_paths`.
        self.paths: dict[int, ENUs] = {}
        self.true_paths: dict[int, ENUs] = {}
        self.grid = Grid(cell_size=transmission_range * 1.01)
        self._seen_in_grid: set[int] = set()
        self._bound = False
        self._shutdown = threading.Event()
        # Sim-time clock for `run(timeout=)` — see `_wait_for` for how the
        # per-vehicle boot clocks are reconciled into one deadline.
        self._sim_now = 0.0
        self._sim_deadline: float | None = None

        # The scenario, owned here (the Simulator only decides how to execute it).
        self.vehicles: dict[int, SimVehicle] = {}
        self.gcss: dict[str, SimGCS] = {}

        # Filled in by `bind`, once the Simulator has assigned port offsets.
        self.gra_origin: GRA
        self.sysids: list[int] = []
        self.n_entities = 0
        self.rid_in_socks: dict[int, zmq.Socket[bytes]] = {}
        self.rid_out_socks: dict[int, zmq.Socket[bytes]] = {}
        self.done_sock: zmq.Socket[bytes]
        self.rid_in_threads: dict[int, threading.Thread] = {}
        self.rid_out_threads: dict[int, threading.Thread] = {}
        self.done_thread: threading.Thread
        self.stop_sys: dict[int, threading.Event] = {}
        self.stop_gcs: dict[str, threading.Event] = {}
        self.rid_locks: dict[int, threading.Lock] = {}
        # Channel log, one per transmitting vehicle (see `record_positions`).
        self._channel_logs: dict[int, DataLogger] = {}

        # Seeded runs only (see `_run_seeded`): the run's clock, the base seed of
        # the per-beacon channel noise, and the Remote ID links as stepped links.
        self._conductor: Conductor | None = None
        self._clock_client: ClockClient | None = None
        self._noise_seed = 0
        self._rid_receivers: dict[int, EpochReceiver[RIDFrame]] = {}
        self._rid_senders: dict[int, EpochSender] = {}

        # What `run` keeps up while flying, and what ends the run's processes
        # when it returns or fails (see `bind`).
        self._run_overlays: (
            Callable[[], list[AbstractContextManager[object]]] | None
        ) = None
        self._on_run_end: Callable[[bool | None], None] | None = None
        self._frames: dict[int, list[RIDFrame]] = {}
        self._done_sysids: set[int] = set()
        self._newly_done: list[int] = []
        self._last_act_us: int | None = None
        self._timeout_s: float | None = None
        self._timed_out = False

    def add_vehicle(self, vehicle: SimVehicle) -> None:
        """
        Add a vehicle to the scenario, registering every GCS monitoring it.

        A vehicle may be monitored by zero, one or several GCSs; any of them not
        registered yet is added along with it. Raises if the vehicle is already
        in the scenario.
        """
        if vehicle.sysid in self.vehicles:
            raise ValueError(
                f"Vehicle {vehicle.sysid} is already in the scenario; "
                "each sysid can only be added once."
            )
        self.vehicles[vehicle.sysid] = vehicle
        for gcs in list(vehicle.all_gcss):
            self._register_gcs(gcs)

    def add_gcs(self, gcs: SimGCS) -> None:
        """
        Add a GCS to the scenario together with the vehicles it monitors.

        The vehicles are the ones already linked to the GCS (through
        `gcs.own(vehicle)` / `gcs.monitor(vehicle)`). One already in the
        scenario is left as is, so it simply ends up monitored by several
        GCSs; a new one is added.

        Adding the same GCS twice is a no-op, because a GCS also arrives here
        indirectly: adding one GCS registers every other GCS of the vehicles it
        shares. Only a *different* GCS reusing a registered name is an error.
        """
        known = self.gcss.get(gcs.name)
        if known is not None and known is not gcs:
            raise ValueError(
                f"A different GCS named '{gcs.name}' is already in the "
                "scenario; GCS names must be unique."
            )
        self.gcss[gcs.name] = gcs
        for vehicle in list(gcs.vehicles):
            registered = self.vehicles.get(vehicle.sysid)
            if registered is None:
                self.add_vehicle(vehicle)
            elif registered is not vehicle:
                raise ValueError(
                    f"A different vehicle with sysid {vehicle.sysid} is "
                    "already in the scenario."
                )

    def _register_gcs(self, gcs: SimGCS) -> None:
        """Record a GCS, rejecting a second distinct instance of the same name."""
        registered = self.gcss.get(gcs.name)
        if registered is None:
            self.gcss[gcs.name] = gcs
        elif registered is not gcs:
            raise ValueError(
                f"A different GCS instance named '{gcs.name}' is "
                "already registered; share one SimGCS across its vehicles."
            )

    def bind(
        self,
        gra_origin: GRAPose,
        *,
        port_offset: int,
        conductor: Conductor | None = None,
        noise_seed: int = 0,
        on_run_end: Callable[[bool | None], None] | None = None,
        run_overlays: Callable[[], list[AbstractContextManager[object]]] | None = None,
    ) -> None:
        """
        Attach this Oracle to a launched simulation.

        Opens the ZMQ sockets and creates the worker threads, so it must run
        after the Simulator has assigned every vehicle's port offset.
        `Simulator.launch()` calls this; you rarely need to.

        A seeded run passes its `conductor` (which `run` then drives) and the
        `noise_seed` the channel noise of each beacon is drawn from.

        `on_run_end` is called as `run` returns (with its result) or fails
        (with None): the Simulator passes what ends the run's processes, so a
        notebook calling `run` directly leaves none behind. `run_overlays`
        gives the live drawings (`Visualizer.overlays`) `run` keeps up while
        flying, closed before `on_run_end`, so they work there too.
        """
        if self._bound:
            raise RuntimeError(
                "This Oracle is already bound to a simulation; build a new one "
                "for a second run."
            )
        self.gra_origin = gra_origin.unpose()
        self.sysids = list(self.vehicles.keys())
        veh_port_offsets = {
            sysid: veh.port_offset_required for sysid, veh in self.vehicles.items()
        }
        self.n_entities = len(self.sysids) + len(self.gcss)

        # Sockets
        self._zmq_ctx = zmq.Context()
        self.rid_in_socks = create_zmq_sockets(
            self._zmq_ctx, VehPort.LOGIC_RID, zmq.SUB, veh_port_offsets
        )
        self.rid_out_socks = create_zmq_sockets(
            self._zmq_ctx, VehPort.ORC_RID, zmq.PUB, veh_port_offsets
        )
        self.done_sock = create_zmq_socket(
            self._zmq_ctx, zmq.ROUTER, SimPort.ORC_DONE, offset=port_offset
        )
        type(self)._active.add(self)

        # Threads
        self.rid_in_threads = {
            sysid: threading.Thread(target=self.update_rid, args=(sysid,))
            for sysid in self.sysids
        }
        self.rid_out_threads = {
            sysid: threading.Thread(target=self.retransmit_rid, args=(sysid,))
            for sysid in self.sysids
        }
        self.done_thread = threading.Thread(target=self.wait_done)

        # Events and locks
        self.stop_sys = {sysid: threading.Event() for sysid in self.sysids}
        self.stop_gcs = {gcs_name: threading.Event() for gcs_name in self.gcss}
        self.rid_locks = {sysid: threading.Lock() for sysid in self.sysids}
        if self.record_positions:
            self._channel_logs = {
                sysid: DataLogger(path=DATA_PATH / "oracle", sysid=sysid)
                for sysid in self.sysids
            }
        if conductor is not None:
            self._conductor = conductor
            self._noise_seed = noise_seed
            self._rid_receivers = {
                sysid: EpochReceiver(sock, f"RID from {sysid}")
                for sysid, sock in self.rid_in_socks.items()
            }
            self._rid_senders = {
                sysid: EpochSender(sock) for sysid, sock in self.rid_out_socks.items()
            }
        self._on_run_end = on_run_end
        self._run_overlays = run_overlays
        self._bound = True

    def wait_done(self):
        """Wait for DONE messages from all Vehicles, then ACK and exit."""
        seen_done: set[str] = set()

        while len(seen_done) < self.n_entities and not self._shutdown.is_set():
            try:
                frames = self.done_sock.recv_multipart()
                identity = frames[0]
                msg = frames[-1]

                if msg == b"DONE":
                    sender = identity.decode()
                    if sender in seen_done:
                        self.done_sock.send_multipart([identity, b"ACK"])  # type: ignore
                        continue
                    seen_done.add(sender)
                    self.done_sock.send_multipart([identity, b"ACK"])  # type: ignore
                    sender_id = sender.split("-")
                    if sender_id[0] == "log":
                        sysid = int(sender_id[1])
                        self.stop_sys[sysid].set()
                        if sysid in self._seen_in_grid:
                            self.grid.remove_sysid(sysid)
                            logging.info(f"Vehicle {sysid} process exited")
                    if sender_id[0] == "gcs":
                        name = sender_id[1]
                        self.stop_gcs[name].set()
                        logging.info(f"GCS {name} completed")
            except zmq.Again:
                continue
            except Exception as e:
                logging.error(f"Error receiving DONE: {e}")

    def run(self, timeout: float | None = None) -> bool:
        """
        Run the Oracle to manage Vehicle connections and communication.

        Blocks until every vehicle and every GCS has reported DONE. `timeout`
        caps that wait in **sim seconds** (the vehicles' telemetry clock, so it
        is unaffected by `speedup`): a scenario that never finishes on its own —
        a pursuit with no capture, drones told to hover indefinitely — would
        otherwise block forever. It covers the whole run, not each phase. The
        default `None` waits indefinitely. Falls back to wall time only if no
        telemetry clock ever starts.

        Returns True when everything completed, False when the timeout ended
        the wait. Either way the Oracle's own threads are wound down before
        returning, so nothing is left spinning. As in `Simulator.run`, the
        visualizer's live overlays (traces, localization) are drawn while it
        flies, and the simulation's *processes* are then ended (see `bind`):
        on completion those of the vehicles no GCS owns (the visualizer stays
        up), on a timeout or an error all of them (`Simulator.stop()`).
        """
        try:
            with ExitStack() as overlays:
                if self._run_overlays is not None:
                    for overlay in self._run_overlays():
                        overlays.enter_context(overlay)
                completed = self._run(timeout)
        except BaseException:
            if self._on_run_end is not None:
                self._on_run_end(None)
            raise
        if self._on_run_end is not None:
            self._on_run_end(completed)
        return completed

    def _run(self, timeout: float | None) -> bool:
        """Run the Oracle (see `run`), leaving the processes as they are."""
        if not self._bound:
            raise RuntimeError(
                "Oracle.run() called before the Oracle was bound to a "
                "simulation; call Simulator.launch() first."
            )
        logging.info(
            f"🏁 Starting Oracle with {len(self.sysids)} vehicles and "
            f"{len(self.gcss)} GCSs"
        )
        if not self.rid_enabled:
            logging.info("Remote ID relay disabled: vehicles send only")
        if self._conductor is not None:
            return self._run_seeded(self._conductor, timeout)

        for thread in self.rid_in_threads.values():
            thread.start()
        for thread in self.rid_out_threads.values():
            thread.start()
        self.done_thread.start()

        self._sim_deadline = None  # anchored fresh per run, shared by both waits below
        completed = self._wait_for(self.stop_sys.values(), timeout)
        if completed:
            logging.info("✅ All Vehicle threads completed")
            completed = self._wait_for(self.stop_gcs.values(), timeout)
            if completed:
                logging.info("✅ All GCS threads completed")
        if not completed:
            pending_veh = [s for s, e in self.stop_sys.items() if not e.is_set()]
            pending_gcs = [n for n, e in self.stop_gcs.items() if not e.is_set()]
            logging.warning(
                f"⏱️ Timed out after {timeout}s of sim time — still running: "
                f"vehicles {pending_veh or 'none'}, GCSs {pending_gcs or 'none'}"
            )
        self.stop()

        logging.info("🎉 Oracle shutdown complete!")
        return completed

    def _wait_for(
        self, events: Iterable[threading.Event], timeout: float | None
    ) -> bool:
        """
        Wait for every event, or until `timeout` **sim** seconds elapse.

        There is no single sim clock: each vehicle's SITL has its own
        `time_boot_ms`, offset by launch stagger and, under host overload,
        drifting apart. `_sim_now` (bumped in `update_rid`) is the running *max*
        of `RIDData.last_update` over all vehicles — the sim's leading edge. Max,
        not min/mean, because `timeout` is a *cap*: one bogged-down straggler
        must not stretch the wall-clock run without bound. The deadline is
        anchored on the first non-zero reading and cached on `_sim_deadline`, so
        it measures *elapsed* sim time and both `run` waits share one budget. If
        the telemetry clock never starts (a broken launch), fall back to a
        wall-clock cap. True if all events were set.
        """
        pending = list(events)
        wall_deadline = None if timeout is None else time.monotonic() + timeout
        while any(not event.is_set() for event in pending):
            if timeout is not None:
                sim_now = self._sim_now
                if sim_now > 0.0:
                    if self._sim_deadline is None:
                        self._sim_deadline = sim_now + timeout
                    if sim_now >= self._sim_deadline:
                        return False
                elif wall_deadline is not None and time.monotonic() >= wall_deadline:
                    return False
            time.sleep(0.1)
        return True

    # -- seeded runs: the Oracle runs the clock and is stepped by it ---------

    def _run_seeded(self, conductor: Conductor, timeout: float | None) -> bool:
        """
        Run the conductor and relay Remote ID on its clock (seeded runs).

        The Oracle's threads are replaced by one participant (`drain`/`act`).
        Completion is read from the clock itself: a vehicle is done once its
        Logic has left the clock, a GCS once it has. `timeout` is counted as
        in a free run (see `_wait_for`): sim seconds from the first Remote ID
        reading, or from the start of the clock if no reading ever comes.
        """
        self._timeout_s = timeout
        self._sim_deadline = None
        join_s = conductor.settings.join_timeout_s
        for sender in self._rid_senders.values():
            sender.start_sync()
        deadline = time.monotonic() + join_s
        for sysid in sorted(self._rid_receivers):
            heard = self._rid_receivers[sysid].wait_sync(
                lambda: self._shutdown.is_set() or time.monotonic() > deadline
            )
            if not heard and not self._shutdown.is_set():
                raise ClockStalled(f"Logic {sysid} never came up ({join_s} s)")

        errors: list[BaseException] = []

        def conduct() -> None:
            try:
                conductor.run()
            except BaseException as exc:  # re-raised in the caller
                errors.append(exc)

        clock_thread = threading.Thread(target=conduct, name="conductor")
        clock_thread.start()
        client = ClockClient(
            conductor.address, ORACLE_PID, stopping=self._shutdown.is_set
        )
        self._clock_client = client
        try:
            run_stepped(client, [self], finished=self._seeded_finished)
        finally:
            # Done, timed out or failed: whoever is still on the clock is told
            # to stop (the processes themselves are ended by the Simulator).
            conductor.stop()
            clock_thread.join()
            client.close()
        if errors:
            raise errors[0]

        completed = not self._timed_out and self._seeded_finished()
        if completed:
            logging.info("✅ All Vehicle and GCS processes completed")
        else:
            pending_veh = [s for s, e in self.stop_sys.items() if not e.is_set()]
            pending_gcs = [n for n, e in self.stop_gcs.items() if not e.is_set()]
            logging.warning(
                f"⏱️ Timed out after {timeout}s of sim time — still running: "
                f"vehicles {pending_veh or 'none'}, GCSs {pending_gcs or 'none'}"
            )
        self.stop()
        logging.info("🎉 Oracle shutdown complete!")
        return completed

    def _seeded_finished(self) -> bool:
        if self._timed_out:
            return True
        events = (*self.stop_sys.values(), *self.stop_gcs.values())
        return all(event.is_set() for event in events)

    def drain(self) -> None:
        """
        Seeded runs: read every beacon sent in the last step; note who left.

        Who has left the clock is read here, not in `act`: everyone who left
        during an earlier phase is recorded before this DRAIN is granted, so
        the answer is the same in every run. A vehicle's last beacons are
        still drained in the step its departure is noticed.
        """
        if self._last_act_us is None:
            for sender in self._rid_senders.values():
                sender.stop_sync()
        live = [sysid for sysid in self.sysids if sysid not in self._done_sysids]
        for sysid in sorted(live):
            received = self._rid_receivers[sysid].drain(self._last_act_us)
            self._frames.setdefault(sysid, []).extend(received)
        client = self._clock_client
        if client is None:
            return
        departed = client.departed
        for sysid in sorted(live):
            if vehicle_pid(sysid, VehRole.LOGIC) in departed:
                self._done_sysids.add(sysid)
                self._newly_done.append(sysid)
        for name, pid in gcs_pids(self.gcss).items():
            event = self.stop_gcs[name]
            if not event.is_set() and pid in departed:
                event.set()
                logging.info(f"GCS {name} completed")

    def act(self, now_s: float) -> None:
        """
        Seeded runs: store the beacons, relay them, end the step's links.

        Beacons are stored in (sysid, arrival) order, then each vehicle's
        newest is relayed in sysid order, as the free-running threads relay
        the newest beacon each pass.
        """
        for sysid in sorted(self._frames):
            for frame in self._frames.pop(sysid):
                try:
                    self._apply_frame(sysid, frame)
                except Exception as e:
                    logging.error(f"RID error {sysid}: {e}")
        if self.rid_enabled:
            for sysid in sorted(self._seen_in_grid - self._done_sysids):
                rid = self.grid.pop_rid(sysid)
                if rid is None:
                    continue
                try:
                    self._relay_in_range(sysid, rid)
                except Exception as e:
                    logging.error(f"Retransmit error for {sysid}: {e}")
        for sysid in self._newly_done:
            self.stop_sys[sysid].set()
            if sysid in self._seen_in_grid:
                self.grid.remove_sysid(sysid)
            logging.info(f"Vehicle {sysid} process exited")
        self._newly_done.clear()

        client = self._clock_client
        now_us = client.now_us if client is not None else round(now_s * 1e6)
        for sysid, sender in sorted(self._rid_senders.items()):
            if sysid not in self._done_sysids:
                sender.mark(now_us)
        self._last_act_us = now_us
        self._timed_out = self._timed_out or self._seeded_timeout(now_s)

    def _seeded_timeout(self, now_s: float) -> bool:
        """`_wait_for`'s deadline rule, with the clock in place of the wall."""
        timeout = self._timeout_s
        if timeout is None:
            return False
        if self._sim_now > 0.0:
            if self._sim_deadline is None:
                self._sim_deadline = self._sim_now + timeout
            return self._sim_now >= self._sim_deadline
        return now_s >= timeout  # no Remote ID reading yet

    def stop(self) -> None:
        """
        Wind down the Oracle's worker threads, finished or not.

        Releases every waiter — `wait_done` included, which otherwise sits on
        the DONE socket until each entity reports in — so a timed-out or
        interrupted run leaves no live thread behind in a notebook kernel.
        Idempotent, and safe on an Oracle that was never run. The sockets stay
        open so recorded state is still readable; `close()` frees those.
        """
        if not self._bound:
            return
        self._shutdown.set()
        for event in (*self.stop_sys.values(), *self.stop_gcs.values()):
            event.set()
        for thread in (
            *self.rid_in_threads.values(),
            *self.rid_out_threads.values(),
            self.done_thread,
        ):
            if thread.is_alive():
                thread.join(timeout=THREAD_JOIN_TIMEOUT)
        for channel_log in self._channel_logs.values():
            channel_log.flush()  # readable right after `run` returns

    def close(self) -> None:
        """Close all ZMQ sockets and terminate the context."""
        if not self._bound:
            return
        # Threads first: destroying the context under a thread still in `recv`
        # is what leaves a kernel with wedged workers.
        self.stop()
        for sender in self._rid_senders.values():
            sender.stop_sync()
        self._zmq_ctx.destroy(linger=0)
        if self._conductor is not None:
            self._conductor.close()
        for channel_log in self._channel_logs.values():
            channel_log.close()
        type(self)._active.discard(self)

    @classmethod
    def close_active_instances(cls) -> None:
        """Close bound Oracles for the global `clean()` helper."""
        for oracle in tuple(cls._active):
            oracle.close()

    def update_rid(self, sysid: int):
        """Receive Remote ID messages from one Vehicle and update the store."""
        while not self.stop_sys[sysid].is_set():
            try:
                frame: RIDFrame = self.rid_in_socks[sysid].recv_pyobj()
                self._apply_frame(sysid, frame)
            except zmq.Again:
                pass
            except Exception as e:
                logging.error(f"RID error {sysid}: {e}")
            time.sleep(RX_LOOP_SLEEP)

    def _apply_frame(self, sysid: int, frame: RIDFrame) -> None:
        """Store one beacon from `sysid`: true state, track, channel log, grid."""
        rid = frame.beacon
        self._true_pos[sysid] = frame.true_enu_pos
        self._true_vel[sysid] = frame.true_enu_vel
        if rid.last_update > self._sim_now:
            self._sim_now = rid.last_update  # running max; see `_wait_for`
        # lat/lon 0,0 is "no EKF fix yet", not a position — it would
        # plot ~3000 km out and blow up the axis scale.
        has_fix = not (rid.gra_pos.lat == 0.0 and rid.gra_pos.lon == 0.0)
        if self.record_positions and has_fix:
            self.paths.setdefault(sysid, []).append(rid.enu_pos)
        channel_log = self._channel_logs.get(sysid)
        if channel_log is not None:
            channel_log.write(
                {
                    "type": "rid_tx",
                    "rid": make_json_safe(rid.to_dict()),
                    "true_enu_pos": frame.true_enu_pos._asdict(),
                    "true_enu_vel": frame.true_enu_vel._asdict(),
                }
            )
        if sysid in self._seen_in_grid:
            self.grid.update(sysid, rid)
        else:
            self.grid.add_rid(sysid, rid)
            self._seen_in_grid.add(sysid)

    def _received_copy(
        self, rid: RIDData, tx_sysid: int, rx_sysid: int
    ) -> RIDReception | None:
        """
        Return the beacon and channel measurements received by `rx_sysid`.

        Without a radio model, measurements are absent. With one, RSSI and Doppler
        come from the *true* positions and velocities of both ends; a spoofed
        beacon position does not alter the simulated physics. Return `None` until
        both vehicles' true states are known.
        """
        if self.radio is None:
            return RIDReception(beacon=rid)
        tx_pos, tx_vel = self._true_pos.get(tx_sysid), self._true_vel.get(tx_sysid)
        rx_pos, rx_vel = self._true_pos.get(rx_sysid), self._true_vel.get(rx_sysid)
        if tx_pos is None or tx_vel is None or rx_pos is None or rx_vel is None:
            return None
        rng = self._rng
        if self._conductor is not None:
            # Seeded: one generator per copy, so the noise a copy gets never
            # depends on the order the Oracle handles beacons in.
            beacon_us = round(rid.last_update * 1e6)
            rng = np.random.default_rng(
                [self._noise_seed, tx_sysid, rx_sysid, beacon_us]
            )
        return RIDReception(
            beacon=rid,
            rssi_dbm=self.radio.rssi_dbm(ENU.distance(tx_pos, rx_pos), rng),
            doppler_hz=self.radio.doppler_hz(tx_pos, tx_vel, rx_pos, rx_vel, rng),
        )

    def retransmit_rid(self, sysid: int):
        """Retransmit Remote IDs to neighbor Vehicles (one-shot per update)."""
        if not self.rid_enabled:
            logging.debug(f"Remote ID relay disabled: vehicle {sysid} sends only")
            return
        while not self.stop_sys[sysid].is_set():
            if sysid not in self._seen_in_grid:
                time.sleep(TX_LOOP_SLEEP)
                continue
            try:
                rid = self.grid.pop_rid(sysid)
                if rid is None:
                    time.sleep(TX_LOOP_SLEEP)
                    continue
                if self.network_sim:
                    pos = rid.enu_pos
                    spd = rid.speed
                    cog = rid.cog
                    ele = rid.ele
                    operands = [
                        (
                            f"{sysid},{round(pos.x, 3)},{round(pos.y, 3)},"
                            f"{round(pos.z, 3)},{round(spd, 3)},"
                            f"{round(cog, 3)},{round(ele, 3)}"
                        )
                    ]
                    o_sysids: list[int] = []
                    for o_sysid in self.grid.iter_neighbors_within(
                        sysid, rid.enu_pos, radius=self.transmission_range
                    ):
                        o_rid = self.grid.rid(o_sysid)
                        logging.debug(
                            f"{sysid}: {rid.enu_pos} -> {o_sysid}: {o_rid.enu_pos}"
                        )
                        o_sysids.append(o_sysid)
                        o_pos = o_rid.enu_pos
                        o_spd = o_rid.speed
                        o_cog = o_rid.cog
                        o_ele = o_rid.ele
                        operands.append(
                            f"{o_sysid},{round(o_pos.x, 3)},{round(o_pos.y, 3)},"
                            f"{round(o_pos.z, 3)},{round(o_spd, 3)},"
                            f"{round(o_cog, 3)},{round(o_ele, 3)}"
                        )

                    if len(operands) <= 1:
                        continue

                    result = subprocess.run(
                        [
                            "./rid-one-off.sh",
                            "-n",
                            f"{sysid}",
                            # TODO: fill in these RID fields later if needed
                            "-t",
                            "0",
                            "-x",
                            "0",
                            "-y",
                            "0",
                            "-z",
                            "0",
                            "-v",
                            "0",
                            "-g",
                            "0",
                            "-h",
                            "0",
                            "-q",
                            "--",
                            *operands,
                        ],
                        cwd="/usr/uli-net-sim",
                        capture_output=True,
                        text=True,
                    )
                    logging.debug(
                        f"rid-one-off:\noperands:\n{operands}\n\nstdout:\n{result.stdout}\n\nstderr:\n{result.stderr}"
                    )
                    res = {}
                    if result.stdout != "":
                        res = json.loads(result.stdout)
                    for o_sysid in o_sysids:
                        if (
                            ("Serial Number" in res)
                            and (str(o_sysid) in res["Serial Number"])
                            and (
                                str(sysid)
                                in res["Serial Number"][str(o_sysid)]["values"]
                            )
                        ):
                            with self.rid_locks[o_sysid]:
                                rid_out_sock = self.rid_out_socks[o_sysid]
                                network_reception = RIDReception(beacon=rid)
                                rid_out_sock.send_pyobj(network_reception)  # type: ignore
                else:
                    self._relay_in_range(sysid, rid)
            except Exception as e:
                logging.error(f"Retransmit error for {sysid} of type {type(e)}: {e}")
            time.sleep(TX_LOOP_SLEEP)

    def _relay_in_range(self, sysid: int, rid: RIDData) -> None:
        """Deliver `sysid`'s beacon to every vehicle within range of it."""
        channel_log = self._channel_logs.get(sysid)
        neighbors = self.grid.iter_neighbors_within(
            sysid, rid.enu_pos, radius=self.transmission_range
        )
        if self._conductor is not None:
            neighbors = sorted(neighbors)  # seeded: a fixed delivery order
        for o_sysid in neighbors:
            reception = self._received_copy(rid, sysid, o_sysid)
            if reception is None:
                continue
            if self.radio is not None and channel_log is not None:
                channel_log.write(
                    {
                        "type": "rid_rx",
                        "rx_sysid": o_sysid,
                        "t": reception.beacon.last_update,
                        "rssi_dbm": reception.rssi_dbm,
                        "doppler_hz": reception.doppler_hz,
                    }
                )
            sender = self._rid_senders.get(o_sysid)
            if sender is not None:
                sender.send(reception)
                continue
            with self.rid_locks[o_sysid]:
                self.rid_out_socks[o_sysid].send_pyobj(reception)  # type: ignore

    def true_position(self, sysid: int) -> ENU | None:
        """
        Return vehicle `sysid`'s latest **true** position (ENU), if any yet.

        Ground truth for visualization and scoring only (e.g. the live
        `LocalizationOverlay`); never hand it to a GCS or a vehicle. `None`
        until the Oracle has received the vehicle's first Remote ID frame.
        """
        return self._true_pos.get(sysid)

    def load_true_paths(self) -> dict[int, ENUs]:
        """
        Reconstruct every vehicle's **real** trajectory from the ground-truth logs.

        The Oracle's live `self.paths` are the *transmitted* Remote ID positions,
        so an attacker appears at its spoofed location. The real flight is
        recorded independently as `GLOBAL_POSITION_INT` in each vehicle's MAVLink
        log; this reads those back into `self.true_paths` (keyed by sysid) and
        returns it. A vehicle whose log is missing or empty is skipped with a
        warning. Requires `bind` to have run (it needs `self.gra_origin`).
        """
        msgs_dir = DATA_PATH / "msgs"
        for sysid in sorted(self.vehicles):
            track = read_true_track(msgs_dir, sysid, self.gra_origin)
            if track:
                self.true_paths[sysid] = track
            else:
                logging.warning(
                    f"No ground-truth track for vehicle {sysid} "
                    f"(no log at {msgs_dir / f'veh_{sysid}.jsonl'}, or no fix)"
                )
        return self.true_paths

    def plot_trajectories(
        self,
        *,
        oracle: bool = True,
        truth: bool | Iterable[int] = False,
        waypoints: bool | Iterable[int] = False,
        gcss: Iterable[str] | Literal["all"] = (),
        sysids: Iterable[int] | None = None,
        legend: bool = True,
        xlim: tuple[float, float] | None = None,
        ylim: tuple[float, float] | None = None,
        zlim: tuple[float, float] | None = None,
        elev: float = 30.0,
        azim: float = -60.0,
        roll: float = 0.0,
        save: str | Path | None = None,
        show: bool = True,
    ) -> Figure | None:
        """
        Plot recorded trajectories in the local ENU frame.

        Two different views are available, and they are worth comparing:

        * `oracle` — this Oracle's own Remote ID track of **every** vehicle,
          including any that no GCS monitors. Requires `record_positions`. This
          is the *transmitted* view, so an attacker shows up at the position it
          spoofs, drawn as dots.
        * `truth` — the **real** trajectory reconstructed from the ground-truth
          logs (`load_true_paths`), drawn as a line so it reads apart from the
          transmitted dots. `False` (default) omits it; `True` overlays every
          vehicle; an iterable of sysids overlays only those (e.g. `[255]` for
          just the attacker). Overlaying makes an RID spoof obvious — the real
          line diverges from the spoofed dot — while an honest vehicle's line
          sits on its own dots. When the overlay is on, the two are tagged
          `(RID)` and `(real)` in the legend.
        * `waypoints` — each vehicle's planned mission waypoints (`SimVehicle.
          waypoints`), drawn as a dashed line with star markers so the flown
          track can be compared against the plan. `False` (default) omits it;
          `True` overlays every vehicle; an iterable of sysids overlays only
          those.
        * `gcss` — what the named GCSs recorded from their telemetry streams, so
          only their own vehicles, and only where `SimGCS.record_positions` was
          on. This is the ground-side view: a MITM that drops telemetry shows up
          as a gap here while the Oracle track stays complete. Stations are
          chosen by name: `"all"` for every one, a list of names (or a single
          name) for some, or the default empty for none. Each gets its own
          marker, so two stations watching one vehicle stay apart.

        `sysids` restricts the plot to those vehicles. Set `legend=False` to drop
        the key, which crowds the figure once there are many vehicles. Each of
        `xlim`, `ylim` and `zlim` takes a `(low, high)` pair in metres that
        replaces the automatic range on that axis, so separate runs can be
        compared on identical axes; the others still scale to fit.

        `elev`, `azim` and `roll` rotate the camera, in degrees: `elev` above the
        east/north plane, `azim` around the up axis (counter-clockwise, so `-90`
        looks along north and `0` along east), and `roll` about the line of
        sight. They default to matplotlib's own view (30, -60, 0). `elev=90,
        azim=-90` gives a plain top-down ground track.

        Returns the figure, or `None` when there is nothing recorded to draw.
        """
        wanted = set(sysids) if sysids is not None else None
        series: list[tuple[str, ENUs, str, str]] = []

        if truth is True:
            truth_wanted: set[int] | None = None  # every vehicle
        elif truth is False:
            truth_wanted = set()  # no overlay
        else:
            truth_wanted = set(truth)
        overlay = truth is True or bool(truth_wanted)
        rid_suffix = " (RID)" if overlay else ""

        if oracle:
            for sysid, track in sorted(self.paths.items()):
                if (wanted is None or sysid in wanted) and track:
                    series.append(
                        (
                            f"Vehicle {sysid}{rid_suffix}",
                            track,
                            self._color(sysid),
                            "o",
                        )
                    )

        truth_series: list[tuple[str, ENUs, str]] = []
        if overlay:
            if not self.true_paths:
                self.load_true_paths()
            for sysid, track in sorted(self.true_paths.items()):
                in_view = wanted is None or sysid in wanted
                in_truth = truth_wanted is None or sysid in truth_wanted
                if in_view and in_truth and track:
                    truth_series.append(
                        (f"Vehicle {sysid} (real)", track, self._color(sysid))
                    )

        waypoints_wanted: set[int] | None
        if waypoints is True:
            waypoints_wanted = None  # every vehicle
        elif waypoints is False:
            waypoints_wanted = set()  # no overlay
        else:
            waypoints_wanted = set(waypoints)
        waypoint_series: list[tuple[str, ENUs, str]] = []
        if waypoints_wanted is None or waypoints_wanted:
            for sysid, veh in sorted(self.vehicles.items()):
                in_view = wanted is None or sysid in wanted
                in_waypoints = waypoints_wanted is None or sysid in waypoints_wanted
                if in_view and in_waypoints and veh.waypoints:
                    waypoint_series.append(
                        (
                            f"Vehicle {sysid} (waypoints)",
                            veh.waypoints,
                            self._color(sysid),
                        )
                    )

        # Marker fixed by scenario position, so a GCS keeps its symbol across plots.
        marker_of = {
            name: GCS_MARKERS[i % len(GCS_MARKERS)]
            for i, name in enumerate(sorted(self.gcss))
        }
        if gcss == "all":
            names = sorted(self.gcss)
        else:
            names = [gcss] if isinstance(gcss, str) else list(gcss)
        for name in names:
            if name not in self.gcss:
                logging.warning(f"No GCS named '{name}' in this scenario")
                continue
            file = DATA_PATH / f"trajectories_{name}.pkl"
            if not file.exists():
                logging.warning(
                    f"GCS {name} recorded no trajectories "
                    f"(record_positions off, or it never ran)"
                )
                continue
            with file.open("rb") as f:
                recorded: dict[int, GRAs] = pickle.load(f)
            for sysid, gra_track in sorted(recorded.items()):
                if (wanted is None or sysid in wanted) and gra_track:
                    shown = _legend_safe(name)  # names often start "GCS_" already
                    prefix = "" if shown.upper().startswith("GCS") else "GCS "
                    series.append(
                        (
                            f"Vehicle {sysid} · {prefix}{shown}",
                            self.gra_origin.to_rel_all(gra_track),
                            self._color(sysid),
                            marker_of[name],
                        )
                    )

        if not series and not truth_series and not waypoint_series:
            logging.warning("Nothing to plot: no trajectories were recorded")
            return None

        fig = plt.figure(figsize=(8, 8))  # type: ignore
        ax = fig.add_subplot(projection="3d", proj_type="ortho")  # type: ignore
        ax.view_init(elev=elev, azim=azim, roll=roll)  # type: ignore
        ax.set_title("ENU Trajectories")  # type: ignore
        ax.set_xlabel("East (m)")  # type: ignore
        ax.set_ylabel("North (m)")  # type: ignore
        ax.set_zlabel("Up (m)")  # type: ignore
        for label, track, color, marker in series:
            ax.scatter(  # type: ignore
                [p.x for p in track],
                [p.y for p in track],
                [p.z for p in track],  # type: ignore
                c=[color],
                s=12,
                alpha=0.8,
                marker=marker,
                label=label,
                depthshade=True,
            )
        for (
            label,
            track,
            color,
        ) in truth_series:  # lines, to read apart from the RID dots
            ax.plot(  # type: ignore
                [p.x for p in track],
                [p.y for p in track],
                [p.z for p in track],
                color=color,
                linewidth=1.5,
                alpha=0.9,
                label=label,
            )
        for label, track, color in waypoint_series:
            dark = self._darken(color)
            ax.plot(  # type: ignore
                [p.x for p in track],
                [p.y for p in track],
                [p.z for p in track],
                color=dark,
                linewidth=1.0,
                linestyle=":",
                marker="D",
                markersize=9,
                markerfacecolor="none",
                markeredgewidth=1.6,
                alpha=0.9,
                label=label,
            )
        # `_set_axes` only reads track points; the marker slot is filler.
        axis_series = (
            series
            + [(lbl, trk, col, "o") for lbl, trk, col in truth_series]
            + [(lbl, trk, col, "o") for lbl, trk, col in waypoint_series]
        )
        self._set_axes(ax, axis_series, xlim=xlim, ylim=ylim, zlim=zlim)
        if legend:
            ax.legend(loc="best", fontsize=8)  # type: ignore
        plt.tight_layout()
        if save is not None:
            fig.savefig(save, dpi=150)  # type: ignore
            logging.info(f"Trajectory plot saved to '{save}'")
        if show:
            plt.show()  # type: ignore
        return fig

    @staticmethod
    def _set_axes(
        ax: Axes3D,
        series: list[tuple[str, ENUs, str, str]],
        *,
        xlim: tuple[float, float] | None = None,
        ylim: tuple[float, float] | None = None,
        zlim: tuple[float, float] | None = None,
    ) -> None:
        """
        Scale the axes so the track stays readable whatever its shape.

        * **East/North share one scale**, so the ground track is undistorted —
          a square circuit looks square. Both get the larger of the two extents,
          floored at `MIN_PLOT_SPAN` so a straight-line flight (which barely
          moves on one axis) does not collapse the view into a flat sheet.
        * **Up gets its own scale.** Altitudes are far smaller than ground
          distances, and tying them together buries the climb in empty space.
          It starts at the ground plane, never below, unless the track really
          goes there.

        An explicit `xlim`/`ylim`/`zlim` overrides the computed range on that
        axis and is used exactly as given, margins included.
        """
        xs = [p.x for _, track, _, _ in series for p in track]
        ys = [p.y for _, track, _, _ in series for p in track]
        zs = [p.z for _, track, _, _ in series for p in track]

        ground = max(max(xs) - min(xs), max(ys) - min(ys), MIN_PLOT_SPAN)
        half = ground / 2 * 1.05  # 5% margin
        for set_lim, vals, lim in (  # type: ignore
            (ax.set_xlim, xs, xlim),  # type: ignore
            (ax.set_ylim, ys, ylim),  # type: ignore
        ):
            if lim is not None:
                set_lim(*lim)  # type: ignore
                continue
            mid = (max(vals) + min(vals)) / 2
            set_lim(mid - half, mid + half)  # type: ignore

        if zlim is not None:
            ax.set_zlim(*zlim)  # type: ignore
        else:
            low = min(0.0, min(zs))
            high = max(max(zs), low + MIN_UP_SPAN)
            ax.set_zlim(low, high + (high - low) * 0.05)  # type: ignore
        ax.set_box_aspect((1, 1, 0.6))  # type: ignore

    def _color(self, sysid: int) -> str:
        """Plot colour for a vehicle, taken from its own `SimVehicle.color`."""
        veh = self.vehicles.get(sysid)
        return str(veh.color.value) if veh is not None else str(Color.BLACK.value)

    @staticmethod
    def _darken(color: str, amount: float = 0.75) -> tuple[float, float, float]:
        """
        Darken a colour towards black, keeping its hue.

        Used for the waypoint overlay so it reads apart from the same-hued
        flown-track dots (e.g. yellow, which is too pale to darken by mixing
        with a fixed grey). `amount` in (0, 1]: 1 keeps the colour unchanged.
        """
        r, g, b = to_rgb(color)
        return (r * amount, g * amount, b * amount)
