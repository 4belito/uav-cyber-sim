"""
Man-in-the-middle proxy interposed on a vehicle's GCS<->Logic MAVLink links.

```text
telemetry (downlink primary):  Logic --MITM_TELEM--> [MITM] --GCS_TELEM_WINDOW--> GCS
commands  (uplink primary):    GCS   --MITM_CMD-->   [MITM] --LOGIC_CMD--> Logic
```

Each link is proxied **bidirectionally** so request/ack handshakes (e.g. the
``LOGIC_DONE`` -> ``COMMAND_ACK`` exchange that rides the telemetry channel)
survive the interposition. By default every message is forwarded byte-for-byte;
a :class:`~simulator.runtime.mitm.strategies.MITMStrategy` may inspect, modify,
or drop messages on the two primary directions.

The MITM listens on per-vehicle ``MITM_TELEM`` / ``MITM_CMD`` ports while the GCS
and Logic keep their original receivers (``GCS_TELEM_WINDOW`` / ``LOGIC_CMD``).
Only the two
*senders* (Logic telemetry, GCS commands) are retargeted at the MITM, so the
endpoints are otherwise unaware of the interposition.

When several GCSs monitor the same vehicle, each has its own telemetry port and
the downlink is fanned out to all of them; the uplink needs no fan-out since
they all send commands to the one ``MITM_CMD`` listener.

In a seeded run (``--clock``) the proxy is stepped by the conductor instead of
running one thread per link: each step it reads every link, then forwards what
it read. Like any process on the clock, it adds one clock step to each hop.
"""

from __future__ import annotations

import argparse
import json
import logging
import threading
from collections.abc import Callable, Sequence
from typing import TYPE_CHECKING, TypeAlias, cast

from pymavlink.dialects.v20 import ardupilotmega as mavlink

from simulator.clock import ClockClient, now, run_stepped
from simulator.config import GCS_TELEM_WINDOW, LOGS_PATH, VehPort
from simulator.helpers.connections import MAVConnection, create_udp_conn
from simulator.helpers.coordinates import GRA
from simulator.helpers.logging.setup_log import setup_logging
from simulator.helpers.math import connection_id
from simulator.helpers.shutdown import ManagedProcess, run_process
from simulator.runtime.mitm.strategies import MITMContext, MITMSpec, MITMStrategy

if TYPE_CHECKING:
    from simulator.clock.participants import ClockConfig

MAVMsg: TypeAlias = mavlink.MAVLink_message
Hook: TypeAlias = Callable[[MAVMsg], MAVMsg | None]


def _describe(msg: MAVMsg) -> str:
    """Key field values for a message, so the debug log shows data, not just a type."""
    if msg.get_type() == "GLOBAL_POSITION_INT":
        pos = cast("mavlink.MAVLink_global_position_int_message", msg)
        lat, lon, alt = pos.lat / 1e7, pos.lon / 1e7, pos.alt / 1000
        return f" (lat={lat:.7f}, lon={lon:.7f}, alt={alt:.2f}m)"
    return ""


class _Link:
    """
    One direction of the proxy: MAVLink from ``src`` to every ``dsts``.

    An optional ``hook`` may transform or drop each message. Messages are
    forwarded as raw bytes when possible (transparent passthrough); a hook that
    synthesises a new message has it re-packed with this link's own encoder so
    the destination connection's parser is never touched from two threads.

    More than one destination is only used on the downlink, where the same
    telemetry stream feeds every GCS monitoring the vehicle.

    Free-running, a `_Relay` thread feeds it; seeded, `_ClockedMITM` does.
    """

    def __init__(
        self,
        name: str,
        src: MAVConnection,
        dsts: Sequence[MAVConnection],
        src_sysid: int,
        hook: Hook | None = None,
    ) -> None:
        self.name = name
        self.src = src
        self._dsts = list(dsts)
        self._hook = hook
        self._encoder = mavlink.MAVLink(None, srcSystem=src_sysid, srcComponent=200)

    def forward(self, msg: MAVMsg | None) -> None:
        """Pass one received message through the hook to every destination."""
        try:
            if msg is None or msg.get_type() == "BAD_DATA":
                return
            hook = self._hook
            if hook is not None:
                hooked = hook(msg)
                if hooked is None:
                    logging.info("MITM %s: dropped %s", self.name, msg.get_type())
                    return
                msg = hooked
            buf = msg.get_msgbuf()
            if not buf:
                buf = msg.pack(self._encoder)
            logging.debug(
                "MITM %s: forwarding %s%s",
                self.name,
                msg.get_type(),
                _describe(msg),
            )
            for dst in self._dsts:
                dst.write(bytes(buf))
        except Exception as exc:
            logging.error("MITM relay %s error: %s", self.name, exc)


class _Relay(threading.Thread):
    """Free-running: forward one `_Link` as fast as messages arrive."""

    def __init__(self, link: _Link) -> None:
        super().__init__(daemon=True)
        self._link = link
        self._stop_event = threading.Event()

    def run(self) -> None:
        while not self._stop_event.is_set():
            try:
                msg = self._link.src.recv_match(blocking=True, timeout=0.2)
            except Exception as exc:
                logging.error("MITM relay %s error: %s", self._link.name, exc)
                continue
            self._link.forward(msg)

    def stop(self) -> None:
        """Signal the relay loop to exit."""
        self._stop_event.set()


class _ClockedMITM:
    """
    The proxy as a `Stepped` component (seeded runs).

    DRAIN reads every link (and the strategy's own feeds); ACT forwards it all,
    link by link in a fixed order (downlink, uplink, then the backflows), then
    lets the strategy act on sim time.
    """

    def __init__(
        self, links: Sequence[_Link], strategy: MITMStrategy, clock: ClockClient
    ) -> None:
        self._links = list(links)
        self._strategy = strategy
        self._clock = clock
        self._inbox: list[list[MAVMsg]] = [[] for _ in self._links]
        self._last_act_us: int | None = None

    def drain(self) -> None:
        """Read every pending message of every link; send nothing."""
        for link, inbox in zip(self._links, self._inbox, strict=True):
            while (msg := link.src.recv_match(blocking=False)) is not None:
                inbox.append(msg)
        self._strategy.drain(self._last_act_us)

    def act(self, now_s: float) -> None:
        """Forward what was drained, then run the strategy's step."""
        for link, inbox in zip(self._links, self._inbox, strict=True):
            for msg in inbox:
                link.forward(msg)
            inbox.clear()
        self._strategy.on_step(now_s)
        self._last_act_us = self._clock.now_us


class MITMProxy(ManagedProcess):
    """Bidirectional MAVLink proxy for one vehicle's GCS<->Logic links."""

    def __init__(
        self,
        sysid: int,
        port_offset: int,
        strategy: MITMStrategy,
        gcs_telem_ports: Sequence[int] = (),
        gra_origin: GRA = GRA(0.0, 0.0, 0.0),
        gcs_names: Sequence[str] = (),
        clock: ClockConfig | None = None,
    ) -> None:
        super().__init__()
        self.sysid = sysid
        self.strategy = strategy
        self.clock_config = clock
        veh_sysid = connection_id(sysid)
        telem_ports = list(gcs_telem_ports) or [GCS_TELEM_WINDOW + port_offset]

        # Telemetry link (Logic <-> GCS, primary downlink)
        # Logic-facing: receives telemetry from Logic, sends acks back to Logic.
        self.logic_telem = create_udp_conn(
            base_port=VehPort.MITM_TELEM,
            offset=port_offset,
            mode="receiver",
            src_sysid=veh_sysid,
            src_compid=200,
            wait_hb=False,
        )
        # GCS-facing: sends telemetry to each GCS, receives acks back from them.
        self.gcs_telems = [
            create_udp_conn(
                base_port=port,
                offset=0,
                mode="sender",
                src_sysid=veh_sysid,
                src_compid=200,
            )
            for port in telem_ports
        ]

        # Command link (GCS <-> Logic, primary uplink)
        # GCS-facing: receives commands from GCS, sends replies back to GCS.
        self.gcs_cmd = create_udp_conn(
            base_port=VehPort.MITM_CMD,
            offset=port_offset,
            mode="receiver",
            src_sysid=255,
            src_compid=200,
            wait_hb=False,
        )
        # Logic-facing: sends commands to Logic, receives replies from Logic.
        self.logic_cmd = create_udp_conn(
            base_port=VehPort.LOGIC_CMD,
            offset=port_offset,
            mode="sender",
            src_sysid=255,
            src_compid=200,
        )

        # `to_gcs` is index-aligned with `veh.all_gcss` (0 = owner).
        strategy.bind(
            MITMContext(
                sysid=sysid,
                to_logic=self.logic_cmd,
                to_gcs=self.gcs_telems,
                gra_origin=gra_origin,
                gcs_names=gcs_names,
                port_offset=port_offset,
                seeded=clock is not None,
            )
        )

        self.links: list[_Link] = [
            # Primary directions: strategy hooks.
            _Link(
                "downlink",
                self.logic_telem,
                self.gcs_telems,
                src_sysid=veh_sysid,
                hook=strategy.on_downlink,
            ),
            _Link(
                "uplink",
                self.gcs_cmd,
                [self.logic_cmd],
                src_sysid=255,
                hook=strategy.on_uplink,
            ),
            # Backflow: transparent acks/replies, one per GCS telemetry link.
            *(
                _Link(
                    f"telem-ack-{i}",
                    gcs_telem,
                    [self.logic_telem],
                    src_sysid=veh_sysid,
                )
                for i, gcs_telem in enumerate(self.gcs_telems)
            ),
            _Link("cmd-reply", self.logic_cmd, [self.gcs_cmd], src_sysid=255),
        ]
        # Free-running only: one thread per link (seeded: none, see `_run_seeded`).
        self.relays: list[_Relay] = []

    def run(self) -> None:
        """Start all relays and block until asked to stop."""
        if self.clock_config is not None:
            self._run_seeded(self.clock_config)
            return
        self.relays = [_Relay(link) for link in self.links]
        for relay in self.relays:
            relay.start()
        logging.info(
            "MITM proxy active for vehicle %s (strategy=%s)",
            self.sysid,
            type(self.strategy).__name__,
        )
        self.wait_stop()  # until SIGTERM/SIGINT/SIGHUP or the owner exits

    def _run_seeded(self, clock_config: ClockConfig) -> None:
        """
        Relay on the conductor's clock (seeded, reproducible runs).

        A strategy with a feed of its own (the pursuit's Remote ID sniffer)
        hears it before joining, so nothing on it is lost once the clock runs.
        The proxy steps until the run ends or its vehicle's retirement ends it.
        """
        if not self.strategy.wait_sync(lambda: self.stopping):
            return
        clock = ClockClient(
            (clock_config["host"], clock_config["port"]),
            clock_config["pid"],
            stopping=lambda: self.stopping,
        )
        now.install(clock)
        logging.info(
            "MITM proxy active for vehicle %s on the clock (strategy=%s)",
            self.sysid,
            type(self.strategy).__name__,
        )
        try:
            run_stepped(clock, [_ClockedMITM(self.links, self.strategy, clock)])
        finally:
            clock.close()

    def close(self) -> None:
        """`ManagedProcess` hook: stop the relays and the strategy."""
        self.stop()

    def stop(self) -> None:
        """Stop all relays and close connections."""
        self.strategy.close()
        for relay in self.relays:
            relay.stop()
        # Join before closing so no relay touches a socket after it is closed.
        for relay in self.relays:
            relay.join(timeout=1.0)
        conns = [self.logic_telem, self.gcs_cmd, self.logic_cmd, *self.gcs_telems]
        for conn in conns:
            try:
                conn.close()
            except Exception:
                pass
        logging.info("MITM proxy for vehicle %s stopped", self.sysid)


def parse_arguments() -> tuple[
    int, int, MITMSpec, list[int], int, GRA, list[str], ClockConfig | None
]:
    """Parse MITM proxy CLI arguments."""
    parser = argparse.ArgumentParser(description="Man-in-the-middle MAVLink proxy")
    parser.add_argument("--sysid", type=int, required=True)
    parser.add_argument("--port-offset", type=int, required=True)
    parser.add_argument(
        "--spec",
        type=str,
        default='{"strategy_class": "passthrough", "kwargs": {}}',
        help="JSON-encoded MITMSpec (strategy_class + kwargs)",
    )
    parser.add_argument(
        "--telem-ports",
        type=str,
        default="",
        help="Comma-separated UDP ports of the GCSs monitoring this vehicle",
    )
    parser.add_argument(
        "--gra-origin",
        type=str,
        default='{"lat": 0.0, "lon": 0.0, "alt": 0.0}',
        help="JSON-encoded run origin {lat, lon, alt}, for InterventionStrategy",
    )
    parser.add_argument(
        "--gcs-names",
        type=str,
        default="[]",
        help="JSON-encoded list of GCS names, index-aligned with --telem-ports",
    )
    parser.add_argument(
        "--clock",
        type=str,
        default=None,
        help="Seeded runs only: the ClockConfig as JSON",
    )
    parser.add_argument("--verbose", type=int, default=1)
    args = parser.parse_args()
    spec_data = json.loads(args.spec)
    spec = MITMSpec(
        strategy_class=spec_data["strategy_class"], kwargs=spec_data["kwargs"]
    )
    telem_ports = [int(p) for p in args.telem_ports.split(",") if p]
    origin_data = json.loads(args.gra_origin)
    gra_origin = GRA(origin_data["lat"], origin_data["lon"], origin_data["alt"])
    gcs_names = list(json.loads(args.gcs_names))
    clock: ClockConfig | None = (
        None if args.clock is None else cast("ClockConfig", json.loads(args.clock))
    )
    return (
        args.sysid,
        args.port_offset,
        spec,
        telem_ports,
        args.verbose,
        gra_origin,
        gcs_names,
        clock,
    )


def main() -> None:
    """Entry point for a single-vehicle MITM proxy process."""
    sysid, port_offset, spec, telem_ports, verbose, gra_origin, gcs_names, clock = (
        parse_arguments()
    )
    setup_logging(
        LOGS_PATH / "mitm" / f"mitm_{sysid}.log",
        verbose=verbose or 1,
        console_output=True,
    )
    proxy = MITMProxy(
        sysid,
        port_offset,
        MITMStrategy.build(spec),
        telem_ports,
        gra_origin=gra_origin,
        gcs_names=gcs_names,
        clock=clock,
    )
    run_process(proxy)


if __name__ == "__main__":
    main()
