"""
Parameter snapshot for the read-only QGC relay.

QGroundControl decides from a vehicle's parameters whether it is set up
(calibrated sensors, radio, ...); with too few it opens "Vehicle Setup"
instead of the map. In a seeded run the relay may not ask the real vehicles,
so it serves this snapshot instead: the full parameter list of a throwaway SITL
started from the same binary, model and parameter files, outside the clock and
in a temporary folder. Nothing of it touches the simulation.

Snapshots are cached on disk, keyed by the binary and the parameter files'
contents, so only the first run with a new build or parameter stack pays the
few seconds the throwaway SITL takes.
"""

from __future__ import annotations

import contextlib
import hashlib
import json
import logging
import os
import socket
import subprocess
import tempfile
import time
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import TYPE_CHECKING, Any

from simulator.config import SITL_INSTANCE_STRIDE, VehPort
from simulator.helpers.connections.mavlink.conn import connect
from simulator.helpers.connections.ports import wait_for_port

if TYPE_CHECKING:
    from collections.abc import Sequence

    from simulator.helpers.connections import MAVConnection

CACHE_DIR = (
    Path(os.environ.get("XDG_CACHE_HOME", Path.home() / ".cache"))
    / "uav-cyber-sim"
    / "qgc_params"
)
FIRST_INSTANCE = 60  # throwaway SITL ports 5760 + 10*N: clear of a simulation
LAST_INSTANCE = 120
DOWNLOAD_TIMEOUT_S = 60.0


@dataclass(frozen=True)
class ParamValue:
    """One parameter as PARAM_VALUE carries it."""

    name: str
    value: float
    ptype: int


def snapshot_params(
    binary: Path, model: str, defaults: Sequence[str]
) -> list[ParamValue]:
    """Return the full parameter list SITL boots with, from cache or a fresh SITL."""
    path = CACHE_DIR / f"{_cache_key(binary, model, defaults)}.json"
    with contextlib.suppress(OSError, ValueError, KeyError, TypeError):
        rows: list[dict[str, Any]] = json.loads(path.read_text())
        return [
            ParamValue(str(r["name"]), float(r["value"]), int(r["ptype"])) for r in rows
        ]
    t0 = time.monotonic()
    params = _download(binary, model, defaults)
    CACHE_DIR.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps([asdict(p) for p in params]))
    logging.info(
        f"🗺️  QGC parameter snapshot: {len(params)} parameters of {model} "
        f"({time.monotonic() - t0:.0f} s, cached for the next runs)"
    )
    return params


def _cache_key(binary: Path, model: str, defaults: Sequence[str]) -> str:
    st = binary.stat()
    h = hashlib.sha256(f"{binary}|{st.st_size}|{st.st_mtime_ns}|{model}".encode())
    for name in defaults:
        h.update(name.encode())
        h.update(Path(name).read_bytes())
    return h.hexdigest()[:24]


def _free_instance() -> int:
    """Return a SITL instance whose whole port block is free (TCP and UDP)."""
    for inst in range(FIRST_INSTANCE, LAST_INSTANCE):
        base = VehPort.ARP_SERIAL0 + SITL_INSTANCE_STRIDE * inst
        if all(_free(port) for port in range(base, base + SITL_INSTANCE_STRIDE)):
            return inst
    raise RuntimeError("no free SITL instance for the QGC parameter snapshot")


def _free(port: int) -> bool:
    for kind in (socket.SOCK_STREAM, socket.SOCK_DGRAM):
        with socket.socket(socket.AF_INET, kind) as sock:
            try:
                sock.bind(("127.0.0.1", port))
            except OSError:
                return False
    return True


def _download(binary: Path, model: str, defaults: Sequence[str]) -> list[ParamValue]:
    """Boot a throwaway SITL in a temporary folder and read every parameter."""
    inst = _free_instance()
    port = VehPort.ARP_SERIAL0 + SITL_INSTANCE_STRIDE * inst
    cmd = [
        str(binary),
        "--model",
        model,
        "-I",
        str(inst),
        "--defaults",
        ",".join(defaults),
    ]
    with tempfile.TemporaryDirectory(prefix="qgc_params_") as workdir:
        sitl = subprocess.Popen(
            cmd, cwd=workdir, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
        )
        try:
            wait_for_port(port, timeout=0.1, startup_delay=0)
            conn = connect(
                f"tcp:127.0.0.1:{port}", src_sysid=255, src_compid=0, retries=50
            )  # pymavlink's default ids: a GCS
            try:
                return _read_all(conn)
            finally:
                conn.close()
        finally:
            sitl.terminate()
            try:
                sitl.wait(10)
            except subprocess.TimeoutExpired:
                sitl.kill()


def _read_all(conn: MAVConnection) -> list[ParamValue]:
    """Fetch the whole list; re-request missing indices until complete."""
    conn.wait_heartbeat(timeout=30)
    target = conn.target_system, conn.target_component
    conn.mav.param_request_list_send(*target)
    got: dict[int, ParamValue] = {}
    count: int | None = None
    deadline = time.monotonic() + DOWNLOAD_TIMEOUT_S
    last_new = time.monotonic()
    while time.monotonic() < deadline:
        msg = conn.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.5)
        if msg is not None:
            count = int(msg.param_count)
            index = int(msg.param_index)
            if 0 <= index < count and index not in got:
                got[index] = ParamValue(
                    str(msg.param_id), float(msg.param_value), int(msg.param_type)
                )
                last_new = time.monotonic()
        if count is not None and len(got) == count:
            return [got[i] for i in range(count)]
        if count is not None and time.monotonic() - last_new > 1.0:
            for i in (i for i in range(count) if i not in got):
                conn.mav.param_request_read_send(*target, b"", i)
            last_new = time.monotonic()
    raise TimeoutError(f"parameter download incomplete: {len(got)}/{count}")
