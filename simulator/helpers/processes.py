"""
Launch simulator subprocesses and tear them down again.

Every command is started in its own session (`start_new_session`), so its
process group holds the `bash -c` wrapper *and* the real program, and one
`killpg` reaches both. Each launch is also recorded in a small on-disk registry
(`PROCESS_REGISTRY`), whichever process did the launching (the notebook kernel,
a GCS, a visualizer). That is what lets the Simulator stop exactly the processes
it started — gracefully first, so Python processes flush their data and
QGroundControl/Gazebo exit cleanly — and lets a later launch reap processes a
crashed or restarted kernel left behind.
"""

from __future__ import annotations

import contextlib
import json
import logging
import os
import platform
import signal
import time
from dataclasses import asdict, dataclass
from enum import StrEnum
from subprocess import DEVNULL, Popen
from typing import TYPE_CHECKING

from simulator.config import LOGS_PATH

if TYPE_CHECKING:
    from collections.abc import Container, Iterable

# Launch registry: one JSON line per process group started by this simulator.
PROCESS_REGISTRY = LOGS_PATH / "processes.jsonl"
# Env var naming the process that owns a run (the notebook kernel / script that
# built the Simulator). Children inherit it; see `owner_pid`.
OWNER_PID_ENV = "UAVSIM_OWNER_PID"


class SimProcess(StrEnum):
    """Enum for different types of simulation processes."""

    ARDUPILOT = "ardupilot"
    LOGIC = "logic"
    GCS = "gcs"
    ADSB_SOCAT = "adsb_socat"
    ADSB_INJECTOR = "adsb_injector"
    MITM = "mitm"


def create_process(
    cmd: str,
    after: str = "exit",
    visible: bool = True,
    title: str = "Terminal",
    env_cmd: str | None = None,
    suppress_output: bool = False,
    terminal_geometry: str = "80x10",
    new_process_group: bool = True,
    cwd: str | None = None,
    env: dict[str, str] | None = None,
    role: str | None = None,
    sysid: int | None = None,
) -> Popen[bytes]:
    """
    Launch a subprocess, optionally in a visible terminal and register it.

    `new_process_group` (default) starts it in its own session, so
    `terminate_groups([proc.pid])` reaches the wrapper and the program alike,
    and a terminal/kernel signal aimed at the launcher does not leak into it.
    Set `role` for processes managed by the simulator; omit it for processes
    whose lifecycle is managed directly by the caller.
    """
    if role is None and sysid is not None:
        raise ValueError("sysid requires a process role")
    if role is not None and not new_process_group:
        raise ValueError("Registered processes must start in their own process group")

    redirect = " > /dev/null 2>&1" if suppress_output else ""

    full_cmd = (
        (f"{env_cmd}; " if env_cmd else "")
        + f"{cmd}{redirect}"
        + (f"; {after}" if visible else "")
    )

    bash_cmd = ["bash", "-c", full_cmd]

    env = env if env is not None else os.environ.copy()
    # Drop a broken GNOME terminal session (VNC).
    env.pop("GNOME_TERMINAL_SERVICE", None)
    env.pop("GNOME_TERMINAL_SCREEN", None)
    if visible and platform.system() == "Linux":
        display_env = env.get("DISPLAY")
        if not display_env:
            raise RuntimeError("DISPLAY not set. X11 forwarding may not be active.")

        env["DISPLAY"] = display_env
        # xterm for SSH/container/snap: under a snap lib path gnome-terminal
        # dies with "libpthread.so.0: undefined symbol __libc_pthread_init".
        # VS Code (snap) terminals drop `SNAP` but keep GTK paths into /snap,
        # which is enough to break it, so check those too.
        snap_gtk = any(
            env.get(var, "").startswith("/snap/")
            for var in ("GTK_PATH", "GTK_EXE_PREFIX", "GIO_MODULE_DIR", "LOCPATH")
        )
        if (
            "SSH_CONNECTION" in env
            or "REMOTE_CONTAINERS" in env
            or "SNAP" in env
            or snap_gtk
        ):
            terminal_cmd = [
                "xterm",
                "-fa",
                "DejaVu Sans Mono",
                "-fs",
                "10",
                "-u8",
                "-T",
                title,
                "-geometry",
                terminal_geometry,
                "-e",
            ] + bash_cmd
        else:
            terminal_cmd = [
                "gnome-terminal",
                "--title",
                title,
                f"--geometry={terminal_geometry}",
                "--",
            ] + bash_cmd

        proc = Popen(
            terminal_cmd,
            env=env,
            cwd=cwd,
            start_new_session=new_process_group,
        )
        if role is not None:
            _register_process(proc, role, sysid)
        return proc

    if visible:
        raise OSError("Unsupported OS for visible terminal mode.")

    proc = Popen(
        bash_cmd,
        stdout=DEVNULL if suppress_output else None,
        stderr=DEVNULL if suppress_output else None,
        env=env,
        cwd=cwd,
        start_new_session=new_process_group,
    )
    if role is not None:
        _register_process(proc, role, sysid)
    return proc


def owner_pid() -> int:
    """
    Pid of the process that owns the current run.

    The Simulator exports its own pid as `OWNER_PID_ENV` before launching, so
    every child (and grandchild) agrees on it; outside a Simulator run this is
    simply the current process.
    """
    raw = os.environ.get(OWNER_PID_ENV)
    if raw is not None and raw.isdigit():
        return int(raw)
    return os.getpid()


def pid_alive(pid: int) -> bool:
    """Whether a process with this pid exists (zombies count as gone)."""
    stat = _read_stat(pid)
    return stat is not None and stat[0] not in ("Z", "X")


def _read_stat(pid: int) -> tuple[str, int, int] | None:
    """`(state, pgrp, starttime)` from `/proc/<pid>/stat`, or None if gone."""
    try:
        with open(f"/proc/{pid}/stat") as f:
            raw = f.read()
    except OSError:
        return None
    # `comm` (field 2) may contain spaces/parens: split after its closing paren.
    fields = raw[raw.rfind(")") + 2 :].split()
    try:
        return fields[0], int(fields[2]), int(fields[19])
    except (IndexError, ValueError):
        return None


def _live_groups(pgids: set[int]) -> set[int]:
    """Return the subset of `pgids` that still has a non-zombie member."""
    alive: set[int] = set()
    if not pgids:
        return alive
    try:
        entries = os.listdir("/proc")
    except OSError:
        return set(pgids)  # no procfs: assume alive, let SIGKILL settle it
    for entry in entries:
        if not entry.isdigit():
            continue
        stat = _read_stat(int(entry))
        if stat is not None and stat[1] in pgids and stat[0] not in ("Z", "X"):
            alive.add(stat[1])
            if alive == pgids:
                break
    return alive


def _reap(pgids: Iterable[int]) -> None:
    """Collect our exited children in these groups, so none linger as zombies."""
    for pgid in pgids:
        while True:
            try:
                pid, _ = os.waitpid(-pgid, os.WNOHANG)
            except ChildProcessError:
                break  # none of our children are (still) in this group
            if pid == 0:
                break


def _signal_groups(pgids: Iterable[int], sig: signal.Signals) -> None:
    for pgid in pgids:
        try:
            os.killpg(pgid, sig)
        except ProcessLookupError:
            pass
        except PermissionError as e:
            logging.warning(f"Cannot signal process group {pgid}: {e}")


def terminate_groups(
    pgids: Iterable[int], grace: float = 2.0, poll: float = 0.05
) -> None:
    """
    Stop whole process groups: SIGTERM all of them at once, then SIGKILL laggards.

    Returns as soon as every group is gone, so a fast-exiting set costs a few
    polls rather than a fixed wait; only a group that ignores SIGTERM for
    `grace` seconds is force-killed. Exited children of the caller are reaped
    on the way.
    """
    targets = {p for p in pgids if p > 1}  # never 0/1: own group / init
    if not targets:
        return
    _signal_groups(targets, signal.SIGTERM)
    deadline = time.monotonic() + grace
    while True:
        _reap(targets)
        targets = _live_groups(targets)
        if not targets or time.monotonic() >= deadline:
            break
        time.sleep(poll)
    if not targets:
        return
    logging.debug(f"Process groups {sorted(targets)} ignored SIGTERM; killing")
    _signal_groups(targets, signal.SIGKILL)
    deadline = time.monotonic() + 1.0
    while targets and time.monotonic() < deadline:
        time.sleep(poll)
        _reap(targets)
        targets = _live_groups(targets)


def terminate_process_group(
    proc: Popen[bytes],
    name: str,
    timeout: float = 1.0,
) -> None:
    """Terminate one launched process's group gracefully, then forcefully if needed."""
    terminate_groups([proc.pid], grace=timeout)
    proc.poll()  # reap the wrapper if it is ours
    logging.debug(f"process {name} terminated")


# Roles whose processes others read from (SITL, the ADS-B serial cable, the
# visualizers). They are stopped *after* the rest, so Logic/MITM/ADS-B are not
# left spinning on a dead link while they flush.
BACKEND_ROLES = frozenset(
    {
        SimProcess.ARDUPILOT,
        SimProcess.ADSB_SOCAT,
        "gazebo",
        "qgroundcontrol",
    }
)


@dataclass(frozen=True)
class ProcessRecord:
    """One registry line: a process group this simulator launched."""

    pgid: int
    role: str
    owner_pid: int
    leader_start: int  # leader's /proc starttime, to detect pid reuse
    sysid: int | None = None


def _register_process(proc: Popen[bytes], role: str, sysid: int | None = None) -> None:
    """
    Record a process launched by `create_process` in the registry.

    Only valid for processes started in their own session (the default), whose
    pid is therefore also their process-group id.
    """
    stat = _read_stat(proc.pid)
    if stat is None:
        return  # already gone
    record = ProcessRecord(
        pgid=proc.pid,
        role=role,
        owner_pid=owner_pid(),
        leader_start=stat[2],
        sysid=sysid,
    )
    try:
        PROCESS_REGISTRY.parent.mkdir(parents=True, exist_ok=True)
        # One short O_APPEND write per line: safe with concurrent launchers.
        fd = os.open(PROCESS_REGISTRY, os.O_WRONLY | os.O_CREAT | os.O_APPEND, 0o644)
        try:
            os.write(fd, (json.dumps(asdict(record)) + "\n").encode())
        finally:
            os.close(fd)
    except OSError as e:
        logging.warning(f"Could not register process {role} ({proc.pid}): {e}")


def read_registry() -> list[ProcessRecord]:
    """Every record in the registry (malformed lines are skipped)."""
    records: list[ProcessRecord] = []
    try:
        with PROCESS_REGISTRY.open() as f:
            lines = f.readlines()
    except OSError:
        return records
    for line in lines:
        with contextlib.suppress(ValueError, TypeError, KeyError):
            d = json.loads(line)
            records.append(
                ProcessRecord(
                    pgid=int(d["pgid"]),
                    role=str(d["role"]),
                    owner_pid=int(d["owner_pid"]),
                    leader_start=int(d["leader_start"]),
                    sysid=None if d.get("sysid") is None else int(d["sysid"]),
                )
            )
    return records


def _is_ours(record: ProcessRecord) -> bool:
    """
    Whether `record.pgid` still names the group we launched.

    While any member is alive the kernel cannot hand the number out again, so a
    live group is ours unless its leader is a *different* process than the one
    recorded (the number was reused after the whole group had exited).
    """
    stat = _read_stat(record.pgid)
    if stat is not None and stat[0] not in ("Z", "X"):
        return stat[2] == record.leader_start
    return True


def stop_registered(
    *,
    owners: set[int] | None = None,
    dead_owners_only: bool = False,
    grace: float = 2.0,
) -> int:
    """
    Terminate registered process groups and drop them from the registry.

    `owners` limits it to groups launched for those run owners (default: all);
    `dead_owners_only` limits it to groups whose owner process is gone — the
    leftovers of a crashed or restarted kernel. Records of groups that already
    exited are pruned either way. Returns how many live groups were stopped.
    """
    records = read_registry()
    if not records:
        return 0
    live = _live_groups({r.pgid for r in records})
    targets: dict[int, str] = {}
    keep: list[ProcessRecord] = []
    for r in records:
        if r.pgid not in live:
            continue  # exited: prune
        selected = (owners is None or r.owner_pid in owners) and (
            not dead_owners_only or not pid_alive(r.owner_pid)
        )
        if not selected:
            keep.append(r)
        elif _is_ours(r):
            targets[r.pgid] = r.role
    clients = [g for g, role in targets.items() if role not in BACKEND_ROLES]
    terminate_groups(clients, grace=grace)
    terminate_groups(set(targets) - set(clients), grace=grace)
    _rewrite_registry(keep)
    return len(targets)


def _rewrite_registry(records: list[ProcessRecord]) -> None:
    try:
        if not records:
            PROCESS_REGISTRY.unlink(missing_ok=True)
            return
        tmp = PROCESS_REGISTRY.with_suffix(".tmp")
        tmp.write_text("".join(json.dumps(asdict(r)) + "\n" for r in records))
        tmp.replace(PROCESS_REGISTRY)
    except OSError as e:
        logging.warning(f"Could not update the process registry: {e}")


# --- Sweep by run marker -----------------------------------------------------
# The registry only knows the groups it launched. Anything else a run started (a
# grandchild that left its group, the program inside a visible terminal, a
# process whose registry line was lost) is found by the `OWNER_PID_ENV` marker
# every launched process inherits. Unlike a command-line name match, this never
# reaches a process the simulator did not start.

_MARKER = f"{OWNER_PID_ENV}=".encode()


def _run_marker(pid: int) -> int | None:
    """Return the `OWNER_PID_ENV` value in `pid`'s environment (None if absent)."""
    try:
        with open(f"/proc/{pid}/environ", "rb") as f:
            environ = f.read()
    except OSError:
        return None  # gone, or another user's process
    for entry in environ.split(b"\0"):
        if entry.startswith(_MARKER):
            value = entry[len(_MARKER) :]
            return int(value) if value.isdigit() else None
    return None


def _ppid(pid: int) -> int | None:
    try:
        with open(f"/proc/{pid}/stat") as f:
            raw = f.read()
    except OSError:
        return None
    fields = raw[raw.rfind(")") + 2 :].split()
    try:
        return int(fields[1])
    except (IndexError, ValueError):
        return None


def _self_and_ancestors() -> set[int]:
    pids: set[int] = set()
    pid: int | None = os.getpid()
    while pid is not None and pid > 1 and pid not in pids:
        pids.add(pid)
        pid = _ppid(pid)
    return pids


def find_marked(owners: Container[int] | None = None) -> set[int]:
    """
    Live processes some run launched: those carrying the `OWNER_PID_ENV` marker.

    `owners` limits it to the runs of those owner pids (default: every run).
    `/proc/<pid>/environ` shows only the environment a process started with, so
    the kernel or script that owns a run (it sets the marker in its own
    `os.environ` at launch) never matches. This process and its ancestors are
    excluded too: a shell left open in a simulator terminal inherits the marker,
    and a script started from it must not kill itself or that shell.
    """
    found: set[int] = set()
    exclude = _self_and_ancestors()
    try:
        entries = os.listdir("/proc")
    except OSError:
        return found
    for entry in entries:
        if not entry.isdigit():
            continue
        pid = int(entry)
        if pid in exclude:
            continue
        owner = _run_marker(pid)
        if owner is None:
            continue
        if owners is not None and owner not in owners:
            continue
        if pid_alive(pid):
            found.add(pid)
    return found


def _signal_pids(pids: Iterable[int], sig: signal.Signals) -> None:
    for pid in pids:
        with contextlib.suppress(ProcessLookupError, PermissionError):
            os.kill(pid, sig)


def _reap_pids(pids: Iterable[int]) -> None:
    """Collect those of `pids` that are our exited children (no zombies left)."""
    for pid in pids:
        with contextlib.suppress(ChildProcessError):
            os.waitpid(pid, os.WNOHANG)


def terminate_marked(
    owners: Container[int] | None = None,
    grace: float = 2.0,
    poll: float = 0.05,
) -> int:
    """
    Stop every process `find_marked` returns: SIGTERM, then SIGKILL laggards.

    SIGTERM first so managed processes flush their data and QGroundControl/Gazebo
    exit cleanly; whatever ignores it for `grace` seconds is force-killed.
    Returns how many processes were signalled.
    """
    targets = find_marked(owners)
    if not targets:
        return 0
    n = len(targets)
    _signal_pids(targets, signal.SIGTERM)
    deadline = time.monotonic() + grace
    while targets and time.monotonic() < deadline:
        time.sleep(poll)
        _reap_pids(targets)
        targets = {p for p in targets if pid_alive(p)}
    if targets:
        logging.debug(f"Processes {sorted(targets)} ignored SIGTERM; killing")
        _signal_pids(targets, signal.SIGKILL)
        deadline = time.monotonic() + 1.0
        while targets and time.monotonic() < deadline:
            time.sleep(poll)
            _reap_pids(targets)
            targets = {p for p in targets if pid_alive(p)}
    return n


SimProcesses = list[SimProcess]
