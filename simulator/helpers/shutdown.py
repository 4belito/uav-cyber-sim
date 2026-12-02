"""
Cooperative shutdown for long-running simulator processes.

Every simulator entity that runs as its own OS process (GCS, Logic, MITM proxy,
ADS-B injector) is torn down by its launcher at the end of a run — and on a
timeout that teardown arrives unannounced, while the entity is still in its
work loop. A process that is hard-killed there never gets to flush what it has
buffered (a GCS loses the trajectories it recorded; every process loses the
tail of its `DataLogger` records).

`ManagedProcess` is the standard lifecycle base for that case. An entity
implements `run`, checks `stopping` in its work loops, and overrides `close` to
flush and release resources; `run_process(entity)` installs the handlers, runs
it, and closes it on the way out. A `SIGTERM`/`SIGINT`/`SIGHUP` flips `stopping`,
the loops wind down, and `close` runs — the same `close` as on a normal,
self-completed exit, so there is a single cleanup path however the process
ends. Every buffered `DataLogger` record is written out right after `close`.

Processes can also be orphaned without any signal, when the notebook kernel
that owns the run crashes or restarts. The handlers therefore start a small
watchdog that requests the same cooperative stop once the run's owner process
(`simulator.helpers.processes.OWNER_PID_ENV`) is gone.

The launcher must still deliver `SIGTERM` *before* any `SIGKILL`: a hard kill
cannot be caught, so `close` would never run. See
`simulator.helpers.processes.terminate_groups`.
"""

from __future__ import annotations

import logging
import os
import signal
import threading
from abc import ABC, abstractmethod
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from types import FrameType

OWNER_POLL_S = 1.0


class ManagedProcess(ABC):
    """
    Base class for runtime processes with cooperative, signal-driven shutdown.

    Subclasses implement `run`, guard their work loops with
    `if self.stopping: break`, and override `close` with their cleanup.
    `run_process` owns the lifecycle around `run`. `close` runs at most once,
    whether the process exits normally or receives a caught signal.
    """

    def __init__(self) -> None:
        self._shutdown = threading.Event()
        self._closed = False

    @property
    def stopping(self) -> bool:
        """True once a shutdown signal has been received (or `request_stop`)."""
        return self._shutdown.is_set()

    def request_stop(self) -> None:
        """Ask the work loops to wind down, as a caught signal would."""
        self._shutdown.set()

    def wait_stop(self, timeout: float | None = None) -> bool:
        """Block until a stop is requested (or `timeout` s); True if stopping."""
        return self._shutdown.wait(timeout)

    @abstractmethod
    def run(self) -> None:
        """Run this process's work until it completes or is asked to stop."""

    def install_signal_handlers(self, watch_owner: bool = True) -> None:
        """
        Route shutdown signals to a cooperative stop. Main thread only.

        `SIGHUP` is included so the process keeps running long enough to flush
        when its launching terminal (xterm/bash wrapper) is torn down alongside
        it, rather than dying on the default hangup action.

        With `watch_owner`, a daemon thread also requests a stop once the run's
        owner process exits (see the module docstring).
        """
        for sig in (signal.SIGTERM, signal.SIGINT, signal.SIGHUP):
            signal.signal(sig, self._on_signal)
        if watch_owner:
            self._start_owner_watchdog()

    def _on_signal(self, signum: int, _frame: FrameType | None) -> None:
        """Flip `stopping` so the work loops exit and `close` can flush."""
        logging.info(f"Received signal {signum}; shutting down gracefully")
        self._shutdown.set()

    def _start_owner_watchdog(self) -> None:
        from simulator.helpers.processes import OWNER_PID_ENV, pid_alive

        raw = os.environ.get(OWNER_PID_ENV)
        if raw is None or not raw.isdigit() or int(raw) == os.getpid():
            return
        owner = int(raw)

        def watch() -> None:
            while not self._shutdown.wait(OWNER_POLL_S):
                if not pid_alive(owner):
                    logging.warning(
                        f"Run owner (pid {owner}) is gone; shutting down gracefully"
                    )
                    self._shutdown.set()

        threading.Thread(target=watch, name="owner-watchdog", daemon=True).start()

    def close(self) -> None:
        """Flush and release resources. Override; the default does nothing."""

    def run_close_once(self) -> None:
        """
        Run `close` exactly once, then flush every buffered `DataLogger` record.

        Exceptions raised by `close` propagate to the caller (the buffered
        records are still written first).
        """
        if self._closed:
            return
        self._closed = True
        try:
            self.close()
        finally:
            # Lazy: `helpers.logging` imports this package's connection helpers.
            from simulator.helpers.logging.data_logger import close_all

            close_all()


def run_process(entity: ManagedProcess) -> None:
    """
    Run a `ManagedProcess` as the body of a process's `main()`.

    Installs the signal handlers (and owner watchdog), calls `run`, and closes
    the entity however it ends.
    """
    entity.install_signal_handlers()
    try:
        entity.run()
    finally:
        entity.run_close_once()
