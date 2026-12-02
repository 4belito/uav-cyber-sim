"""
JSONL logger for structured data collection.

Every process logs its own perspective of a run (a vehicle its ground truth, a
GCS what it observed, the MITM what it injected), so writes happen on the hot
path of every process. Records are therefore buffered in memory and written in
whole-line batches — at most every `FLUSH_INTERVAL_S` or `FLUSH_BYTES` — instead
of opening the file once per record.

The buffer is flushed on `close()`, and every logger still open is flushed at
interpreter exit. A process that shuts down cooperatively (see
`simulator.helpers.shutdown.ManagedProcess`) therefore loses nothing; one that is
hard-killed (`SIGKILL`) loses at most the last ~`FLUSH_INTERVAL_S` of records.

Loggers pointing at the same file within one process share a single buffer, and
each batch is one `O_APPEND` write of complete lines, so records from different
threads (or from another process appending to the same file) never interleave
mid-line.
"""

from __future__ import annotations

import atexit
import json
import logging
import os
import threading
import time
from typing import TYPE_CHECKING

from simulator.helpers.connections.mavlink.streams import JSONType, make_json_safe

if TYPE_CHECKING:
    from pathlib import Path

Record = dict[str, JSONType]

FLUSH_INTERVAL_S = 1.0
FLUSH_BYTES = 256 * 1024


class _Sink:
    """One open JSONL file with a thread-safe, line-batched write buffer."""

    def __init__(self, path: Path) -> None:
        self.path = path
        self._fd: int | None = os.open(
            path, os.O_WRONLY | os.O_CREAT | os.O_APPEND, 0o644
        )
        st = os.fstat(self._fd)
        self._file_id = (st.st_dev, st.st_ino)
        self._lock = threading.Lock()
        self._lines: list[str] = []
        self._size = 0
        self._last_flush = time.monotonic()

    @property
    def closed(self) -> bool:
        return self._fd is None

    def detached(self) -> bool:
        """Return True if `path` was deleted or replaced since this sink opened it."""
        try:
            st = os.stat(self.path)
        except OSError:
            return True
        return (st.st_dev, st.st_ino) != self._file_id

    def append(self, line: str) -> bool:
        """Buffer `line`; False if the sink was closed meanwhile (nothing kept)."""
        with self._lock:
            if self._fd is None:
                return False
            self._lines.append(line)
            self._size += len(line)
            now = time.monotonic()
            if self._size >= FLUSH_BYTES or now - self._last_flush >= FLUSH_INTERVAL_S:
                self._flush_locked(now)
            return True

    def flush(self) -> None:
        with self._lock:
            self._flush_locked(time.monotonic())

    def close(self) -> None:
        with self._lock:
            self._flush_locked(time.monotonic())
            if self._fd is not None:
                os.close(self._fd)
                self._fd = None

    def _flush_locked(self, now: float) -> None:
        self._last_flush = now
        if not self._lines or self._fd is None:
            return
        data = "".join(self._lines).encode()
        self._lines.clear()
        self._size = 0
        view = memoryview(data)
        while view:
            written = os.write(self._fd, view)
            view = view[written:]


_sinks: dict[Path, _Sink] = {}
_sinks_lock = threading.Lock()


def _get_sink(path: Path) -> _Sink:
    """
    Return the process-wide sink for `path`, opening it on first use.

    A sink whose file was deleted or replaced meanwhile (`clean()`, or the
    output reset at the next launch, while a notebook kernel kept its loggers)
    is closed and the file reopened, so new loggers never write into a deleted
    file.
    """
    key = path.resolve()
    with _sinks_lock:
        sink = _sinks.get(key)
        if sink is not None and sink.detached():
            sink.close()
            sink = None
        if sink is None:
            path.parent.mkdir(parents=True, exist_ok=True)
            sink = _Sink(key)
            _sinks[key] = sink
        return sink


def flush_all() -> None:
    """Write every buffered record of this process to disk."""
    with _sinks_lock:
        sinks = list(_sinks.values())
    for sink in sinks:
        try:
            sink.flush()
        except OSError as e:
            logging.error(f"Data flush error ({sink.path}): {e}")


def close_all() -> None:
    """Flush and close every logger file this process has open."""
    with _sinks_lock:
        sinks = list(_sinks.values())
        _sinks.clear()
    for sink in sinks:
        try:
            sink.close()
        except OSError as e:
            logging.error(f"Data close error ({sink.path}): {e}")


atexit.register(close_all)


class DataLogger:
    """Reusable JSONL logger for UAV data: one `veh_<sysid>.jsonl` per directory."""

    def __init__(self, path: Path, sysid: int) -> None:
        path.mkdir(parents=True, exist_ok=True)
        self.sysid = sysid
        self._path = path / f"veh_{sysid}.jsonl"
        self._sink: _Sink | None = None

    @property
    def path(self) -> Path:
        """File this logger appends to."""
        return self._path

    def write(self, record: Record) -> None:
        """Buffer one record (made JSON-safe here; callers need not)."""
        try:
            line = json.dumps(
                make_json_safe(
                    {"sysid": self.sysid, "time_logged": time.time(), **record}
                )
            )
            line += "\n"
            # A closed sink (`close_all`, or another logger on the same file
            # closed it) is replaced by a freshly opened one.
            if self._sink is None or not self._sink.append(line):
                self._sink = _get_sink(self._path)
                self._sink.append(line)
        except Exception as e:
            logging.error(f"Data write error: {e}")

    def flush(self) -> None:
        """Write this logger's buffered records to disk now."""
        if self._sink is not None:
            self._sink.flush()

    def close(self) -> None:
        """
        Flush and close this logger's file.

        The file is shared with any other logger of this process writing to the
        same path; it reopens transparently if written to again.
        """
        sink = self._sink
        if sink is None:
            return
        self._sink = None
        with _sinks_lock:
            if _sinks.get(sink.path) is sink:
                del _sinks[sink.path]
        sink.close()
