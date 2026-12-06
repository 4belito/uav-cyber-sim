"""
Live Gazebo markers: draw and move visual markers while a simulation runs.

`GazMarker`s are baked into the world file before Gazebo starts, so they cannot
move. This module draws markers at runtime through Gazebo classic's `/marker`
ignition-transport service:

- `GazLiveMarkers` — low-level client: spheres, line lists/strips, deletes.
- `LiveOverlay` — base of the live drawings `Simulator.run()` starts (chosen by
  `Gazebo.overlays`): a background thread that redraws a few times a second.
- `LocalizationOverlay` — during a Remote ID localization run, draws each
  transmitter estimate, its covariance ellipsoid, observer rays, and the
  trail of past estimates (trace the true path with `TraceOverlay`).
- `TraceOverlay` — draws chosen vehicles' flown paths (`Gazebo(show_traces=...)`).

`/marker` is reached through `marker_bridge`, a tiny C++ program (source next to
this file) compiled on first use into `runtime_bin/` and kept open for the
whole run. Without a compiler or the ignition-transport headers it falls back
to one `gz marker -m` process per marker, which works but costs ~1.5 s of CPU
each, so the overlay then redraws far less often.
"""

from __future__ import annotations

import json
import logging
import math
import subprocess
import threading
import time
from abc import ABC, abstractmethod
from collections import deque
from pathlib import Path
from typing import IO, TYPE_CHECKING, Literal, Self

import numpy as np

from simulator.config import LOGS_PATH, RUNTIME_GAZEBO_BIN, Color
from simulator.helpers.coordinates import ENU
from simulator.localization.estimate import RIDEstimate

if TYPE_CHECKING:
    from collections.abc import Iterable, Mapping, Sequence
    from types import TracebackType

    from numpy.typing import NDArray

    from simulator.entities import SimGCS
    from simulator.oracle import Oracle

_BRIDGE_SRC_NAME = "marker_bridge.cc"
_BRIDGE_LIBS = ["ignition-transport8", "ignition-msgs5"]
_MATERIAL_URI = "file://media/materials/scripts/gazebo.material"

# Opaque, self-lit materials: they stay readable in the city's shadows.
_SOLID: dict[Color, str] = {
    Color.BLUE: "Gazebo/BlueGlow",
    Color.GREEN: "Gazebo/GreenGlow",
    Color.RED: "Gazebo/RedGlow",
    Color.ORANGE: "Gazebo/Orange",
    Color.YELLOW: "Gazebo/YellowGlow",
    Color.WHITE: "Gazebo/WhiteGlow",
    Color.BLACK: "Gazebo/Black",
}
_TRANSPARENT: dict[Color, str] = {
    Color.BLUE: "Gazebo/BlueTransparent",
    Color.GREEN: "Gazebo/GreenTransparent",
    Color.RED: "Gazebo/RedTransparent",
    Color.ORANGE: "Gazebo/OrangeTransparent",
    Color.YELLOW: "Gazebo/YellowTransparent",
    Color.WHITE: "Gazebo/GreyTransparent",
    Color.BLACK: "Gazebo/BlackTransparent",
}
# Lines are 1 px wide: self-lit ("Glow") materials wash them out to white, so
# they use the plain ones. Use `rod` where a line must be seen from afar.
_LINE: dict[Color, str] = {
    Color.BLUE: "Gazebo/Blue",
    Color.GREEN: "Gazebo/Green",
    Color.RED: "Gazebo/Red",
    Color.ORANGE: "Gazebo/Orange",
    Color.YELLOW: "Gazebo/Yellow",
    Color.WHITE: "Gazebo/White",
    Color.BLACK: "Gazebo/Black",
}

MarkerType = Literal["SPHERE", "LINE_LIST", "LINE_STRIP"]
MaterialKind = Literal["solid", "transparent", "line"]


def _vec(p: ENU) -> str:
    return f"{{x: {p.x:.3f}, y: {p.y:.3f}, z: {p.z:.3f}}}"


def _material(color: Color, kind: MaterialKind = "solid") -> str:
    table = {"solid": _SOLID, "transparent": _TRANSPARENT, "line": _LINE}[kind]
    name = table[color]
    return f"material: {{script: {{name: '{name}', uri: '{_MATERIAL_URI}'}}}}"


Vec3 = tuple[float, float, float]
Quaternion = tuple[float, float, float, float]


def _cross(a: Vec3, b: Vec3) -> Vec3:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _unit(a: Vec3) -> Vec3:
    n = math.sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2])
    return (a[0] / n, a[1] / n, a[2] / n)


def _rotation_quaternion(rotation: NDArray[np.float64]) -> Quaternion:
    """Convert a 3×3 rotation matrix to a normalized wxyz quaternion."""
    trace = float(np.trace(rotation))
    if trace > 0.0:
        scale = 2.0 * math.sqrt(trace + 1.0)
        q = (
            0.25 * scale,
            (rotation[2, 1] - rotation[1, 2]) / scale,
            (rotation[0, 2] - rotation[2, 0]) / scale,
            (rotation[1, 0] - rotation[0, 1]) / scale,
        )
    elif rotation[0, 0] > rotation[1, 1] and rotation[0, 0] > rotation[2, 2]:
        scale = 2.0 * math.sqrt(
            max(0.0, 1.0 + rotation[0, 0] - rotation[1, 1] - rotation[2, 2])
        )
        q = (
            (rotation[2, 1] - rotation[1, 2]) / scale,
            0.25 * scale,
            (rotation[0, 1] + rotation[1, 0]) / scale,
            (rotation[0, 2] + rotation[2, 0]) / scale,
        )
    elif rotation[1, 1] > rotation[2, 2]:
        scale = 2.0 * math.sqrt(
            max(0.0, 1.0 + rotation[1, 1] - rotation[0, 0] - rotation[2, 2])
        )
        q = (
            (rotation[0, 2] - rotation[2, 0]) / scale,
            (rotation[0, 1] + rotation[1, 0]) / scale,
            0.25 * scale,
            (rotation[1, 2] + rotation[2, 1]) / scale,
        )
    else:
        scale = 2.0 * math.sqrt(
            max(0.0, 1.0 + rotation[2, 2] - rotation[0, 0] - rotation[1, 1])
        )
        q = (
            (rotation[1, 0] - rotation[0, 1]) / scale,
            (rotation[0, 2] + rotation[2, 0]) / scale,
            (rotation[1, 2] + rotation[2, 1]) / scale,
            0.25 * scale,
        )
    norm = math.sqrt(sum(component * component for component in q))
    return (q[0] / norm, q[1] / norm, q[2] / norm, q[3] / norm)


def build_marker_bridge() -> Path | None:
    """
    Return the compiled `marker_bridge`, (re)building it if missing or stale.

    `None` (with a warning) when it cannot be built: no `pkg-config`/`g++`, or
    no ignition-transport/msgs development files.
    """
    src = Path(__file__).parent / "marker_bridge" / _BRIDGE_SRC_NAME
    out = RUNTIME_GAZEBO_BIN / "marker_bridge"
    if out.exists() and out.stat().st_mtime >= src.stat().st_mtime:
        return out
    try:
        flags = subprocess.run(
            ["pkg-config", "--cflags", "--libs", *_BRIDGE_LIBS],
            capture_output=True,
            text=True,
            check=True,
        ).stdout.split()
        RUNTIME_GAZEBO_BIN.mkdir(parents=True, exist_ok=True)
        logging.info("🖍️  Building Gazebo marker bridge (first use only)...")
        subprocess.run(
            ["g++", "-O2", str(src), "-o", str(out), *flags],
            capture_output=True,
            text=True,
            check=True,
        )
    except (OSError, subprocess.CalledProcessError) as e:
        detail = e.stderr if isinstance(e, subprocess.CalledProcessError) else e
        logging.warning(
            f"🖍️  Could not build the Gazebo marker bridge; live markers fall "
            f"back to slow `gz marker` calls. Cause: {detail}"
        )
        return None
    return out


class GazLiveMarkers:
    """
    Add, move and delete Gazebo markers at runtime (ENU = Gazebo world frame).

    Every call re-sends the whole marker (`ADD_MODIFY`), so redrawing a marker
    with the same `ns`/`id` moves or reshapes it. Calls never block: sent to the
    persistent bridge, or, in fallback mode, dropped when too many `gz marker`
    processes are still running. Markers sent before Gazebo's window is up are
    lost; redraw periodically. Use as a context manager, or call `close()`.
    """

    def __init__(self, max_fallback_procs: int = 2) -> None:
        self._lock = threading.Lock()
        self._max_fallback = max_fallback_procs
        self._fallback: list[subprocess.Popen[bytes]] = []
        self._log: IO[str] | None = None
        self._bridge: subprocess.Popen[str] | None = None
        binary = build_marker_bridge()
        if binary is not None:
            LOGS_PATH.mkdir(parents=True, exist_ok=True)
            self._log = (LOGS_PATH / "marker_bridge.log").open("w")
            self._bridge = subprocess.Popen(
                [str(binary)],
                stdin=subprocess.PIPE,
                stdout=subprocess.DEVNULL,
                stderr=self._log,
                text=True,
            )

    @property
    def fast(self) -> bool:
        """True when markers go through the persistent bridge (not `gz marker`)."""
        return self._bridge is not None

    def sphere(
        self,
        ns: str,
        marker_id: int,
        pos: ENU,
        color: Color,
        radius: float,
        transparent: bool = False,
    ) -> None:
        """Draw (or move) a sphere of `radius` m centred at `pos`."""
        d = 2.0 * radius
        self._send(
            f"action: ADD_MODIFY, type: SPHERE, ns: '{ns}', id: {marker_id}, "
            f"pose: {{position: {_vec(pos)}}}, scale: {{x: {d}, y: {d}, z: {d}}}, "
            f"{_material(color, 'transparent' if transparent else 'solid')}"
        )

    def ellipsoid(
        self,
        ns: str,
        marker_id: int,
        pos: ENU,
        semi_axes: Vec3,
        orientation: Quaternion,
        color: Color,
        transparent: bool = True,
    ) -> None:
        """Draw an oriented ellipsoid, with `semi_axes` in metres."""
        self._send(
            f"action: ADD_MODIFY, type: SPHERE, ns: '{ns}', id: {marker_id}, "
            f"pose: {{position: {_vec(pos)}, orientation: "
            f"{{w: {orientation[0]:.6f}, x: {orientation[1]:.6f}, "
            f"y: {orientation[2]:.6f}, z: {orientation[3]:.6f}}}}}, "
            f"scale: {{x: {2.0 * semi_axes[0]:.3f}, "
            f"y: {2.0 * semi_axes[1]:.3f}, z: {2.0 * semi_axes[2]:.3f}}}, "
            f"{_material(color, 'transparent' if transparent else 'solid')}"
        )

    def rod(
        self, ns: str, marker_id: int, a: ENU, b: ENU, color: Color, radius: float
    ) -> None:
        """Draw (or move) a solid cylinder from `a` to `b`: a line visible from afar."""
        dx, dy, dz = b.x - a.x, b.y - a.y, b.z - a.z
        length = math.sqrt(dx * dx + dy * dy + dz * dz)
        if length < 1e-6:
            self.delete(ns, marker_id)
            return
        # Rotate the cylinder's +z axis onto (b - a): axis z x d, angle acos(dz/L).
        angle = math.acos(max(-1.0, min(1.0, dz / length)))
        axis_x, axis_y = -dy, dx
        norm = math.hypot(axis_x, axis_y)
        if norm < 1e-9:  # vertical: no rotation, or a half-turn about x
            qw, qx, qy = (1.0, 0.0, 0.0) if dz > 0 else (0.0, 1.0, 0.0)
        else:
            sin_half = math.sin(angle / 2.0)
            qw = math.cos(angle / 2.0)
            qx, qy = axis_x / norm * sin_half, axis_y / norm * sin_half
        mid = ENU((a.x + b.x) / 2.0, (a.y + b.y) / 2.0, (a.z + b.z) / 2.0)
        d = 2.0 * radius
        self._send(
            f"action: ADD_MODIFY, type: CYLINDER, ns: '{ns}', id: {marker_id}, "
            f"pose: {{position: {_vec(mid)}, "
            f"orientation: {{w: {qw:.6f}, x: {qx:.6f}, y: {qy:.6f}, z: 0}}}}, "
            f"scale: {{x: {d}, y: {d}, z: {length:.3f}}}, {_material(color)}"
        )

    def dashed(
        self,
        ns: str,
        marker_id: int,
        a: ENU,
        b: ENU,
        color: Color,
        width: float,
        dash_m: float = 1.2,
        gap_m: float = 0.8,
        max_dashes: int = 80,
    ) -> None:
        """
        Draw (or move) a dashed bar from `a` to `b`: one TRIANGLE_LIST marker.

        Each dash is a square prism `width` m thick (4 side faces, 8 triangles),
        so it reads like a thin rod from any angle. All dashes travel in one
        message, so a long dashed line costs one marker update, not one per dash.
        When the bar is too long for `max_dashes`, dashes and gaps stretch
        together, keeping their proportion.
        """
        dx, dy, dz = b.x - a.x, b.y - a.y, b.z - a.z
        length = math.sqrt(dx * dx + dy * dy + dz * dz)
        if length < 1e-6:
            self.delete(ns, marker_id)
            return
        d = (dx / length, dy / length, dz / length)
        # Two unit vectors perpendicular to d (and to each other).
        ref = (0.0, 0.0, 1.0) if abs(d[2]) < 0.9 else (1.0, 0.0, 0.0)
        u = _unit(_cross(d, ref))
        v = _cross(d, u)
        h = width / 2.0
        offsets = [  # the prism's 4 corners around the axis, in order
            (h * (u[0] + v[0]), h * (u[1] + v[1]), h * (u[2] + v[2])),
            (h * (-u[0] + v[0]), h * (-u[1] + v[1]), h * (-u[2] + v[2])),
            (h * (-u[0] - v[0]), h * (-u[1] - v[1]), h * (-u[2] - v[2])),
            (h * (u[0] - v[0]), h * (u[1] - v[1]), h * (u[2] - v[2])),
        ]
        period = max(dash_m + gap_m, length / max_dashes)
        dash = period * dash_m / (dash_m + gap_m)
        tris: list[ENU] = []
        s0 = 0.0
        while s0 < length:
            s1 = min(s0 + dash, length)
            p0 = (a.x + d[0] * s0, a.y + d[1] * s0, a.z + d[2] * s0)
            p1 = (a.x + d[0] * s1, a.y + d[1] * s1, a.z + d[2] * s1)
            for k in range(4):
                o, q = offsets[k], offsets[(k + 1) % 4]
                c00 = ENU(p0[0] + o[0], p0[1] + o[1], p0[2] + o[2])
                c01 = ENU(p0[0] + q[0], p0[1] + q[1], p0[2] + q[2])
                c10 = ENU(p1[0] + o[0], p1[1] + o[1], p1[2] + o[2])
                c11 = ENU(p1[0] + q[0], p1[1] + q[1], p1[2] + q[2])
                tris += [c00, c10, c11, c00, c11, c01]
            s0 += period
        body = ", ".join(f"point: {_vec(p)}" for p in tris)
        self._send(
            f"action: ADD_MODIFY, type: TRIANGLE_LIST, ns: '{ns}', id: {marker_id}, "
            f"scale: {{x: 1, y: 1, z: 1}}, {_material(color, 'line')}, {body}"
        )

    def lines(
        self, ns: str, marker_id: int, segments: Sequence[tuple[ENU, ENU]], color: Color
    ) -> None:
        """Draw independent segments (one LINE_LIST); empty deletes the marker."""
        self._polyline(
            ns, marker_id, "LINE_LIST", [p for seg in segments for p in seg], color
        )

    def strip(
        self, ns: str, marker_id: int, points: Sequence[ENU], color: Color
    ) -> None:
        """Draw a connected polyline (LINE_STRIP); < 2 points deletes the marker."""
        self._polyline(ns, marker_id, "LINE_STRIP", points, color)

    def delete(self, ns: str, marker_id: int) -> None:
        """Delete one marker."""
        self._send(f"action: DELETE_MARKER, ns: '{ns}', id: {marker_id}")

    def clear(self, ns: str) -> None:
        """Delete every marker in namespace `ns`."""
        self._send(f"action: DELETE_ALL, ns: '{ns}'")

    def close(self) -> None:
        """Stop the bridge (it exits when its stdin closes)."""
        with self._lock:
            bridge, self._bridge = self._bridge, None
        if bridge is not None:
            if bridge.stdin is not None:
                try:
                    bridge.stdin.close()
                except OSError:
                    pass
            try:
                bridge.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                bridge.kill()
        if self._log is not None:
            self._log.close()
            self._log = None

    def __enter__(self) -> GazLiveMarkers:
        return self

    def __exit__(
        self,
        exc_type: type[BaseException] | None,
        exc: BaseException | None,
        tb: TracebackType | None,
    ) -> None:
        self.close()

    def _polyline(
        self,
        ns: str,
        marker_id: int,
        kind: MarkerType,
        points: Iterable[ENU],
        color: Color,
    ) -> None:
        pts = list(points)
        if len(pts) < 2:
            self.delete(ns, marker_id)
            return
        body = ", ".join(f"point: {_vec(p)}" for p in pts)
        self._send(
            f"action: ADD_MODIFY, type: {kind}, ns: '{ns}', id: {marker_id}, "
            f"{_material(color, 'line')}, {body}"
        )

    def _send(self, msg: str) -> None:
        with self._lock:
            if self._bridge is not None and self._bridge.stdin is not None:
                try:
                    self._bridge.stdin.write(msg + "\n")
                    self._bridge.stdin.flush()
                except (BrokenPipeError, OSError):
                    logging.warning("🖍️  Gazebo marker bridge exited; markers off")
                    self._bridge = None
                return
            self._fallback = [p for p in self._fallback if p.poll() is None]
            if len(self._fallback) >= self._max_fallback:
                return  # Gazebo CLI too slow: drop; the next redraw catches up
            self._fallback.append(
                subprocess.Popen(
                    ["gz", "marker", "-m", msg],
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                )
            )


class LiveOverlay(ABC):
    """
    A drawing that follows the run live: redrawn by a daemon thread.

    Every `1 / rate_hz` s (at least 2 s when only the slow `gz marker` fallback
    is available) the thread calls `_update`, which reads what it needs and
    redraws through `self._markers`. An error there is logged, never raised,
    so a drawing glitch cannot kill the run. Use as a context manager, or call
    `start()` and `stop()`; the last frame stays on screen while Gazebo is open.
    """

    LABEL = "Live"  # names the thread's warnings

    def __init__(self, rate_hz: float) -> None:
        self.rate_hz = rate_hz
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._markers: GazLiveMarkers | None = None

    @abstractmethod
    def _update(self) -> None:
        """Read the latest state and redraw (called from the drawing thread)."""

    def start(self) -> None:
        """Start drawing (in a daemon thread)."""
        if self._thread is not None:
            return
        self._markers = GazLiveMarkers()
        period = 1.0 / self.rate_hz
        if not self._markers.fast:
            period = max(period, 2.0)
        self._stop.clear()
        self._thread = threading.Thread(
            target=self._loop, args=(period,), name=type(self).__name__, daemon=True
        )
        self._thread.start()

    def stop(self) -> None:
        """Stop drawing; the last frame stays on screen while Gazebo is open."""
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=5.0)
            self._thread = None
        if self._markers is not None:
            self._markers.close()
            self._markers = None

    def __enter__(self) -> Self:
        self.start()
        return self

    def __exit__(
        self,
        exc_type: type[BaseException] | None,
        exc: BaseException | None,
        tb: TracebackType | None,
    ) -> None:
        self.stop()

    def _loop(self, period: float) -> None:
        while not self._stop.wait(period):
            try:
                self._update()
            except Exception as e:  # never kill the run over a drawing glitch
                logging.warning(f"🖍️  {self.LABEL} overlay error: {e}")


_CHI2_95_3D = 7.814727903251179
_IDENTITY_QUATERNION: Quaternion = (1.0, 0.0, 0.0, 0.0)


class LocalizationOverlay(LiveOverlay):
    """
    Draw live estimates for one GCS and all transmitters it localizes.

    Draws only what localization knows: the estimate, its uncertainty, the
    observer rays and the estimates' trail. A vehicle's true path is a
    `TraceOverlay` (`Gazebo(show_traces=...)`), the same for any vehicle.
    """

    NS = "rid_localization"
    LABEL = "Localization"
    _ESTIMATE, _EST_TRAIL, _CLAIM = 1, 2, 4
    _RAY0, _RANGE0 = 100, 200

    def __init__(
        self,
        oracle: Oracle,
        gcs: SimGCS,
        observers: Mapping[int, Color],
        *,
        tx_sysid: int | None = None,
        claimed: ENU | None = None,
        rate_hz: float = 4.0,
        trail_len: int = 400,
        estimate_radius_m: float = 1.2,
        min_radius_m: float = 0.3,
        max_radius_m: float = 30.0,
        ray_radius_m: float = 0.105,
        show_ranges: bool = False,
        stale_s: float = 3.0,
    ) -> None:
        super().__init__(rate_hz)
        self.oracle = oracle
        self.gcs = gcs
        self.estimates_path = gcs.rid_estimates_path
        self.tx_sysid = tx_sysid
        self.observers = dict(observers)
        self.claimed = claimed
        self.trail_len = trail_len
        self.estimate_radius_m = estimate_radius_m
        self.min_radius_m = min_radius_m
        self.max_radius_m = max_radius_m
        self.ray_radius_m = ray_radius_m
        self.show_ranges = show_ranges
        self.stale_s = stale_s
        self._est_trails: dict[int, deque[ENU]] = {}
        self._latest: dict[int, RIDEstimate] = {}
        self._latest_wall: dict[int, float] = {}
        self._offset = 0
        self._partial = ""

    def _update(self) -> None:
        self._read_new_estimates()
        self._draw()

    def _namespace(self, tx_sysid: int) -> str:
        return f"{self.NS}_{self.gcs.name}_{tx_sysid}"

    def _trail(self, trails: dict[int, deque[ENU]], tx_sysid: int) -> deque[ENU]:
        trail = trails.get(tx_sysid)
        if trail is None:
            trail = trails[tx_sysid] = deque(maxlen=self.trail_len)
        return trail

    def _read_new_estimates(self) -> None:
        """Tail the GCS's estimates log and keep the latest estimate per transmitter."""
        path = self.estimates_path
        if not path.exists():
            return
        if path.stat().st_size < self._offset:
            if self._markers is not None:
                for tx_sysid in self._latest:
                    self._markers.clear(self._namespace(tx_sysid))
            self._offset, self._partial = 0, ""
            self._est_trails.clear()
            self._latest.clear()
            self._latest_wall.clear()
        with path.open() as f:
            f.seek(self._offset)
            chunk = f.read()
            self._offset = f.tell()
        lines = (self._partial + chunk).split("\n")
        self._partial = lines.pop()
        for line in lines:
            if not line.strip():
                continue
            est = RIDEstimate.from_dict(json.loads(line))
            if self.tx_sysid is not None and est.tx_sysid != self.tx_sysid:
                continue
            self._latest[est.tx_sysid] = est
            self._latest_wall[est.tx_sysid] = time.monotonic()
            self._trail(self._est_trails, est.tx_sysid).append(est.enu)

    def _draw(self) -> None:
        if self._markers is None:
            return
        observer_positions = {
            sysid: self.oracle.true_position(sysid) for sysid in self.observers
        }
        for tx_sysid, est in self._latest.items():
            self._draw_transmitter(tx_sysid, est, observer_positions)

    def _draw_transmitter(
        self,
        tx_sysid: int,
        est: RIDEstimate,
        observer_positions: Mapping[int, ENU | None],
    ) -> None:
        markers = self._markers
        if markers is None:
            return
        ns = self._namespace(tx_sysid)
        markers.strip(
            ns, self._EST_TRAIL, list(self._est_trails.get(tx_sysid, ())), Color.WHITE
        )

        fresh = time.monotonic() - self._latest_wall[tx_sysid] <= self.stale_s
        if not fresh:
            self._delete_estimate_markers(ns)
            return

        semi_axes, orientation = self._uncertainty_ellipsoid(est)
        markers.ellipsoid(
            ns,
            self._ESTIMATE,
            est.enu,
            semi_axes,
            orientation,
            Color.WHITE,
        )
        if self.claimed is not None and self.tx_sysid == tx_sysid:
            self._ray(ns, self._CLAIM, self.claimed, est.enu, Color.BLACK, 0.5)

        for i, (sysid, color) in enumerate(self.observers.items()):
            observer = observer_positions[sysid]
            if observer is None:
                markers.delete(ns, self._RAY0 + i)
                markers.delete(ns, self._RANGE0 + i)
                continue
            self._ray(ns, self._RAY0 + i, observer, est.enu, color)
            if self.show_ranges:
                markers.sphere(
                    ns,
                    self._RANGE0 + i,
                    observer,
                    color,
                    ENU.distance(observer, est.enu),
                    transparent=True,
                )

    def _delete_estimate_markers(self, ns: str) -> None:
        markers = self._markers
        if markers is None:
            return
        markers.delete(ns, self._ESTIMATE)
        markers.delete(ns, self._CLAIM)
        for i in range(len(self.observers)):
            markers.delete(ns, self._RAY0 + i)
            markers.delete(ns, self._RANGE0 + i)

    def _uncertainty_ellipsoid(self, est: RIDEstimate) -> tuple[Vec3, Quaternion]:
        covariance = est.position_covariance_m2
        if covariance is None:
            std = est.std_m
            radius = self.estimate_radius_m
            if std is not None and math.isfinite(std):
                radius = math.sqrt(_CHI2_95_3D / 3.0) * max(std, 0.0)
            radius = min(max(radius, self.min_radius_m), self.max_radius_m)
            return (radius, radius, radius), _IDENTITY_QUATERNION

        cov = np.asarray(covariance, dtype=np.float64)
        cov = 0.5 * (cov + cov.T)
        try:
            values, vectors = np.linalg.eigh(cov)
        except np.linalg.LinAlgError:
            radius = min(
                max(self.estimate_radius_m, self.min_radius_m), self.max_radius_m
            )
            return (radius, radius, radius), _IDENTITY_QUATERNION
        if not np.all(np.isfinite(values)) or float(values[-1]) < 0.0:
            radius = min(
                max(self.estimate_radius_m, self.min_radius_m), self.max_radius_m
            )
            return (radius, radius, radius), _IDENTITY_QUATERNION

        axes = np.sqrt(_CHI2_95_3D * np.maximum(values, 0.0))
        axes = np.clip(axes, self.min_radius_m, self.max_radius_m)
        if np.linalg.det(vectors) < 0.0:
            vectors[:, -1] *= -1.0
        return (
            (float(axes[0]), float(axes[1]), float(axes[2])),
            _rotation_quaternion(vectors),
        )

    def _ray(
        self,
        ns: str,
        marker_id: int,
        a: ENU,
        b: ENU,
        color: Color,
        thickness: float = 1.0,
    ) -> None:
        """Draw one dashed or solid observer-to-estimate line."""
        markers = self._markers
        if markers is None:
            return
        width = 2.0 * self.ray_radius_m * thickness
        markers.dashed(ns, marker_id, a, b, color, width)


class TraceOverlay(LiveOverlay):
    """
    Draw each chosen vehicle's flown path live, as a line in its own color.

    The path is the Oracle's ground truth (`Oracle.true_position`), so a vehicle
    spoofing its Remote ID is still traced where it really flies. A point is
    kept only once the vehicle has moved `min_step_m` from the last one, so a
    hovering vehicle adds nothing; past `max_points` the oldest points drop.
    """

    NS = "trace"
    LABEL = "Trace"

    def __init__(
        self,
        oracle: Oracle,
        sysids: Iterable[int],
        *,
        rate_hz: float = 4.0,
        min_step_m: float = 0.5,
        max_points: int = 2000,
    ) -> None:
        super().__init__(rate_hz)
        self.oracle = oracle
        self.sysids = list(dict.fromkeys(sysids))
        self.min_step_m = min_step_m
        self.max_points = max_points
        self._trails: dict[int, deque[ENU]] = {
            sysid: deque(maxlen=max_points) for sysid in self.sysids
        }

    def _update(self) -> None:
        self._sample()
        self._draw()

    def _sample(self) -> None:
        """Append each vehicle's current true position if it moved enough."""
        for sysid, trail in self._trails.items():
            pos = self.oracle.true_position(sysid)
            if pos is None:
                continue
            if not trail or ENU.distance(trail[-1], pos) >= self.min_step_m:
                trail.append(pos)

    def _draw(self) -> None:
        markers = self._markers
        if markers is None:
            return
        for sysid, trail in self._trails.items():
            vehicle = self.oracle.vehicles.get(sysid)
            color = vehicle.color if vehicle is not None else Color.WHITE
            markers.strip(f"{self.NS}_{sysid}", 0, list(trail), color)
