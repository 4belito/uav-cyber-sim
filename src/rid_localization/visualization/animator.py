from __future__ import annotations

from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from matplotlib.animation import FuncAnimation

from rid_localization.core.simulation import SimulationResult


class ScenarioAnimator:

    def __init__(
        self,
        result: SimulationResult,
        trail_length: int = 100,
    ):
        self.result = result
        self.trail_length = int(trail_length)

        if self.trail_length < 1:
            raise ValueError(
                "trail_length must be at least 1"
            )

        self._animation = None
        self._figure = None

    def _calculate_limits(self):

        arrays = [
            self.result.spoofer_positions,
            *self.result.observer_positions.values(),
        ]

        all_positions = np.vstack(arrays)

        minimum = all_positions.min(axis=0)
        maximum = all_positions.max(axis=0)

        center = 0.5 * (
            minimum + maximum
        )

        span = np.max(
            maximum - minimum
        )

        if span < 1.0:
            span = 1.0

        half_span = 0.60 * span

        return (
            center - half_span,
            center + half_span,
        )

    def create(
        self,
        interval_ms: float | None = None,
    ):
        """
        Create the Matplotlib animation.

        This does not display or save the animation.
        """

        # ------------------------------------------------------
        # Figure
        # ------------------------------------------------------

        fig = plt.figure(
            figsize=(12.8, 7.2)
        )

        ax = fig.add_subplot(
            111,
            projection="3d",
        )

        lower, upper = (
            self._calculate_limits()
        )

        ax.set_xlim(
            lower[0],
            upper[0],
        )

        ax.set_ylim(
            lower[1],
            upper[1],
        )

        ax.set_zlim(
            max(0.0, lower[2]),
            upper[2],
        )

        ax.set_xlabel(
            "East x [m]"
        )

        ax.set_ylabel(
            "North y [m]"
        )

        ax.set_zlabel(
            "Altitude z [m]"
        )

        ax.set_title(
            "Remote ID Spoofer Localization Scenario"
        )

        # ------------------------------------------------------
        # Spoofer
        # ------------------------------------------------------

        spoofer_point, = ax.plot(
            [],
            [],
            [],
            marker="x",
            markersize=10,
            linestyle="None",
            label="Spoofer",
        )

        spoofer_trail, = ax.plot(
            [],
            [],
            [],
            linewidth=2.0,
        )

        # ------------------------------------------------------
        # Observers
        # ------------------------------------------------------

        observer_points = {}
        observer_trails = {}

        for observer_id in (
            self.result.observer_positions
        ):

            point, = ax.plot(
                [],
                [],
                [],
                marker="^",
                markersize=8,
                linestyle="None",
                label=observer_id,
            )

            trail, = ax.plot(
                [],
                [],
                [],
                linewidth=1.5,
            )

            observer_points[
                observer_id
            ] = point

            observer_trails[
                observer_id
            ] = trail

        # ------------------------------------------------------
        # Time annotation
        # ------------------------------------------------------

        time_text = ax.text2D(
            0.02,
            0.95,
            "",
            transform=ax.transAxes,
        )

        ax.legend(
            loc="upper right"
        )

        # ------------------------------------------------------
        # Artist helpers
        # ------------------------------------------------------

        def set_point(
            artist,
            position,
        ):

            artist.set_data(
                [position[0]],
                [position[1]],
            )

            artist.set_3d_properties(
                [position[2]]
            )

        def set_trail(
            artist,
            positions,
        ):

            artist.set_data(
                positions[:, 0],
                positions[:, 1],
            )

            artist.set_3d_properties(
                positions[:, 2]
            )

        # ------------------------------------------------------
        # Frame update
        # ------------------------------------------------------

        def update(frame):

            start = max(
                0,
                frame - self.trail_length,
            )

            # Spoofer
            spoofer_position = (
                self.result
                .spoofer_positions[
                    frame
                ]
            )

            set_point(
                spoofer_point,
                spoofer_position,
            )

            set_trail(
                spoofer_trail,
                self.result
                .spoofer_positions[
                    start:frame + 1
                ],
            )

            # Observers
            for (
                observer_id,
                positions
            ) in (
                self.result
                .observer_positions
                .items()
            ):

                set_point(
                    observer_points[
                        observer_id
                    ],
                    positions[frame],
                )

                set_trail(
                    observer_trails[
                        observer_id
                    ],
                    positions[
                        start:frame + 1
                    ],
                )

            time_text.set_text(
                f"t = "
                f"{self.result.time[frame]:.1f} s"
            )

            return [
                spoofer_point,
                spoofer_trail,
                time_text,
                *observer_points.values(),
                *observer_trails.values(),
            ]

        # ------------------------------------------------------
        # Animation timing
        # ------------------------------------------------------

        if interval_ms is None:

            if len(self.result.time) > 1:

                simulation_dt = (
                    self.result.time[1]
                    - self.result.time[0]
                )

                interval_ms = (
                    simulation_dt
                    * 1000.0
                )

            else:

                interval_ms = 100.0

        animation = FuncAnimation(
            fig,
            update,
            frames=len(
                self.result.time
            ),
            interval=interval_ms,
            blit=False,
            repeat=True,
        )

        self._figure = fig
        self._animation = animation

        fig.tight_layout()

        return animation

    def save(
        self,
        path: str | Path,
        fps: int = 30,
        dpi: int = 150,
    ):
        """
        Save the created animation as MP4.

        create() must be called first.

        FFmpeg must be installed.
        """

        if self._animation is None:
            raise RuntimeError(
                "Animation has not been created. "
                "Call create() before save()."
            )

        path = Path(path)

        path.parent.mkdir(
            parents=True,
            exist_ok=True,
        )

        self._animation.save(
            path,
            writer="ffmpeg",
            fps=fps,
            dpi=dpi,
        )

        print(
            f"Saved animation: {path}"
        )

    def show(self):
        """
        Display the created animation.

        If create() has not already been called,
        it will be created automatically.
        """

        if self._animation is None:
            self.create()

        plt.show()