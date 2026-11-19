from __future__ import annotations

from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np


# ==============================================================
# Paths
# ==============================================================

PROJECT_ROOT = (
    Path(__file__)
    .resolve()
    .parents[1]
)

RESULTS_ROOT = (
    PROJECT_ROOT
    / "results"
)


# ==============================================================
# PowerPoint figure configuration
# ==============================================================

FIGURE_SIZE = (
    5.8,
    4.0,
)

SAVE_DPI = 300


# ==============================================================
# Global style
# ==============================================================

def configure_style():

    plt.rcParams.update({

        "figure.figsize":
            FIGURE_SIZE,

        "font.size":
            9,

        "axes.titlesize":
            12,

        "axes.labelsize":
            9,

        "xtick.labelsize":
            8,

        "ytick.labelsize":
            8,

        "legend.fontsize":
            8,

        "lines.linewidth":
            1.6,

        "lines.markersize":
            6,

        "figure.dpi":
            120,

        "savefig.dpi":
            SAVE_DPI,

        "savefig.bbox":
            "tight",

        "savefig.pad_inches":
            0.05,
    })


# ==============================================================
# Save helper
# ==============================================================

def save_figure(
    fig,
    output_dir: Path,
    filename: str,
):

    output_dir.mkdir(
        parents=True,
        exist_ok=True,
    )

    png_path = (
        output_dir
        / f"{filename}.png"
    )

    pdf_path = (
        output_dir
        / f"{filename}.pdf"
    )

    fig.savefig(
        png_path,
        dpi=SAVE_DPI,
        bbox_inches="tight",
        pad_inches=0.05,
    )

    fig.savefig(
        pdf_path,
        bbox_inches="tight",
        pad_inches=0.05,
    )

    print(
        f"Saved: {png_path}"
    )

    print(
        f"Saved: {pdf_path}"
    )

    plt.close(
        fig
    )


# ==============================================================
# Geometry helper
# ==============================================================

def point_on_circle(
    radius_m: float,
    angle_deg: float,
    altitude_m: float,
):

    angle = np.deg2rad(
        angle_deg
    )

    return np.array([
        radius_m
        * np.cos(angle),

        radius_m
        * np.sin(angle),

        altitude_m,
    ])


# ==============================================================
# Generic 3-D geometry plot
# ==============================================================

def plot_geometry(
    observer_positions,
    spoofer_position,
    title,
    output_dir,
    filename,
    observer_velocities=None,
    show_los=True,
):

    observer_positions = np.asarray(
        observer_positions,
        dtype=float,
    )

    spoofer_position = np.asarray(
        spoofer_position,
        dtype=float,
    )

    fig = plt.figure(
        figsize=FIGURE_SIZE
    )

    ax = fig.add_subplot(
        111,
        projection="3d",
    )

    # ----------------------------------------------------------
    # Observer UAVs
    # ----------------------------------------------------------

    ax.scatter(
        observer_positions[:, 0],
        observer_positions[:, 1],
        observer_positions[:, 2],
        s=55,
        marker="^",
        label="Observers",
    )

    # ----------------------------------------------------------
    # Spoofer
    # ----------------------------------------------------------

    ax.scatter(
        [spoofer_position[0]],
        [spoofer_position[1]],
        [spoofer_position[2]],
        s=70,
        marker="*",
        label="Spoofer",
    )

    # ----------------------------------------------------------
    # Observer labels
    # ----------------------------------------------------------

    for index, position in enumerate(
        observer_positions
    ):

        ax.text(
            position[0],
            position[1],
            position[2] + 5.0,
            f"U{index + 1}",
            fontsize=7.5,
        )

    # ----------------------------------------------------------
    # Line-of-sight indicators
    # ----------------------------------------------------------

    if show_los:

        for position in (
            observer_positions
        ):

            ax.plot(
                [
                    position[0],
                    spoofer_position[0],
                ],
                [
                    position[1],
                    spoofer_position[1],
                ],
                [
                    position[2],
                    spoofer_position[2],
                ],
                linestyle="--",
                linewidth=0.9,
                alpha=0.5,
            )

    # ----------------------------------------------------------
    # Optional velocity vectors
    #
    # Particularly useful for Doppler.
    # ----------------------------------------------------------

    if (
        observer_velocities
        is not None
    ):

        observer_velocities = (
            np.asarray(
                observer_velocities,
                dtype=float,
            )
        )

        ax.quiver(
            observer_positions[:, 0],
            observer_positions[:, 1],
            observer_positions[:, 2],

            observer_velocities[:, 0],
            observer_velocities[:, 1],
            observer_velocities[:, 2],

            length=4.0,
            normalize=True,
            arrow_length_ratio=0.25,
        )

    # ----------------------------------------------------------
    # Labels
    # ----------------------------------------------------------

    ax.set_title(
        title,
        pad=8,
    )

    ax.set_xlabel(
        "x [m]",
        labelpad=3,
    )

    ax.set_ylabel(
        "y [m]",
        labelpad=3,
    )

    ax.set_zlabel(
        "z [m]",
        labelpad=3,
    )

    # ----------------------------------------------------------
    # Common viewing region
    # ----------------------------------------------------------

    ax.set_xlim(
        -230,
        230,
    )

    ax.set_ylim(
        -230,
        230,
    )

    ax.set_zlim(
        0,
        180,
    )

    ax.view_init(
        elev=24,
        azim=-55,
    )

    # ----------------------------------------------------------
    # Keep visual scale reasonably consistent
    # ----------------------------------------------------------

    try:

        ax.set_box_aspect(
            (
                1.0,
                1.0,
                0.55,
            )
        )

    except AttributeError:

        pass

    ax.legend(
        loc="upper right",
        frameon=False,
    )

    fig.tight_layout(
        pad=0.6
    )

    save_figure(
        fig,
        output_dir,
        filename,
    )


# ==============================================================
# RSSI geometries
# ==============================================================

def generate_rssi_geometries():

    print()
    print(
        "Generating RSSI geometries..."
    )

    output_dir = (
        RESULTS_ROOT
        / "rssi"
        / "geometry"
        / "figures"
        / "configurations"
    )

    spoofer = np.array([
        0.0,
        0.0,
        90.0,
    ])

    # ----------------------------------------------------------
    # 1. Good 3-D geometry
    #
    # Wide horizontal separation + altitude diversity.
    # ----------------------------------------------------------

    good_3d = np.array([
        point_on_circle(
            180,
            0,
            60,
        ),

        point_on_circle(
            180,
            90,
            120,
        ),

        point_on_circle(
            180,
            180,
            150,
        ),

        point_on_circle(
            180,
            270,
            80,
        ),
    ])

    plot_geometry(
        observer_positions=good_3d,
        spoofer_position=spoofer,
        title="Good 3-D Geometry",
        output_dir=output_dir,
        filename="geometry_good_3d",
    )

    # ----------------------------------------------------------
    # 2. Same-altitude geometry
    #
    # Good horizontal spread, little/no vertical diversity.
    # ----------------------------------------------------------

    same_altitude = np.array([
        point_on_circle(
            180,
            0,
            100,
        ),

        point_on_circle(
            180,
            90,
            100,
        ),

        point_on_circle(
            180,
            180,
            100,
        ),

        point_on_circle(
            180,
            270,
            100,
        ),
    ])

    plot_geometry(
        observer_positions=same_altitude,
        spoofer_position=spoofer,
        title="Same-Altitude Geometry",
        output_dir=output_dir,
        filename="geometry_same_altitude",
    )

    # ----------------------------------------------------------
    # 3. Clustered geometry
    #
    # Observers occupy similar directions relative to target.
    # ----------------------------------------------------------

    clustered = np.array([
        point_on_circle(
            170,
            0,
            80,
        ),

        point_on_circle(
            175,
            10,
            100,
        ),

        point_on_circle(
            180,
            20,
            120,
        ),

        point_on_circle(
            185,
            30,
            140,
        ),
    ])

    plot_geometry(
        observer_positions=clustered,
        spoofer_position=spoofer,
        title="Clustered Geometry",
        output_dir=output_dir,
        filename="geometry_clustered",
    )

    # ----------------------------------------------------------
    # 4. Near-collinear / linear geometry
    # ----------------------------------------------------------

    linear = np.array([
        [-180.0, 0.0, 60.0],
        [-60.0, 2.0, 90.0],
        [60.0, -2.0, 120.0],
        [180.0, 0.0, 150.0],
    ])

    plot_geometry(
        observer_positions=linear,
        spoofer_position=spoofer,
        title="Near-Linear Geometry",
        output_dir=output_dir,
        filename="geometry_near_collinear",
    )


# ==============================================================
# AoA geometries
# ==============================================================

def generate_aoa_geometries():

    print()
    print(
        "Generating AoA geometries..."
    )

    output_dir = (
        RESULTS_ROOT
        / "aoa"
        / "geometry"
        / "figures"
        / "configurations"
    )

    # Current AoA experiment keeps observers below the
    # transmitter because our planar-array estimator assumes
    # the transmitter lies in the +z array half-space.

    spoofer = np.array([
        0.0,
        0.0,
        90.0,
    ])

    # ----------------------------------------------------------
    # 1. Distributed / good geometry
    # ----------------------------------------------------------

    distributed = np.array([
        point_on_circle(
            180,
            0,
            40,
        ),

        point_on_circle(
            180,
            120,
            40,
        ),

        point_on_circle(
            180,
            240,
            40,
        ),
    ])

    plot_geometry(
        observer_positions=distributed,
        spoofer_position=spoofer,
        title="Distributed AoA Geometry",
        output_dir=output_dir,
        filename="geometry_good",
    )

    # ----------------------------------------------------------
    # 2. Same-side geometry
    # ----------------------------------------------------------

    same_side = np.array([
        point_on_circle(
            180,
            -30,
            40,
        ),

        point_on_circle(
            180,
            0,
            40,
        ),

        point_on_circle(
            180,
            30,
            40,
        ),
    ])

    plot_geometry(
        observer_positions=same_side,
        spoofer_position=spoofer,
        title="Same-Side AoA Geometry",
        output_dir=output_dir,
        filename="geometry_same_side",
    )

    # ----------------------------------------------------------
    # 3. Clustered geometry
    # ----------------------------------------------------------

    clustered = np.array([
        point_on_circle(
            170,
            0,
            40,
        ),

        point_on_circle(
            180,
            10,
            40,
        ),

        point_on_circle(
            190,
            20,
            40,
        ),
    ])

    plot_geometry(
        observer_positions=clustered,
        spoofer_position=spoofer,
        title="Clustered AoA Geometry",
        output_dir=output_dir,
        filename="geometry_clustered",
    )

    # ----------------------------------------------------------
    # 4. Linear baseline
    # ----------------------------------------------------------

    linear = np.array([
        [-180.0, 0.0, 40.0],
        [0.0, 2.0, 40.0],
        [180.0, -2.0, 40.0],
    ])

    plot_geometry(
        observer_positions=linear,
        spoofer_position=spoofer,
        title="Linear AoA Baseline",
        output_dir=output_dir,
        filename="geometry_linear_baseline",
    )


# ==============================================================
# Doppler geometry helpers
# ==============================================================

def tangent_velocity(
    angle_deg,
    speed_mps,
    clockwise=False,
):

    theta = np.deg2rad(
        angle_deg
    )

    direction = (
        -1.0
        if clockwise
        else 1.0
    )

    return np.array([
        (
            -direction
            * speed_mps
            * np.sin(theta)
        ),
        (
            direction
            * speed_mps
            * np.cos(theta)
        ),
        0.0,
    ])


# ==============================================================
# Doppler geometries
# ==============================================================

def generate_doppler_geometries():

    print()
    print(
        "Generating Doppler geometries..."
    )

    output_dir = (
        RESULTS_ROOT
        / "doppler"
        / "geometry"
        / "figures"
        / "configurations"
    )

    spoofer = np.array([
        0.0,
        0.0,
        90.0,
    ])

    # ----------------------------------------------------------
    # IMPORTANT
    #
    # For Doppler we show velocity arrows because geometry alone
    # does not determine the measurement:
    #
    # f_D depends on both LOS direction and relative velocity.
    # ----------------------------------------------------------

    # ----------------------------------------------------------
    # 1. Distributed 3-D
    # ----------------------------------------------------------

    angles = [
        0.0,
        120.0,
        240.0,
    ]

    altitudes = [
        60.0,
        100.0,
        140.0,
    ]

    clockwise = [
        False,
        True,
        False,
    ]

    distributed = np.asarray([
        point_on_circle(
            180,
            angle,
            altitude,
        )
        for angle, altitude
        in zip(
            angles,
            altitudes,
        )
    ])

    distributed_velocity = (
        np.asarray([
            tangent_velocity(
                angle,
                10.0,
                cw,
            )
            for angle, cw
            in zip(
                angles,
                clockwise,
            )
        ])
    )

    plot_geometry(
        observer_positions=distributed,
        spoofer_position=spoofer,
        title="Distributed Doppler Geometry",
        output_dir=output_dir,
        filename="geometry_distributed_3d",
        observer_velocities=(
            distributed_velocity
        ),
    )

    # ----------------------------------------------------------
    # 2. Same-side
    # ----------------------------------------------------------

    angles = [
        -20.0,
        0.0,
        20.0,
    ]

    same_side = np.asarray([
        point_on_circle(
            180,
            angle,
            100,
        )
        for angle
        in angles
    ])

    same_side_velocity = (
        np.asarray([
            tangent_velocity(
                angle,
                10.0,
                False,
            )
            for angle
            in angles
        ])
    )

    plot_geometry(
        observer_positions=same_side,
        spoofer_position=spoofer,
        title="Same-Side Doppler Geometry",
        output_dir=output_dir,
        filename="geometry_same_side",
        observer_velocities=(
            same_side_velocity
        ),
    )

    # ----------------------------------------------------------
    # 3. Clustered
    # ----------------------------------------------------------

    angles = [
        0.0,
        8.0,
        16.0,
    ]

    radii = [
        175.0,
        180.0,
        185.0,
    ]

    clustered = np.asarray([
        point_on_circle(
            radius,
            angle,
            100,
        )
        for radius, angle
        in zip(
            radii,
            angles,
        )
    ])

    clustered_velocity = (
        np.asarray([
            tangent_velocity(
                angle,
                10.0,
                False,
            )
            for angle
            in angles
        ])
    )

    plot_geometry(
        observer_positions=clustered,
        spoofer_position=spoofer,
        title="Clustered Doppler Geometry",
        output_dir=output_dir,
        filename="geometry_clustered",
        observer_velocities=(
            clustered_velocity
        ),
    )

    # ----------------------------------------------------------
    # 4. Linear formation
    #
    # NOTE:
    # This visualization uses moving observers so that the
    # geometry figure itself does not imply that "linear"
    # necessarily means stationary.
    # ----------------------------------------------------------

    linear = np.array([
        [-180.0, 0.0, 60.0],
        [0.0, 0.0, 100.0],
        [180.0, 0.0, 140.0],
    ])

    linear_velocity = np.array([
        [0.0, 10.0, 0.0],
        [0.0, 10.0, 0.0],
        [0.0, 10.0, 0.0],
    ])

    plot_geometry(
        observer_positions=linear,
        spoofer_position=spoofer,
        title="Linear Doppler Formation",
        output_dir=output_dir,
        filename="geometry_linear",
        observer_velocities=(
            linear_velocity
        ),
    )


# ==============================================================
# Main
# ==============================================================

def main():

    configure_style()

    print()
    print("=" * 76)
    print(
        "GENERATING OBSERVER-GEOMETRY FIGURES"
    )
    print("=" * 76)

    generate_rssi_geometries()

    generate_aoa_geometries()

    generate_doppler_geometries()

    print()
    print("=" * 76)
    print(
        "Observer-geometry figures complete."
    )
    print("=" * 76)


if __name__ == "__main__":
    main()