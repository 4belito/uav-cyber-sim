from __future__ import annotations


def make_uniform_observers(
    num_observers: int,
    speed_mps: float = 10.0,
):

    observers = []

    altitudes = [
        60.0,
        100.0,
        140.0,
    ]

    for i in range(
        num_observers
    ):

        angle = (
            360.0
            * i
            / max(
                num_observers,
                1,
            )
        )

        observers.append({
            "id": f"UAV_{i + 1}",

            "trajectory": {
                "type": "circular",

                "center_m": [
                    0.0,
                    0.0,
                    altitudes[
                        i
                        % len(
                            altitudes
                        )
                    ],
                ],

                "radius_m": 180.0,

                "speed_mps":
                    float(
                        speed_mps
                    ),

                "initial_angle_deg":
                    angle,

                "clockwise":
                    bool(
                        i % 2
                    ),
            },
        })

    return observers


def apply_geometry(
    config: dict,
    geometry: str,
):

    if geometry == "good":

        config["observers"] = (
            make_uniform_observers(
                3,
                10.0,
            )
        )

    elif geometry == "same_side":

        angles = [
            -20.0,
            0.0,
            20.0,
        ]

        config["observers"] = []

        for i, angle in enumerate(
            angles
        ):

            config["observers"].append({
                "id": f"UAV_{i + 1}",

                "trajectory": {
                    "type": "circular",
                    "center_m": [
                        0.0,
                        0.0,
                        100.0,
                    ],
                    "radius_m": 180.0,
                    "speed_mps": 10.0,
                    "initial_angle_deg":
                        angle,
                    "clockwise": False,
                },
            })

    elif geometry == "clustered":

        angles = [
            0.0,
            8.0,
            16.0,
        ]

        config["observers"] = []

        for i, angle in enumerate(
            angles
        ):

            config["observers"].append({
                "id": f"UAV_{i + 1}",

                "trajectory": {
                    "type": "circular",
                    "center_m": [
                        0.0,
                        0.0,
                        100.0,
                    ],
                    "radius_m":
                        175.0
                        + 5.0 * i,
                    "speed_mps": 10.0,
                    "initial_angle_deg":
                        angle,
                    "clockwise": False,
                },
            })

    elif geometry == "linear_baseline":

        positions = [
            [-180.0, 0.0, 60.0],
            [0.0, 0.0, 100.0],
            [180.0, 0.0, 140.0],
        ]

        config["observers"] = []

        for i, position in enumerate(
            positions
        ):

            config["observers"].append({
                "id": f"UAV_{i + 1}",

                "trajectory": {
                    "type": "stationary",
                    "position_m":
                        position,
                },
            })

    else:

        raise ValueError(
            f"Unknown Doppler geometry: "
            f"{geometry}"
        )