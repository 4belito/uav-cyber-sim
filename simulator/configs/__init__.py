"""Configusration for the simulator module."""

from __future__ import annotations

import argparse

from .gcs import GCSConfig, GCSVehicleConfig
from .logic import LogicConfig

__all__ = [
    "GCSVehicleConfig",
    "GCSConfig",
    "LogicConfig",
    "parse_config_args",
]


def parse_config_args(description: str, config_example: str) -> tuple[str, int]:
    """
    Parse the command line the Simulator gives config-driven processes (GCS, Logic).

    `--config-path` (required) points at the process's JSON config, e.g.
    `config_example`; `--verbose` defaults to 1 (0=silent, 1=normal, 2=debug).
    """
    parser = argparse.ArgumentParser(description=description)
    parser.add_argument(
        "--config-path",
        type=str,
        required=True,
        help=f"Path to the configuration file (e.g. {config_example})",
    )
    parser.add_argument(
        "--verbose",
        type=int,
        default=1,
        help="Verbosity level (0=silent, 1=normal, 2=debug)",
    )
    args = parser.parse_args()
    return args.config_path, args.verbose
