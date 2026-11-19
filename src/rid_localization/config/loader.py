from __future__ import annotations

from pathlib import Path
from typing import Any

import yaml


def load_config(path: str | Path) -> dict[str, Any]:
    """
    Load a YAML configuration file.

    Parameters
    ----------
    path:
        Path to YAML configuration file.

    Returns
    -------
    dict
        Parsed configuration.
    """

    path = Path(path)

    if not path.exists():
        raise FileNotFoundError(
            f"Configuration file does not exist: {path}"
        )

    if path.suffix.lower() not in {".yaml", ".yml"}:
        raise ValueError(
            f"Expected a YAML file, got: {path}"
        )

    with path.open("r", encoding="utf-8") as file:
        config = yaml.safe_load(file)

    if config is None:
        raise ValueError(
            f"Configuration file is empty: {path}"
        )

    if not isinstance(config, dict):
        raise ValueError(
            "Top-level YAML configuration must be a mapping."
        )

    return config