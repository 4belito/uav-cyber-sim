from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass
class LocalizationResult:
    """
    Localization history produced by an estimator.
    """

    time: np.ndarray

    estimated_positions: np.ndarray

    valid: np.ndarray

    rank: np.ndarray

    condition_number: np.ndarray

    estimated_ranges: dict[str, np.ndarray]

    method: str = "unknown"