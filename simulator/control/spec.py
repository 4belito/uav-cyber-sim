"""
Config side of GCS controllers: `ControllerSpec`.

A spec is what a notebook adds to a GCS (`SimGCS.add`). It is serialized into
the GCS config JSON tagged with its `KIND` and rebuilt in the GCS process by
`ControllerSpec.build`, which then `make`s the runtime `Controller` — the same
registry pattern as `Trigger` and `MITMStrategy`.

To add a controller: subclass `ControllerSpec` with a `KIND`, `to_dict` /
`from_dict`, `check` and `make`, and register its module in `_BUILTIN_MODULES`
(so the GCS process imports it before rebuilding).
"""

from __future__ import annotations

import importlib
from abc import ABC, abstractmethod
from typing import TYPE_CHECKING, Any, ClassVar, Self

if TYPE_CHECKING:
    from collections.abc import Mapping

    from simulator.control.base import Controller, GCSContext
    from simulator.entities.simgcs import SimGCS

# Modules defining the built-in specs, imported before `build` looks one up.
_BUILTIN_MODULES = (
    "simulator.control.intervention",
    "simulator.localization.config",
    "simulator.localization.game.observer",
)


class ControllerSpec(ABC):
    """A serializable description of a GCS controller (see the module docstring)."""

    KIND: ClassVar[str]
    _REGISTRY: ClassVar[dict[str, type[ControllerSpec]]] = {}

    def __init_subclass__(cls, **kwargs: Any) -> None:
        super().__init_subclass__(**kwargs)
        kind = cls.__dict__.get("KIND")
        if kind is not None:
            ControllerSpec._REGISTRY[kind] = cls

    @abstractmethod
    def to_dict(self) -> dict[str, Any]:
        """Serialize for the GCS config JSON, tagged with `"kind": KIND`."""

    @classmethod
    @abstractmethod
    def from_dict(cls, data: Mapping[str, Any]) -> Self:
        """Rebuild from the mapping `to_dict` produced."""

    def check(self, gcs: SimGCS) -> None:  # noqa: B027 — optional hook
        """Raise `ValueError` if `gcs` can't run this (called at launch)."""

    def involves(self, sysid: int) -> bool:
        """Return whether this spec is bound to vehicle `sysid` (dropped with it)."""
        return False

    @abstractmethod
    def make(self, ctx: GCSContext) -> Controller:
        """Build the runtime controller in the GCS process."""

    @staticmethod
    def build(data: Mapping[str, Any]) -> ControllerSpec:
        """Rebuild whichever spec a serialized `{"kind": ...}` mapping names."""
        for module in _BUILTIN_MODULES:
            importlib.import_module(module)
        kind = data["kind"]
        spec_cls = ControllerSpec._REGISTRY.get(kind)
        if spec_cls is None:
            raise ValueError(
                f"Unknown controller kind {kind!r}; "
                f"expected one of {sorted(ControllerSpec._REGISTRY)}"
            )
        return spec_cls.from_dict(data)
