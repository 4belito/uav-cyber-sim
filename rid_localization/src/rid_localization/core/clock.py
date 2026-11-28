from __future__ import annotations


class SimulationClock:
    """
    Fixed-step simulation clock.
    """

    def __init__(
        self,
        duration: float,
        dt: float,
    ):
        self.duration = float(duration)
        self.dt = float(dt)

        if self.duration <= 0:
            raise ValueError(
                "duration must be positive"
            )

        if self.dt <= 0:
            raise ValueError(
                "dt must be positive"
            )

        self.reset()

    def reset(self):
        self.time = 0.0
        self.step_index = 0

    @property
    def running(self) -> bool:
        return self.time <= self.duration + 1e-12

    def step(self):
        self.step_index += 1
        self.time = self.step_index * self.dt