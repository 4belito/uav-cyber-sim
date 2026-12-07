"""Tests for clock-stepped game replanning."""

from __future__ import annotations

import unittest

from simulator.helpers.coordinates import ENU
from simulator.localization.game.model import joint_state
from simulator.localization.game.player import GamePlayer, PathHolder, Snapshot
from simulator.localization.game.policy import Case, GameSettings


class ClockedGamePlayerTests(unittest.TestCase):
    """The game planner should publish paths on the caller's simulation time."""

    def test_step_replans_at_sim_time_deadlines(self) -> None:
        """A re-plan is published only when its simulation-time deadline is due."""
        clock = [1.0]
        holder = PathHolder()

        def snapshot() -> Snapshot:
            return (
                joint_state(
                    [(ENU(0.0, 0.0, 20.0), ENU(1.0, 0.0, 0.0))],
                    (ENU(100.0, 0.0, 20.0), ENU(1.0, 1.0, 0.0)),
                ),
                clock.copy(),
                None,
            )

        player = GamePlayer(
            "spoofer",
            Case.RANDOM_RANDOM,
            1,
            GameSettings(),
            snapshot,
            [holder],
        )
        try:
            player.step()
            first = holder.get()
            self.assertIsNotNone(first)
            if first is None:
                self.fail("the first clocked step did not publish a plan")
            self.assertEqual(first.t0, 1.0)

            clock[0] = 2.99
            player.step()
            self.assertIs(holder.get(), first)

            clock[0] = 3.01
            player.step()
            next_path = holder.get()
            self.assertIsNotNone(next_path)
            if next_path is None:
                self.fail("the due clocked step did not publish a plan")
            self.assertIsNot(next_path, first)
            self.assertEqual(next_path.t0, 3.01)
        finally:
            player.stop()


if __name__ == "__main__":
    unittest.main()
