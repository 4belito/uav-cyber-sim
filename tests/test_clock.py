"""Tests for the simulation clock: protocol, barrier phases, delivery, pacing."""

from __future__ import annotations

import random
import threading
import time
import unittest
from dataclasses import dataclass, field

from simulator.clock import (
    ClockClient,
    ClockMsg,
    ClockSettings,
    ClockStalled,
    Conductor,
    Kind,
    Phase,
    Role,
    run_stepped,
)

STEP_US = 10_000
FAST = ClockSettings(step_us=STEP_US, speedup=None, stall_timeout_s=5.0)


def start_conductor(
    conductor: Conductor, until_us: int | None = None
) -> tuple[threading.Thread, list[BaseException]]:
    """Run `conductor` in a thread; collect what it raised."""
    errors: list[BaseException] = []

    def target() -> None:
        try:
            conductor.run(until_us)
        except BaseException as exc:  # noqa: BLE001 - surfaced to the test
            errors.append(exc)

    thread = threading.Thread(target=target, daemon=True)
    thread.start()
    return thread, errors


@dataclass
class Channel:
    """In-memory stand-in for a socket: sends land in a buffer at once."""

    buffer: list[tuple[str, int]] = field(default_factory=list[tuple[str, int]])
    lock: threading.Lock = field(default_factory=threading.Lock)

    def send(self, item: tuple[str, int]) -> None:
        """Append `item`, as a socket send would."""
        with self.lock:
            self.buffer.append(item)

    def take_all(self) -> list[tuple[str, int]]:
        """Remove and return everything buffered."""
        with self.lock:
            items, self.buffer = self.buffer, []
        return items


class Talker:
    """Stepped component: sends one message per epoch, after a random delay."""

    def __init__(self, name: str, out: Channel, rng: random.Random) -> None:
        self.name = name
        self.out = out
        self.rng = rng
        self.epoch = 0

    def drain(self) -> None:
        """Wait a random wall delay (and take the inbox, for a listener)."""
        time.sleep(self.rng.uniform(0, 0.002))

    def act(self, now_s: float) -> None:
        """Send this epoch's message after a random wall delay."""
        time.sleep(self.rng.uniform(0, 0.002))
        self.epoch += 1
        self.out.send((self.name, self.epoch))


class Listener:
    """Stepped component: records what it drained, tagged with the epoch."""

    def __init__(self, inbox: Channel, rng: random.Random) -> None:
        self.inbox = inbox
        self.rng = rng
        self.pending: list[tuple[str, int]] = []
        self.log: list[tuple[int, str, int]] = []
        self.epoch = 0

    def drain(self) -> None:
        """Wait a random wall delay (and take the inbox, for a listener)."""
        time.sleep(self.rng.uniform(0, 0.002))
        self.pending = self.inbox.take_all()

    def act(self, now_s: float) -> None:
        """Log what was drained, tagged with this epoch."""
        self.epoch += 1
        for name, sent_epoch in sorted(self.pending):
            self.log.append((self.epoch, name, sent_epoch))
        self.pending = []


class SimStub:
    """A SIMULATOR participant that advances as soon as it is granted."""

    def __init__(self, conductor: tuple[str, int], pid: int) -> None:
        self.client = ClockClient(conductor, pid, Role.SIMULATOR)
        self.advanced: list[int] = []
        self.thread = threading.Thread(target=self._run, daemon=True)

    def _run(self) -> None:
        self.client.join()
        while self.client.wait(Phase.ADVANCE):
            self.advanced.append(self.client.now_us)
            self.client.report(Phase.ADVANCE)


class ProtocolTest(unittest.TestCase):
    """Wire format."""

    def test_roundtrip(self) -> None:
        """A message survives pack/unpack."""
        msg = ClockMsg(Kind.REPORT, pid=7, time_us=123_456_789, phase=Phase.ACT)
        self.assertEqual(ClockMsg.unpack(msg.pack()), msg)

    def test_rejects_foreign_datagram(self) -> None:
        """Wrong magic or size is refused."""
        with self.assertRaises(ValueError):
            ClockMsg.unpack(b"\x00" * len(ClockMsg(Kind.HELLO, pid=1).pack()))
        with self.assertRaises(ValueError):
            ClockMsg.unpack(b"short")


class ConductorTest(unittest.TestCase):
    """Barrier phases, delivery, stop/leave, stalls and pacing."""

    def test_phases_in_order_and_time_advances(self) -> None:
        """ADVANCE precedes DRAIN precedes ACT, one step per epoch."""
        conductor = Conductor({1: Role.SIMULATOR, 2: Role.SOFTWARE}, settings=FAST)
        sim = SimStub(conductor.address, 1)
        events: list[tuple[Phase, int]] = []
        lock = threading.Lock()

        class Recorder:
            def drain(self) -> None:
                with lock:
                    events.append((Phase.DRAIN, len(sim.advanced)))

            def act(self, now_s: float) -> None:
                with lock:
                    events.append((Phase.ACT, round(now_s * 1e6)))

        client = ClockClient(conductor.address, 2)
        thread, errors = start_conductor(conductor, until_us=5 * STEP_US)
        sim.thread.start()
        run_stepped(client, [Recorder()])
        thread.join(5)
        conductor.close()

        self.assertEqual(errors, [])
        self.assertEqual(sim.advanced, [STEP_US * k for k in range(1, 6)])
        drains = [n for phase, n in events if phase is Phase.DRAIN]
        acts = [t for phase, t in events if phase is Phase.ACT]
        # DRAIN of epoch k runs only after the simulator advanced k times.
        self.assertEqual(drains, [1, 2, 3, 4, 5])
        self.assertEqual(acts, [STEP_US * k for k in range(1, 6)])

    def test_delivery_is_exactly_one_epoch_whatever_the_timing(self) -> None:
        """Random wall delays never change what is seen in which epoch."""

        def run_once(seed: int) -> list[tuple[int, str, int]]:
            rng = random.Random(seed)  # only perturbs wall timing
            conductor = Conductor({1: Role.SOFTWARE, 2: Role.SOFTWARE}, settings=FAST)
            channel = Channel()
            talker = Talker("a", channel, random.Random(rng.random()))
            listener = Listener(channel, random.Random(rng.random()))
            thread, errors = start_conductor(conductor, until_us=20 * STEP_US)
            workers = [
                threading.Thread(
                    target=run_stepped,
                    args=(ClockClient(conductor.address, pid), [part]),
                    daemon=True,
                )
                for pid, part in ((1, talker), (2, listener))
            ]
            for worker in workers:
                worker.start()
            for worker in (*workers, thread):
                worker.join(10)
            conductor.close()
            self.assertEqual(errors, [])
            return listener.log

        first, second = run_once(1), run_once(2)
        self.assertEqual(first, second)
        # A message sent in epoch k's ACT is seen in epoch k+1, never earlier/later.
        self.assertTrue(all(seen == sent + 1 for seen, _, sent in first))
        self.assertEqual(len(first), 19)

    def test_finished_participant_leaves_and_run_ends(self) -> None:
        """`finished()` leaves the barrier; an empty barrier ends the run."""
        conductor = Conductor({1: Role.SOFTWARE}, settings=FAST)
        thread, errors = start_conductor(conductor)
        acts: list[float] = []

        class Counter:
            def drain(self) -> None:
                pass

            def act(self, now_s: float) -> None:
                acts.append(now_s)

        client = ClockClient(conductor.address, 1)
        run_stepped(client, [Counter()], finished=lambda: len(acts) >= 3)
        thread.join(5)
        conductor.close()
        self.assertFalse(thread.is_alive())
        self.assertEqual(errors, [])
        self.assertEqual(len(acts), 3)

    def test_departures_reach_every_participant_at_the_same_step(self) -> None:
        """A grant tells who left in earlier phases: by leaving or by eviction."""
        conductor = Conductor(
            {1: Role.SOFTWARE, 2: Role.SOFTWARE, 3: Role.SOFTWARE}, settings=FAST
        )
        thread, errors = start_conductor(conductor, until_us=8 * STEP_US)
        observer = ClockClient(conductor.address, 1)
        seen: list[frozenset[int]] = []  # what `observer` knows at each DRAIN

        class Observer:
            def drain(self) -> None:
                seen.append(observer.departed)

            def act(self, now_s: float) -> None:
                if len(seen) == 4:
                    observer.evict(3)  # 3 finishes this step, then is removed

        class Idle:
            def __init__(self) -> None:
                self.acts = 0

            def drain(self) -> None:
                pass

            def act(self, now_s: float) -> None:
                self.acts += 1

        leaver, evicted = Idle(), Idle()
        workers = [
            threading.Thread(
                target=run_stepped,
                args=(ClockClient(conductor.address, pid), [part]),
                kwargs=kwargs,
                daemon=True,
            )
            for pid, part, kwargs in (
                (2, leaver, {"finished": lambda: leaver.acts >= 2}),
                (3, evicted, {}),
            )
        ]
        for worker in workers:
            worker.start()
        run_stepped(observer, [Observer()])
        thread.join(5)
        conductor.close()

        self.assertEqual(errors, [])
        empty: frozenset[int] = frozenset()
        two, both = frozenset({2}), frozenset({2, 3})
        self.assertEqual(seen, [empty, empty, two, two, both, both, both, both])
        self.assertEqual(evicted.acts, 4)  # never cut off mid-step

    def test_stop_ends_participants(self) -> None:
        """`stop()` turns the next wait into False."""
        conductor = Conductor({1: Role.SOFTWARE}, settings=FAST)
        thread, _ = start_conductor(conductor)
        client = ClockClient(conductor.address, 1)
        client.join()
        self.assertTrue(client.wait(Phase.DRAIN))
        conductor.stop()
        client.report(Phase.DRAIN)
        self.assertFalse(client.wait(Phase.ACT))
        thread.join(5)
        conductor.close()

    def test_silent_participant_stalls_the_run(self) -> None:
        """A participant that never reports raises `ClockStalled`."""
        settings = ClockSettings(step_us=STEP_US, speedup=None, stall_timeout_s=0.3)
        conductor = Conductor({1: Role.SOFTWARE}, settings=settings)
        thread, errors = start_conductor(conductor)
        client = ClockClient(conductor.address, 1)
        client.join()  # joins, then never reports
        thread.join(5)
        conductor.close()
        self.assertEqual(len(errors), 1)
        self.assertIsInstance(errors[0], ClockStalled)
        self.assertIn("[1]", str(errors[0]))

    def test_missing_participant_fails_join(self) -> None:
        """A participant that never joins raises `ClockStalled`."""
        settings = ClockSettings(join_timeout_s=0.2)
        conductor = Conductor({1: Role.SOFTWARE}, settings=settings)
        with self.assertRaises(ClockStalled):
            conductor.run()
        conductor.close()

    def test_pacing_follows_speedup(self) -> None:
        """Paced runs take sim/speedup wall seconds; unpaced ones less."""

        def wall_for(speedup: float | None) -> float:
            settings = ClockSettings(step_us=STEP_US, speedup=speedup)
            conductor = Conductor({1: Role.SOFTWARE}, settings=settings)
            thread, _ = start_conductor(conductor, until_us=20 * STEP_US)
            t0 = time.monotonic()
            run_stepped(ClockClient(conductor.address, 1), [])
            thread.join(5)
            conductor.close()
            return time.monotonic() - t0

        self.assertGreaterEqual(wall_for(1.0), 0.18)  # 0.2 s of sim at 1x
        self.assertLess(wall_for(None), 0.18)


if __name__ == "__main__":
    unittest.main()
