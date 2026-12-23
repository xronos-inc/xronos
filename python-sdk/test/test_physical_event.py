# SPDX-FileCopyrightText: Copyright (c) Xronos Inc.
# SPDX-License-Identifier: BSD-3-Clause

import datetime
import threading
from collections.abc import Callable
from time import monotonic, sleep

import xronos

NUM_ITERATIONS = 5


class Sensor(xronos.Reactor):
    event = xronos.PhysicalEventDeclaration[int]()

    def __init__(self) -> None:
        super().__init__()
        self.__count = 0

    @xronos.reaction
    def on_event(self, ctx: xronos.ReactionContext) -> Callable[[], None]:
        event_trigger = ctx.add_trigger(self.event)
        shutdown_effect = ctx.add_effect(self.shutdown)

        def handler() -> None:
            print(f"received {event_trigger.get()}")
            assert event_trigger.get() == self.__count
            self.__count += 1
            if self.__count == NUM_ITERATIONS:
                shutdown_effect.trigger_shutdown()

        return handler

    @xronos.reaction
    def on_shutdown(self, ctx: xronos.ReactionContext) -> Callable[[], None]:
        _ = ctx.add_trigger(self.shutdown)

        def handler() -> None:
            assert self.__count == NUM_ITERATIONS

        return handler


def run(env: xronos.Environment) -> None:
    sensor = env.create_reactor("sensor", Sensor)
    statuses: list[xronos.TriggerStatus] = []

    # The feeder only records statuses. Its exceptions would not reach the
    # caller, so the checks run on the calling thread after the join.
    def feed() -> None:
        # Triggering the physical event takes effect only once the
        # application has started. Until then, an attempt reports NOT_STARTED
        # and delivers nothing.
        deadline = monotonic() + 5.0
        while (status := sensor.event.trigger(0)) is xronos.TriggerStatus.NOT_STARTED:
            if monotonic() >= deadline:
                break
            sleep(0.001)
        statuses.append(status)
        if status is xronos.TriggerStatus.ACCEPTED:
            # The application keeps accepting triggers until the sensor
            # requests shutdown on the last event.
            statuses.extend(sensor.event.trigger(i) for i in range(1, NUM_ITERATIONS))

    feeder = threading.Thread(target=feed)
    feeder.start()
    env.execute()
    feeder.join()
    assert statuses == [xronos.TriggerStatus.ACCEPTED] * NUM_ITERATIONS


def main() -> None:
    # The sensor requests shutdown on its last event. The timeout ends the run
    # only if the feeder does not trigger every event within 10 seconds.
    env = xronos.Environment(timeout=datetime.timedelta(seconds=10))
    run(env)


def test_action() -> None:
    main()


class ShutdownOnFirstEvent(xronos.Reactor):
    """Counts the events of its physical event and requests shutdown on the first."""

    event = xronos.PhysicalEventDeclaration[int]()

    def __init__(self) -> None:
        super().__init__()
        self.count = 0

    @xronos.reaction
    def on_event(self, ctx: xronos.ReactionContext) -> Callable[[], None]:
        event_trigger = ctx.add_trigger(self.event)
        shutdown_effect = ctx.add_effect(self.shutdown)

        def handler() -> None:
            _ = event_trigger.get()
            self.count += 1
            shutdown_effect.trigger_shutdown()

        return handler


def test_status_outside_live_window() -> None:
    env = xronos.Environment(timeout=datetime.timedelta(milliseconds=10))
    reactor = env.create_reactor("reactor", ShutdownOnFirstEvent)
    assert reactor.event.trigger(0) is xronos.TriggerStatus.NOT_STARTED
    env.execute()
    assert reactor.event.trigger(1) is xronos.TriggerStatus.STOPPED
    assert reactor.count == 0


def test_trigger_across_end_of_execution() -> None:
    """Hammer a physical event from a foreign thread while the application stops.

    STOPPED is the documented exit signal for sensor threads: once execute()
    has returned, every further attempt reports it, so the worker is
    guaranteed to observe it and exit. The worker only records; the
    assertions run after the join.
    """
    # The first accepted trigger requests shutdown. The timeout ends the run
    # only if no trigger is accepted within 10 seconds.
    env = xronos.Environment(timeout=datetime.timedelta(seconds=10))
    reactor = env.create_reactor("reactor", ShutdownOnFirstEvent)
    unexpected: list[object] = []
    observed_accepted = False

    def hammer() -> None:
        nonlocal observed_accepted
        deadline = monotonic() + 30.0
        while monotonic() < deadline:
            status = reactor.event.trigger(0)
            if status is xronos.TriggerStatus.STOPPED:
                return
            if status is xronos.TriggerStatus.ACCEPTED:
                observed_accepted = True
            elif status is not xronos.TriggerStatus.NOT_STARTED:
                unexpected.append(status)
        unexpected.append("the worker never observed STOPPED")

    worker = threading.Thread(target=hammer)
    worker.start()
    env.execute()
    worker.join()

    assert not unexpected
    # Without an accepted trigger the test would not have raced a live delivery
    # against the end of execution at all.
    assert observed_accepted
    # The environment is still alive, so a late attempt keeps reporting
    # STOPPED instead of reaching into the finished application.
    assert reactor.event.trigger(1) is xronos.TriggerStatus.STOPPED


if __name__ == "__main__":
    main()
