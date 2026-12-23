# SPDX-FileCopyrightText: Copyright (c) Xronos Inc.
# SPDX-License-Identifier: BSD-3-Clause

"""Tests that the garbage collector frees reactors once their environment is freed.

Each reactor holds a `Payload` to check that the objects a reactor refers to
are freed with it.
"""

import gc
import weakref
from collections.abc import Callable
from typing import Any

import pytest

import xronos


class Payload:
    pass


class SelfReferencing(xronos.Reactor):
    def __init__(self) -> None:
        super().__init__()
        self.payload = Payload()

    @xronos.reaction
    def on_startup(self, ctx: xronos.ReactionContext) -> Callable[[], None]:
        ctx.add_trigger(self.startup)
        shutdown = ctx.add_effect(self.shutdown)

        def handler() -> None:
            _ = self.payload
            shutdown.trigger_shutdown()

        return handler


class Raising(xronos.Reactor):
    def __init__(self) -> None:
        super().__init__()
        self.payload = Payload()

    @xronos.reaction
    def on_startup(self, ctx: xronos.ReactionContext) -> Callable[[], None]:
        ctx.add_trigger(self.startup)

        def handler() -> None:
            _ = self.payload
            raise ValueError("handler failed")

        return handler


class Parent(xronos.Reactor):
    def __init__(self) -> None:
        super().__init__()
        self.payload = Payload()
        self.child = self.create_reactor("child", SelfReferencing)


class FailingInit(SelfReferencing):
    def __init__(self) -> None:
        super().__init__()
        raise ValueError("init failed")


def assert_freed(*refs: weakref.ref[Any]) -> None:
    gc.collect()
    assert [ref() for ref in refs] == [None] * len(refs)


def test_executed_reactor_is_freed() -> None:
    env = xronos.Environment(fast=True)
    reactor = env.create_reactor("reactor", SelfReferencing)
    env.execute()
    refs = (weakref.ref(reactor), weakref.ref(reactor.payload))
    del env, reactor
    assert_freed(*refs)


def test_reactor_of_unexecuted_environment_is_freed() -> None:
    env = xronos.Environment(fast=True)
    reactor = env.create_reactor("reactor", SelfReferencing)
    refs = (weakref.ref(reactor), weakref.ref(reactor.payload))
    del env, reactor
    assert_freed(*refs)


def test_nested_reactors_are_freed() -> None:
    env = xronos.Environment(fast=True)
    parent = env.create_reactor("parent", Parent)
    env.execute()
    refs = (
        weakref.ref(parent),
        weakref.ref(parent.payload),
        weakref.ref(parent.child),
        weakref.ref(parent.child.payload),
    )
    del env, parent
    assert_freed(*refs)


def test_reactor_is_freed_after_a_handler_raised() -> None:
    env = xronos.Environment(fast=True)
    reactor = env.create_reactor("reactor", Raising)
    with pytest.raises(ValueError, match="handler failed"):
        env.execute()
    refs = (weakref.ref(reactor), weakref.ref(reactor.payload))
    del env, reactor
    assert_freed(*refs)


def test_environment_keeps_reactor_with_failed_init_alive() -> None:
    refs: list[weakref.ref[FailingInit]] = []

    class Recording(FailingInit):
        def __init__(self) -> None:
            refs.append(weakref.ref(self))
            super().__init__()

    env = xronos.Environment(fast=True)
    with pytest.raises(ValueError, match="init failed"):
        env.create_reactor("reactor", Recording)
    gc.collect()
    reactor = refs[0]()
    assert reactor is not None
    payload_ref = weakref.ref(reactor.payload)
    del reactor
    del env
    assert_freed(refs[0], payload_ref)
