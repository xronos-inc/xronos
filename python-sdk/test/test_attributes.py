# SPDX-FileCopyrightText: Copyright (c) Xronos Inc.
# SPDX-License-Identifier: BSD-3-Clause

from collections.abc import Callable

import pytest

import xronos


class EmptyReactor(xronos.Reactor):
    pass


def test_add_attribute_rejects_duplicate_key() -> None:
    env = xronos.Environment()
    reactor = env.create_reactor("reactor", EmptyReactor)
    reactor.add_attribute("asil", "B")
    with pytest.raises(KeyError):
        reactor.add_attribute("asil", "D")


def test_add_attributes_rejects_duplicate_key() -> None:
    env = xronos.Environment()
    reactor = env.create_reactor("reactor", EmptyReactor)
    reactor.add_attribute("asil", "B")

    with pytest.raises(KeyError):
        reactor.add_attributes({"asil": "D", "revision": 3.0})

    # Attributes apply per key: "revision" was added despite the failure.
    with pytest.raises(KeyError):
        reactor.add_attribute("revision", 4.0)


def test_add_attributes_succeeds_without_duplicates() -> None:
    env = xronos.Environment()
    reactor = env.create_reactor("reactor", EmptyReactor)
    reactor.add_attributes({"asil": "B", "revision": 3.0})


class AttributedReactor(xronos.Reactor):
    metric = xronos.MetricDeclaration("metric", attributes={"unit_system": "SI"})

    def __init__(self) -> None:
        super().__init__()
        self.add_attribute("asil", "B")


def test_attributes_added_before_execution_do_not_raise() -> None:
    env = xronos.Environment(fast=True)
    env.create_reactor("reactor", AttributedReactor)
    env.execute()


class LateAttributeReactor(xronos.Reactor):
    def __init__(self, key: str) -> None:
        super().__init__()
        self.add_attribute("asil", "B")
        self._key = key

    @xronos.reaction
    def on_startup(self, ctx: xronos.ReactionContext) -> Callable[[], None]:
        ctx.add_trigger(self.startup)

        def handler() -> None:
            self.add_attribute(self._key, "D")

        return handler


# A key the reactor already has raises the same error as a new key.
@pytest.mark.parametrize("key", ["revision", "asil"])
def test_add_attribute_from_reaction_raises_validation_error(key: str) -> None:
    env = xronos.Environment(fast=True)
    env.create_reactor("reactor", LateAttributeReactor, key)
    with pytest.raises(
        xronos.ValidationError,
        match="Attributes may not be added once execution has started",
    ):
        env.execute()
