// SPDX-FileCopyrightText: Copyright (c) Xronos Inc.
// SPDX-License-Identifier: BSD-3-Clause

#include <type_traits>

#include "xronos/sdk.hh"

namespace xronos::sdk::test {

namespace {

template <class T>
constexpr bool is_unmovable = !std::is_copy_constructible_v<T> && !std::is_move_constructible_v<T> &&
                              !std::is_copy_assignable_v<T> && !std::is_move_assignable_v<T>;

// Reactor, Node, and BaseReaction are abstract, so the checks use concrete
// subclasses. A trait on an abstract class is false whether or not the class
// declares its move operations.
class TestReactor : public Reactor {
  using Reactor::Reactor;
  void assemble() final {}
};

class TestNode : public Node {
  using Node::Node;
  void assemble() final {}
};

class TestReaction : public Reaction<TestReactor> {
  using Reaction<TestReactor>::Reaction;
  void handler() final {}
};

static_assert(is_unmovable<Element>);
static_assert(is_unmovable<TestReactor>);
static_assert(is_unmovable<TestNode>);
static_assert(is_unmovable<TestReaction>);
static_assert(is_unmovable<InputPort<int>>);
static_assert(is_unmovable<OutputPort<int>>);
static_assert(is_unmovable<PeriodicTimer>);
static_assert(is_unmovable<ProgrammableTimer<int>>);
static_assert(is_unmovable<PhysicalEvent<int>>);
static_assert(is_unmovable<Startup>);
static_assert(is_unmovable<Shutdown>);
static_assert(is_unmovable<Metric>);

} // namespace

} // namespace xronos::sdk::test
