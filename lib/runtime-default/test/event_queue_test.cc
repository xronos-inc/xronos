// SPDX-FileCopyrightText: Copyright (c) Xronos Inc.
// SPDX-License-Identifier: BSD-3-Clause

// Pins EventQueue's wait under a fake clock: the next tag's events come back
// once the clock reaches it, a physical event or a stop request ends a wait in
// progress, and fast mode without physical events never waits. Also pins the
// tag of a physical event that arrives while the clock reads the current tag's
// timestamp or an earlier one: the tag lies after the current tag, and a stop
// in that window still runs the shutdown events or rejects the event. Last,
// pins the end of the event loop: once its wait reaches the shutdown bound,
// the queue rejects physical events, and the shutdown wait returns the
// shutdown events.

#include <atomic>
#include <chrono>
#include <cstdint>
#include <map>
#include <thread>
#include <vector>

#include "xronos/abi/types.hh"
#include "xronos/abi/value.hh"
#include "xronos/core/time.hh"
#include "xronos/logical_time/tag.hh"
#include "xronos/physical_time/testing/fake_clock.hh"
#include "xronos/runtime/default/detail/scheduler.hh"
#include "xronos/runtime/interfaces.hh"
#include "xronos/value/boxing.hh"
#include "gtest/gtest.h"

namespace {

using namespace std::chrono_literals;
using xronos::physical_time::FakeClock;
using xronos::runtime::ExecutionProperties;
using xronos::runtime::default_::detail::Event;
using xronos::runtime::default_::detail::EventQueue;
using Events = std::map<xronos::logical_time::Tag, std::vector<Event>>::node_type;

auto tag_at(std::chrono::seconds seconds) -> xronos::logical_time::Tag {
  return xronos::logical_time::Tag{xronos::core::TimePoint{} + seconds, 0};
}

auto payload() -> xronos::abi::AnyValue { return xronos::value::make<int>(0); }

TEST(EventQueueTest, TheWaitReturnsTheHeadOnceTheClockReachesItsTag) {
  FakeClock clock{};
  EventQueue queue{ExecutionProperties{}, clock};
  queue.schedule_event(1, payload(), tag_at(10s));

  std::atomic<bool> returned{false};
  Events events{};
  std::jthread waiter{[&]() {
    events = queue.wait_until_next_event(xronos::logical_time::Tag::max());
    returned = true;
  }};

  clock.set_now(tag_at(5s).timestamp());
  std::this_thread::sleep_for(10ms);
  EXPECT_FALSE(returned);

  clock.set_now(tag_at(10s).timestamp());
  waiter.join();

  ASSERT_FALSE(events.empty());
  EXPECT_EQ(events.key(), tag_at(10s));
  EXPECT_EQ(events.mapped().front().element_uid, 1U);
}

TEST(EventQueueTest, APhysicalEventEndsTheWaitAndComesBackAsTheHead) {
  FakeClock clock{tag_at(5s).timestamp()};
  EventQueue queue{ExecutionProperties{}, clock};
  queue.set_has_physical_events();
  queue.mark_started(tag_at(0s), xronos::logical_time::Tag::max());
  queue.schedule_event(1, payload(), tag_at(10s));

  Events events{};
  std::jthread waiter{[&]() { events = queue.wait_until_next_event(xronos::logical_time::Tag::max()); }};

  std::this_thread::sleep_for(10ms);
  auto status = queue.trigger_physical_event(2, payload());
  EXPECT_EQ(status, xronos::abi::TriggerStatus::Accepted);
  if (status != xronos::abi::TriggerStatus::Accepted) {
    // Nothing else would end the wait, and the join below would hang.
    queue.request_stop();
  }
  waiter.join();

  ASSERT_FALSE(events.empty());
  EXPECT_EQ(events.key(), tag_at(5s));
  EXPECT_EQ(events.mapped().front().element_uid, 2U);
}

TEST(EventQueueTest, AStopRequestEndsTheWaitWithAnEmptyResult) {
  FakeClock clock{};
  EventQueue queue{ExecutionProperties{}, clock};
  queue.schedule_event(1, payload(), tag_at(10s));

  Events events{};
  std::jthread waiter{[&]() { events = queue.wait_until_next_event(xronos::logical_time::Tag::max()); }};

  std::this_thread::sleep_for(10ms);
  queue.request_stop();
  waiter.join();

  EXPECT_TRUE(events.empty());
}

TEST(EventQueueTest, WithPhysicalEventsAnEmptyQueueWaitsForMaxTag) {
  FakeClock clock{};
  EventQueue queue{ExecutionProperties{}, clock};
  queue.set_has_physical_events();

  std::atomic<bool> returned{false};
  Events events{};
  std::jthread waiter{[&]() {
    events = queue.wait_until_next_event(tag_at(10s));
    returned = true;
  }};

  std::this_thread::sleep_for(10ms);
  EXPECT_FALSE(returned);

  clock.set_now(tag_at(10s).timestamp());
  waiter.join();

  EXPECT_TRUE(events.empty());
}

TEST(EventQueueTest, FastModeWithoutPhysicalEventsReturnsWithoutWaiting) {
  const FakeClock clock{};
  EventQueue queue{ExecutionProperties{.fast_mode = true}, clock};
  queue.schedule_event(1, payload(), tag_at(10s));

  auto events = queue.wait_until_next_event(xronos::logical_time::Tag::max());

  ASSERT_FALSE(events.empty());
  EXPECT_EQ(events.key(), tag_at(10s));
}

// The tests below make the calls Scheduler::execute makes. A physical event
// arrives while the clock reads the current tag's timestamp or an earlier
// one. The first happens when the scheduler processes a tag within one clock
// tick, the second after the system clock steps backward. Before a test waits
// for the physical event, it moves the clock to 11 s, past the event's tag.
// The wait then returns at once, so a wrong tag fails the test instead of
// hanging it. A test that extracts a tag at 10 s starts at 9 s, so only the
// extraction can raise the floor to 10 s.

void start_with_physical_events(EventQueue& queue, const xronos::logical_time::Tag& start_tag,
                                const xronos::logical_time::Tag& shutdown_bound = xronos::logical_time::Tag::max()) {
  queue.set_has_physical_events();
  queue.mark_started(start_tag, shutdown_bound);
}

TEST(EventQueueTest, APhysicalEventLandsAfterTheExtractedTag) {
  FakeClock clock{tag_at(10s).timestamp()};
  EventQueue queue{ExecutionProperties{}, clock};
  start_with_physical_events(queue, tag_at(9s));
  queue.schedule_event(1, payload(), tag_at(10s));

  auto first = queue.wait_until_next_event(xronos::logical_time::Tag::max());
  ASSERT_FALSE(first.empty());
  ASSERT_EQ(first.key(), tag_at(10s));

  // The scheduler processes (10 s, 0) now; the clock still reads 10 s.
  ASSERT_EQ(queue.trigger_physical_event(2, payload()), xronos::abi::TriggerStatus::Accepted);
  clock.set_now(tag_at(11s).timestamp());

  auto second = queue.wait_until_next_event(xronos::logical_time::Tag::max());
  ASSERT_FALSE(second.empty());
  EXPECT_GT(second.key(), first.key()) << "second tag " << second.key() << " repeats or precedes " << first.key();
}

TEST(EventQueueTest, APhysicalEventLandsAfterAnExtractedLaterMicrostep) {
  FakeClock clock{tag_at(10s).timestamp()};
  EventQueue queue{ExecutionProperties{}, clock};
  start_with_physical_events(queue, tag_at(9s));
  queue.schedule_event(1, payload(), tag_at(10s));

  auto first = queue.wait_until_next_event(xronos::logical_time::Tag::max());
  ASSERT_FALSE(first.empty());
  // A reaction at (10 s, 0) schedules an event with zero delay.
  queue.schedule_event(1, payload(), first.key() + xronos::core::Duration::zero());
  auto second = queue.wait_until_next_event(xronos::logical_time::Tag::max());
  ASSERT_FALSE(second.empty());
  ASSERT_EQ(second.key(), tag_at(10s).increment_microstep());

  // The scheduler processes (10 s, 1) now; the clock still reads 10 s.
  ASSERT_EQ(queue.trigger_physical_event(2, payload()), xronos::abi::TriggerStatus::Accepted);
  clock.set_now(tag_at(11s).timestamp());

  auto third = queue.wait_until_next_event(xronos::logical_time::Tag::max());
  ASSERT_FALSE(third.empty());
  EXPECT_GT(third.key(), second.key()) << "third tag " << third.key() << " repeats or precedes " << second.key();
}

TEST(EventQueueTest, AStopAfterAPhysicalEventStillReturnsTheShutdownEvents) {
  FakeClock clock{tag_at(10s).timestamp()};
  EventQueue queue{ExecutionProperties{}, clock};
  start_with_physical_events(queue, tag_at(9s));
  queue.schedule_event(1, payload(), tag_at(10s));

  auto first = queue.wait_until_next_event(xronos::logical_time::Tag::max());
  ASSERT_FALSE(first.empty());

  // The physical event arrives while (10 s, 0) is processed. The program
  // then requests a stop.
  ASSERT_EQ(queue.trigger_physical_event(2, payload()), xronos::abi::TriggerStatus::Accepted);
  queue.request_stop();
  ASSERT_TRUE(queue.wait_until_next_event(xronos::logical_time::Tag::max()).empty());

  // Scheduler::execute after a stop request: shutdown one microstep after
  // the last processed tag.
  const auto shutdown_tag = first.key() + xronos::core::Duration::zero();
  queue.discard_events_at_tag(shutdown_tag);
  constexpr std::uint64_t shutdown_uid{3};
  queue.schedule_event(shutdown_uid, payload(), shutdown_tag);
  auto shutdown = queue.wait_for_shutdown_events(shutdown_tag + xronos::core::Duration::zero());

  ASSERT_FALSE(shutdown.empty());
  EXPECT_EQ(shutdown.key(), shutdown_tag);
  EXPECT_EQ(shutdown.mapped().front().element_uid, shutdown_uid);
}

TEST(EventQueueTest, APhysicalEventAfterAReactionStopsIsRejected) {
  FakeClock clock{tag_at(10s).timestamp()};
  EventQueue queue{ExecutionProperties{}, clock};
  start_with_physical_events(queue, tag_at(9s));
  queue.schedule_event(1, payload(), tag_at(10s));

  auto first = queue.wait_until_next_event(xronos::logical_time::Tag::max());
  ASSERT_FALSE(first.empty());

  // A reaction at (10 s, 0) stops the program, which narrows the shutdown
  // bound to (10 s, 1). Every tag after (10 s, 0) reaches that bound.
  queue.narrow_shutdown_bound(first.key() + xronos::core::Duration::zero());

  EXPECT_EQ(queue.trigger_physical_event(2, payload()), xronos::abi::TriggerStatus::Stopped);
}

TEST(EventQueueTest, APhysicalEventBeforeTheFirstExtractionLandsAfterTheStartTag) {
  FakeClock clock{tag_at(10s).timestamp()};
  EventQueue queue{ExecutionProperties{}, clock};
  start_with_physical_events(queue, tag_at(10s));
  queue.schedule_event(1, payload(), tag_at(10s));

  // The system clock steps backward before the scheduler extracts the start
  // tag (10 s, 0).
  clock.set_now(tag_at(9s).timestamp());
  ASSERT_EQ(queue.trigger_physical_event(2, payload()), xronos::abi::TriggerStatus::Accepted);
  clock.set_now(tag_at(11s).timestamp());

  auto first = queue.wait_until_next_event(xronos::logical_time::Tag::max());
  ASSERT_FALSE(first.empty());
  EXPECT_EQ(first.key(), tag_at(10s)) << "the physical event precedes the start tag";
  auto second = queue.wait_until_next_event(xronos::logical_time::Tag::max());
  ASSERT_FALSE(second.empty());
  EXPECT_GT(second.key(), first.key());
  EXPECT_EQ(second.mapped().front().element_uid, 2U);
}

// The tests below repeat the calls Scheduler::execute makes after its event
// loop ends. Each starts at (0 s, 0) with the clock at 10 s.

TEST(EventQueueTest, APhysicalEventAfterTheTimeoutStillLetsTheShutdownEventsRun) {
  FakeClock clock{tag_at(10s).timestamp()};
  EventQueue queue{ExecutionProperties{}, clock};
  // A 10 s timeout.
  const auto shutdown_bound = tag_at(10s).increment_microstep();
  start_with_physical_events(queue, tag_at(0s), shutdown_bound);
  queue.schedule_event(1, payload(), tag_at(5s));

  ASSERT_FALSE(queue.wait_until_next_event(shutdown_bound).empty());
  // The clock has reached the timeout, so the event loop ends.
  ASSERT_TRUE(queue.wait_until_next_event(shutdown_bound).empty());

  // A physical event arrives while the clock still reads 10 s. Its tag
  // (10 s, 0) lies before the bound.
  EXPECT_EQ(queue.trigger_physical_event(2, payload()), xronos::abi::TriggerStatus::Stopped);

  // Scheduler::execute without a stop request: shutdown at the bound.
  const auto shutdown_tag = shutdown_bound;
  queue.discard_events_at_tag(shutdown_tag);
  constexpr std::uint64_t shutdown_uid{3};
  queue.schedule_event(shutdown_uid, payload(), shutdown_tag);
  auto shutdown = queue.wait_for_shutdown_events(shutdown_tag + xronos::core::Duration::zero());

  ASSERT_FALSE(shutdown.empty());
  EXPECT_EQ(shutdown.key(), shutdown_tag);
  EXPECT_EQ(shutdown.mapped().front().element_uid, shutdown_uid);
}

// A reaction stop narrows the shutdown bound, which already rejects later
// physical events. The event loop's empty return must leave the shutdown
// events in place.
TEST(EventQueueTest, AReactionStopAfterTheEventLoopEndsStillReturnsTheShutdownEvents) {
  FakeClock clock{tag_at(10s).timestamp()};
  EventQueue queue{ExecutionProperties{}, clock};
  start_with_physical_events(queue, tag_at(0s), tag_at(20s).increment_microstep());
  queue.schedule_event(1, payload(), tag_at(10s));

  auto first = queue.wait_until_next_event(tag_at(20s).increment_microstep());
  ASSERT_FALSE(first.empty());

  // A reaction at (10 s, 0) stops the program, which narrows the shutdown
  // bound to (10 s, 1). The event loop's next wait reaches it at once.
  const auto shutdown_tag = first.key() + xronos::core::Duration::zero();
  queue.narrow_shutdown_bound(shutdown_tag);
  ASSERT_TRUE(queue.wait_until_next_event(shutdown_tag).empty());
  EXPECT_EQ(queue.trigger_physical_event(2, payload()), xronos::abi::TriggerStatus::Stopped);

  queue.discard_events_at_tag(shutdown_tag);
  constexpr std::uint64_t shutdown_uid{3};
  queue.schedule_event(shutdown_uid, payload(), shutdown_tag);
  auto shutdown = queue.wait_for_shutdown_events(shutdown_tag + xronos::core::Duration::zero());

  ASSERT_FALSE(shutdown.empty());
  EXPECT_EQ(shutdown.key(), shutdown_tag);
  EXPECT_EQ(shutdown.mapped().front().element_uid, shutdown_uid);
}

TEST(EventQueueTest, WithoutShutdownEventsTheShutdownWaitReturnsEmpty) {
  FakeClock clock{tag_at(10s).timestamp()};
  EventQueue queue{ExecutionProperties{}, clock};
  const auto shutdown_bound = tag_at(10s).increment_microstep();
  start_with_physical_events(queue, tag_at(0s), shutdown_bound);

  ASSERT_TRUE(queue.wait_until_next_event(shutdown_bound).empty());

  // The program has no shutdown reactions, so nothing is scheduled at the
  // shutdown tag.
  EXPECT_TRUE(queue.wait_for_shutdown_events(shutdown_bound + xronos::core::Duration::zero()).empty());
}

} // namespace
