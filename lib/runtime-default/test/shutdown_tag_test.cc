// SPDX-FileCopyrightText: Copyright (c) Xronos Inc.
// SPDX-License-Identifier: BSD-3-Clause

// These tests check the shutdown tag of a run that processes no tag. They
// drive the default runtime through the runtime interfaces on a hand-built
// reactor model. The shutdown reaction records the tag, and the checks run
// after the run returns.

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string_view>
#include <utility>

#include "function_reaction_handler.hh"
#include "xronos/core/element.hh"
#include "xronos/core/reactor_model.hh"
#include "xronos/core/time.hh"
#include "xronos/runtime/default/default_runtime.hh"
#include "xronos/runtime/interfaces.hh"
#include "gtest/gtest.h"

namespace {

using xronos::core::TimePoint;
using xronos::runtime::default_::testing::FunctionReactionHandler;

// The start timestamp and the tag at which the shutdown reaction ran.
struct ShutdownRecord {
  TimePoint start_timestamp{};
  TimePoint timestamp{};
  std::uint32_t microstep{};
};

// A model with one reactor that has a shutdown reaction and, if
// `with_startup` is set, a startup reaction. The reactions record into the
// program, which must outlive the run.
struct ShutdownTagProgram {
  xronos::core::ReactorModel model{};
  std::uint64_t reactor_uid{};
  xronos::runtime::ProgramHandle* handle{nullptr};
  int startup_count{0};
  std::optional<ShutdownRecord> shutdown;

  explicit ShutdownTagProgram(bool with_startup) {
    const xronos::core::Element& reactor =
        model.element_registry.add_new_element("main", xronos::core::ReactorTag{}, std::nullopt).value();
    reactor_uid = reactor.uid;
    if (with_startup) {
      const xronos::core::Element& startup =
          model.element_registry.add_new_element("startup", xronos::core::StartupTag{}, reactor.uid).value();
      add_reaction("on_startup", startup.uid, [this] { startup_count++; });
    }
    const xronos::core::Element& shutdown_trigger =
        model.element_registry.add_new_element("shutdown", xronos::core::ShutdownTag{}, reactor.uid).value();
    add_reaction("on_shutdown", shutdown_trigger.uid, [this] {
      const auto* time_access = handle->get_time_access(reactor_uid);
      if (time_access != nullptr) {
        shutdown = ShutdownRecord{.start_timestamp = time_access->get_start_timestamp(),
                                  .timestamp = time_access->get_timestamp(),
                                  .microstep = time_access->get_microstep()};
      }
    });
  }

private:
  std::uint32_t next_position_{0};

  // Adds a reaction triggered by `trigger_uid` at the next position. Positions
  // count up from zero, as in every model an SDK builds.
  void add_reaction(std::string_view name, std::uint64_t trigger_uid, std::function<void()> handler) {
    const xronos::core::Element& reaction =
        model.element_registry
            .add_new_element(name,
                             xronos::core::ReactionTag{std::make_unique<xronos::core::ReactionProperties>(
                                 xronos::core::ReactionProperties{
                                     .handler = std::make_unique<FunctionReactionHandler>(std::move(handler)),
                                     .position = next_position_++})},
                             reactor_uid)
            .value();
    model.reaction_dependency_registry.register_reaction_trigger(reaction.uid, trigger_uid);
  }
};

TEST(DefaultRuntimeShutdownTagTest, AStopBeforeTheRunShutsDownAtTheStartTagWithoutRunningStartupReactions) {
  ShutdownTagProgram program{true};
  xronos::runtime::default_::DefaultRuntime runtime{};
  auto handle = runtime.initialize_reactor_program(program.model, {.fast_mode = true});
  program.handle = handle.get();

  handle->request_stop();
  handle->execute();

  EXPECT_EQ(program.startup_count, 0);
  ASSERT_TRUE(program.shutdown.has_value());
  EXPECT_EQ(program.shutdown->timestamp, program.shutdown->start_timestamp);
  EXPECT_EQ(program.shutdown->microstep, 0U);
}

TEST(DefaultRuntimeShutdownTagTest, ARunThatProcessesNoTagShutsDownAtTheStartTag) {
  ShutdownTagProgram program{false};
  xronos::runtime::default_::DefaultRuntime runtime{};
  auto handle = runtime.initialize_reactor_program(program.model, {.fast_mode = true});
  program.handle = handle.get();

  handle->execute();

  ASSERT_TRUE(program.shutdown.has_value());
  EXPECT_EQ(program.shutdown->timestamp, program.shutdown->start_timestamp);
  EXPECT_EQ(program.shutdown->microstep, 0U);
}

} // namespace
