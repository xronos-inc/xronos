// SPDX-FileCopyrightText: Copyright (c) Xronos Inc.
// SPDX-License-Identifier: BSD-3-Clause

#ifndef XRONOS_RUNTIME_INTERFACES_HH
#define XRONOS_RUNTIME_INTERFACES_HH

#include <cstdint>
#include <memory>

#include "xronos/abi/backend.hh"
#include "xronos/abi/exceptions.hh"
#include "xronos/abi/types.hh"
#include "xronos/abi/value.hh"
#include "xronos/core/reactor_model.hh"
#include "xronos/core/time.hh"

namespace xronos::runtime {

using abi::ValidationError;

// Every hot-path interface below except `PhysicalEvent` derives from its ABI
// equivalent (see xronos/abi/backend.hh), so a `ProgramHandle`'s pointers
// upcast to the ABI types with no extra dispatch. The ABI has no physical
// event interface, because consumers deliver physical events through
// `abi::RuntimeBackend::trigger_physical_event`. A runtime implements each
// interface on a per-role adapter member embedded in the runtime element it
// belongs to, so a handed-out pointer costs no allocation per call and stays
// address-stable for the run.

struct GettableTrigger : abi::GettableTrigger {
  GettableTrigger(const GettableTrigger&) = delete;
  GettableTrigger(GettableTrigger&&) = delete;
  auto operator=(const GettableTrigger&) & -> GettableTrigger& = delete;
  auto operator=(GettableTrigger&&) & -> GettableTrigger& = delete;

protected:
  GettableTrigger() = default;
  ~GettableTrigger() = default;
};

struct SettableEffect : abi::SettableEffect {
  SettableEffect(const SettableEffect&) = delete;
  SettableEffect(SettableEffect&&) = delete;
  auto operator=(const SettableEffect&) & -> SettableEffect& = delete;
  auto operator=(SettableEffect&&) & -> SettableEffect& = delete;

protected:
  SettableEffect() = default;
  ~SettableEffect() = default;
};

struct SchedulableEffect : abi::SchedulableEffect {
  SchedulableEffect(const SchedulableEffect&) = delete;
  SchedulableEffect(SchedulableEffect&&) = delete;
  auto operator=(const SchedulableEffect&) & -> SchedulableEffect& = delete;
  auto operator=(SchedulableEffect&&) & -> SchedulableEffect& = delete;

protected:
  SchedulableEffect() = default;
  ~SchedulableEffect() = default;
};

struct ShutdownEffect : abi::ShutdownEffect {
  ShutdownEffect(const ShutdownEffect&) = delete;
  ShutdownEffect(ShutdownEffect&&) = delete;
  auto operator=(const ShutdownEffect&) & -> ShutdownEffect& = delete;
  auto operator=(ShutdownEffect&&) & -> ShutdownEffect& = delete;

protected:
  ShutdownEffect() = default;
  ~ShutdownEffect() = default;
};

struct PhysicalEvent {
  // Delivers the event if the program is live. When the program has stopped
  // or has not started yet, the event is dropped and the status reports why.
  [[nodiscard]] virtual auto try_trigger(abi::AnyValue&& value) noexcept -> abi::TriggerStatus = 0;

  PhysicalEvent(const PhysicalEvent&) = delete;
  PhysicalEvent(PhysicalEvent&&) = delete;
  auto operator=(const PhysicalEvent&) & -> PhysicalEvent& = delete;
  auto operator=(PhysicalEvent&&) & -> PhysicalEvent& = delete;

protected:
  PhysicalEvent() = default;
  ~PhysicalEvent() = default;
};

// Extends the ABI's TimeAccess with accessors that only implementation-side
// consumers need (e.g. the OTEL telemetry backend records the microstep).
// The SDK never reads microsteps, so this stays off the ABI; should a public
// microstep API ever ship, appending it to abi::TimeAccess is a minor bump.
struct TimeAccess : abi::TimeAccess {
  [[nodiscard]] virtual auto get_microstep() const noexcept -> std::uint32_t = 0;

  TimeAccess(const TimeAccess&) = delete;
  TimeAccess(TimeAccess&&) = delete;
  auto operator=(const TimeAccess&) & -> TimeAccess& = delete;
  auto operator=(TimeAccess&&) & -> TimeAccess& = delete;

protected:
  TimeAccess() = default;
  ~TimeAccess() = default;
};

struct ProgramHandle {
  [[nodiscard]] virtual auto get_trigger(std::uint64_t reaction_uid, std::uint64_t trigger_uid) const& noexcept
      -> const GettableTrigger* = 0;
  [[nodiscard]] virtual auto get_settable_effect(std::uint64_t reaction_uid, std::uint64_t effect_uid) & noexcept
      -> SettableEffect* = 0;
  [[nodiscard]] virtual auto get_schedulable_effect(std::uint64_t reaction_uid, std::uint64_t effect_uid) & noexcept
      -> SchedulableEffect* = 0;
  [[nodiscard]] virtual auto get_shutdown_effect(std::uint64_t reaction_uid, std::uint64_t effect_uid) & noexcept
      -> ShutdownEffect* = 0;
  // Null until the run has started, since the start tag does not exist
  // before execute() determines it. The other lookups resolve as soon as
  // the program is initialized. Callable from any thread. A non-null result
  // synchronizes with the start of the run, so the caller sees the start
  // tag the run set.
  [[nodiscard]] virtual auto get_time_access(std::uint64_t reactor_uid) const& noexcept -> const TimeAccess* = 0;
  // Arbitrary external threads may call this concurrently, so implementations
  // must tolerate concurrent lookups.
  [[nodiscard]] virtual auto get_physical_event(std::uint64_t physical_event_uid) & noexcept -> PhysicalEvent* = 0;

  virtual void execute() = 0;

  // Requests a prompt stop from any thread while execute() blocks: reactions
  // stop dispatching, shutdown reactions run, and execute() returns normally.
  // Safe before and after execute(); a late call is a no-op.
  virtual void request_stop() noexcept = 0;

  ProgramHandle() = default;
  virtual ~ProgramHandle() = default;
  ProgramHandle(const ProgramHandle&) = delete;
  ProgramHandle(ProgramHandle&&) = delete;
  auto operator=(const ProgramHandle&) & -> ProgramHandle& = delete;
  auto operator=(ProgramHandle&&) & -> ProgramHandle& = delete;
};

struct ExecutionProperties {
  core::Duration timeout{core::Duration::max()};
  bool fast_mode{false};
};

struct Runtime {
  // The model must have passed validator::run_all_checks unchanged. A
  // runtime may throw std::logic_error on a model that has not.
  [[nodiscard]] virtual auto initialize_reactor_program(const core::ReactorModel& model,
                                                        const ExecutionProperties& properties)
      -> std::unique_ptr<ProgramHandle> = 0;
  Runtime() = default;
  virtual ~Runtime() = default;
  Runtime(const Runtime&) = delete;
  Runtime(Runtime&&) = delete;
  auto operator=(const Runtime&) & -> Runtime& = delete;
  auto operator=(Runtime&&) & -> Runtime& = delete;
};

} // namespace xronos::runtime

#endif // XRONOS_RUNTIME_INTERFACES_HH
