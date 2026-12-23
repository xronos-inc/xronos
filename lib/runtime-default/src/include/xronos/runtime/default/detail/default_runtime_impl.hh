// SPDX-FileCopyrightText: Copyright (c) Xronos Inc.
// SPDX-License-Identifier: BSD-3-Clause

#ifndef XRONOS_RUNTIME_DEFAULT_DETAIL_DEFAULT_RUNTIME_IMPL_HH
#define XRONOS_RUNTIME_DEFAULT_DETAIL_DEFAULT_RUNTIME_IMPL_HH

#include <cstdint>
#include <functional>
#include <memory>
#include <unordered_map>
#include <utility>

#include "xronos/abi/types.hh"
#include "xronos/abi/value.hh"
#include "xronos/core/reactor_model.hh"
#include "xronos/core/time.hh"
#include "xronos/physical_time/physical_clock.hh"
#include "xronos/runtime/default/detail/runtime_model.hh"
#include "xronos/runtime/default/detail/scheduler.hh"
#include "xronos/runtime/interfaces.hh"

namespace xronos::runtime::default_::detail {

class DefaultTrigger final : public GettableTrigger {
public:
  DefaultTrigger(std::uint64_t uid, const Scheduler& scheduler)
      : GettableTrigger{}
      , present_value_{scheduler.get_present_value(uid)} {}

  [[nodiscard]] auto get() const& noexcept -> const abi::AnyValue& final { return present_value_.get().get(); }

private:
  std::reference_wrapper<const PresentValue> present_value_;
};

class DefaultSettableEffect final : public SettableEffect {
public:
  DefaultSettableEffect(std::uint64_t uid, Scheduler& scheduler)
      : SettableEffect{}
      , present_value_{scheduler.get_present_value(uid)}
      , scheduler_{scheduler}
      , uid_{uid} {}

  void set(abi::AnyValue&& value) noexcept final { scheduler_.get().set_port(uid_, std::move(value)); }
  [[nodiscard]] auto get() const& noexcept -> const abi::AnyValue& final { return present_value_.get().get(); }

private:
  std::reference_wrapper<const PresentValue> present_value_;
  std::reference_wrapper<Scheduler> scheduler_;
  std::uint64_t uid_;
};

class DefaultSchedulableEffect final : public SchedulableEffect {
public:
  DefaultSchedulableEffect(std::uint64_t uid, Scheduler& scheduler)
      : SchedulableEffect{}
      , scheduler_{scheduler}
      , uid_{uid} {}

  void schedule(abi::AnyValue&& value, core::Duration delay) noexcept final {
    scheduler_.get().schedule_event(uid_, std::move(value), delay);
  }

private:
  std::reference_wrapper<Scheduler> scheduler_;
  std::uint64_t uid_;
};

class DefaultPhysicalEvent final : public PhysicalEvent {
public:
  DefaultPhysicalEvent(std::uint64_t uid, Scheduler& scheduler)
      : PhysicalEvent{}
      , uid_{uid}
      , scheduler_{scheduler} {}

  [[nodiscard]] auto try_trigger(abi::AnyValue&& value) noexcept -> abi::TriggerStatus final {
    return scheduler_.get().trigger_physical_event(uid_, std::move(value));
  }

private:
  std::uint64_t uid_;
  std::reference_wrapper<Scheduler> scheduler_;
};

class DefaultShutdownEffect final : public ShutdownEffect {
public:
  explicit DefaultShutdownEffect(Scheduler& scheduler)
      : ShutdownEffect{}
      , scheduler_{scheduler} {}

  void trigger_shutdown() noexcept final { scheduler_.get().trigger_shutdown(); }

private:
  std::reference_wrapper<Scheduler> scheduler_;
};

class DefaultTimeAccess final : public TimeAccess {
public:
  explicit DefaultTimeAccess(const Scheduler& scheduler)
      : TimeAccess{}
      , scheduler_{scheduler} {}

  [[nodiscard]] auto get_timestamp() const noexcept -> core::TimePoint final {
    return scheduler_.get().get_current_tag().timestamp();
  }
  [[nodiscard]] auto get_microstep() const noexcept -> std::uint32_t final {
    return scheduler_.get().get_current_tag().microstep();
  }
  [[nodiscard]] auto get_start_timestamp() const noexcept -> core::TimePoint final {
    return scheduler_.get().get_start_tag().timestamp();
  }

private:
  std::reference_wrapper<const Scheduler> scheduler_;
};

class DefaultRuntimeImpl final : public ProgramHandle {
public:
  // codeql::misra_deviation_begin(xronos-allocation-sized-by-application)
  explicit DefaultRuntimeImpl(const ExecutionProperties& properties)
      : ProgramHandle{}
      , scheduler_{properties, clock_} {}
  // codeql::misra_deviation_end(xronos-allocation-sized-by-application)
  DefaultRuntimeImpl(const DefaultRuntimeImpl&) = delete;
  DefaultRuntimeImpl(DefaultRuntimeImpl&&) = delete;
  auto operator=(const DefaultRuntimeImpl&) & = delete;
  auto operator=(DefaultRuntimeImpl&&) & -> DefaultRuntimeImpl& = delete;
  ~DefaultRuntimeImpl() final = default;

  void initialize(const core::ReactorModel& model);
  void execute() final { scheduler_.execute(); }
  void request_stop() noexcept final { scheduler_.request_stop(); }

  [[nodiscard]] auto get_trigger(std::uint64_t reaction_uid, std::uint64_t trigger_uid) const& noexcept
      -> const GettableTrigger* final;
  [[nodiscard]] auto get_trigger(std::uint64_t reaction_uid,
                                 std::uint64_t trigger_uid) const&& -> const GettableTrigger* = delete;
  [[nodiscard]] auto get_settable_effect(std::uint64_t reaction_uid, std::uint64_t effect_uid) & noexcept
      -> SettableEffect* final;
  [[nodiscard]] auto get_schedulable_effect(std::uint64_t reaction_uid, std::uint64_t effect_uid) & noexcept
      -> SchedulableEffect* final;
  [[nodiscard]] auto get_shutdown_effect(std::uint64_t reaction_uid, std::uint64_t effect_uid) & noexcept
      -> ShutdownEffect* final;
  [[nodiscard]] auto get_physical_event(std::uint64_t physical_event_uid) & noexcept -> PhysicalEvent* final;
  [[nodiscard]] auto get_time_access([[maybe_unused]] std::uint64_t reactor_uid) const& noexcept
      -> const TimeAccess* final {
    // time_access_ reads the scheduler's tags, which hold no valid values
    // before execute() assigns them.
    if (!scheduler_.has_started()) {
      return nullptr;
    }
    return &time_access_;
  }
  [[nodiscard]] auto get_time_access(std::uint64_t reactor_uid) const&& -> const TimeAccess* = delete;

private:
  std::unique_ptr<RuntimeModel> runtime_model_{nullptr};
  const core::ReactorModel* reactor_model_{nullptr};

  // Filled lazily and touched only from the scheduler thread, which makes
  // the unguarded insertions safe.
  mutable std::unordered_map<std::uint64_t, DefaultTrigger> triggers_;
  std::unordered_map<std::uint64_t, DefaultSettableEffect> settable_effects_;
  std::unordered_map<std::uint64_t, DefaultSchedulableEffect> schedulable_effects_;
  // Filled eagerly in initialize and immutable afterwards; external threads
  // look up triggers concurrently.
  std::unordered_map<std::uint64_t, DefaultPhysicalEvent> physical_events_;

  physical_time::SystemClock clock_{};
  Scheduler scheduler_;
  DefaultTimeAccess time_access_{scheduler_};
  DefaultShutdownEffect shutdown_effect_{scheduler_};

  auto is_valid_trigger(std::uint64_t reaction_uid, std::uint64_t trigger_uid) const noexcept -> bool;
  auto is_valid_effect(std::uint64_t reaction_uid, std::uint64_t effect_uid) const noexcept -> bool;
};

} // namespace xronos::runtime::default_::detail

#endif // XRONOS_RUNTIME_DEFAULT_DETAIL_DEFAULT_RUNTIME_IMPL_HH
