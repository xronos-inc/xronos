// SPDX-FileCopyrightText: Copyright (c) Xronos Inc.
// SPDX-License-Identifier: BSD-3-Clause

#ifndef XRONOS_RUNTIME_DEFAULT_DETAIL_SCHEDULER_HH
#define XRONOS_RUNTIME_DEFAULT_DETAIL_SCHEDULER_HH

#include <atomic>
#include <cstdint>
#include <deque>
#include <exception>
#include <functional>
#include <map>
#include <mutex>
#include <unordered_map>
#include <utility>
#include <vector>

#include "xronos/abi/backend.hh"
#include "xronos/abi/types.hh"
#include "xronos/abi/value.hh"
#include "xronos/core/reactor_model.hh"
#include "xronos/core/time.hh"
#include "xronos/logical_time/tag.hh"
#include "xronos/physical_time/interrupt.hh"
#include "xronos/physical_time/physical_clock.hh"
#include "xronos/runtime/default/detail/runtime_model.hh"
#include "xronos/runtime/interfaces.hh"

namespace xronos::runtime::default_::detail {

struct Event {
  abi::AnyValue value;
  std::uint64_t element_uid;
};

struct Reaction {
  std::uint64_t index;
  std::uint64_t uid;
  std::reference_wrapper<abi::ReactionHandler> handler;
};

// The value an element holds at the current tag.
class PresentValue {
public:
  // The empty value means that no event is present; valueless events carry a
  // boxed `abi::Void`.
  [[nodiscard]] auto get() const& noexcept -> const abi::AnyValue& { return value_; }
  [[nodiscard]] auto get() const&& -> const abi::AnyValue& = delete;

  void set(abi::AnyValue&& value) { value_ = std::move(value); }
  void clear() { value_.reset(); }

private:
  abi::AnyValue value_;
};

class EventQueue {
public:
  EventQueue(const ExecutionProperties& properties, const physical_time::PhysicalClock& clock)
      : fast_mode_(properties.fast_mode)
      , clock_{clock} {}

  void schedule_event(std::uint64_t element_uid, abi::AnyValue&& value, const logical_time::Tag& tag);
  auto trigger_physical_event(std::uint64_t element_uid, abi::AnyValue&& value) -> abi::TriggerStatus;
  // The next batch of events at one tag, or empty once max_tag is reached.
  // A stop request makes a blocked call return empty without waiting, so the
  // event loop ends promptly. Once the clock reaches max_tag with no tag
  // before it, the call returns empty and the queue rejects every later
  // physical event as Stopped. The caller has finished every tag before
  // max_tag, so no physical event may land before it afterwards.
  auto wait_until_next_event(const logical_time::Tag& max_tag)
      -> std::map<logical_time::Tag, std::vector<Event>>::node_type {
    return next_event(max_tag, true);
  }
  // The events at the shutdown tag. Runs after a stop already ended the
  // event loop, so the wait ignores the still-set stop request; honoring it
  // would return empty before the shutdown reactions run. A wait that
  // reaches the bound also makes the queue reject physical events. That
  // changes nothing: by then the queue already rejects them, or the program
  // has none.
  auto wait_for_shutdown_events(const logical_time::Tag& shutdown_bound)
      -> std::map<logical_time::Tag, std::vector<Event>>::node_type {
    return next_event(shutdown_bound, false);
  }
  void discard_events_at_tag(const logical_time::Tag& tag) noexcept;

  // Wakes a blocked wait_until_next_event so it returns empty. Callable from
  // any thread; external events arriving afterwards are rejected as Stopped.
  void request_stop() {
    std::scoped_lock lock(mutex_);
    stop_requested_ = true;
    wait_interrupt_.interrupt();
  }
  [[nodiscard]] auto stop_requested() const -> bool {
    std::scoped_lock lock(mutex_);
    return stop_requested_;
  }

  void set_has_physical_events() { has_physical_events_ = true; }

  // The scheduler owns the live window, but its state is single-threaded
  // while `trigger_physical_event` runs on external threads. The scheduler
  // calls these methods to copy each window transition into fields guarded
  // by `mutex_`, so the status check and the event insertion happen under
  // one lock. The end of the event loop is the exception: next_event sets
  // `stopped_` while it holds `mutex_` for its empty return, so no physical
  // event is accepted between the end of the event loop and the shutdown
  // events.
  void mark_started(const logical_time::Tag& start_tag, const logical_time::Tag& shutdown_bound) {
    std::scoped_lock lock(mutex_);
    started_ = true;
    current_tag_ = start_tag;
    shutdown_bound_ = shutdown_bound;
  }
  void narrow_shutdown_bound(const logical_time::Tag& shutdown_bound) {
    std::scoped_lock lock(mutex_);
    shutdown_bound_ = shutdown_bound;
  }
  void mark_stopped() {
    std::scoped_lock lock(mutex_);
    stopped_ = true;
  }

private:
  auto next_event(const logical_time::Tag& max_tag, bool stoppable)
      -> std::map<logical_time::Tag, std::vector<Event>>::node_type;
  // Extracts the head of the queue and makes its tag current_tag_. Every
  // extraction goes through here, because trigger_physical_event stamps
  // physical events after current_tag_. `lock` must hold `mutex_`, and the
  // queue must not be empty.
  auto extract_head(const std::unique_lock<std::mutex>& lock)
      -> std::map<logical_time::Tag, std::vector<Event>>::node_type;

  // codeql::misra_deviation_next_line(xronos-allocation-per-event)
  std::map<logical_time::Tag, std::vector<Event>> event_queue_{};
  mutable std::mutex mutex_{};
  // Ends the wait in progress in next_event, which replaces it before each
  // wait. Guarded by `mutex_`.
  physical_time::InterruptSource wait_interrupt_{};
  bool has_physical_events_{false};
  bool fast_mode_;
  std::reference_wrapper<const physical_time::PhysicalClock> clock_;
  core::TimePoint last_physical_event_timestamp_{};
  // The tag every physical event lies after: the start tag until the first
  // extraction, then the tag of the latest extraction. Guarded by `mutex_`.
  logical_time::Tag current_tag_{};
  // Live-window state, guarded by `mutex_`.
  bool started_{false};
  bool stopped_{false};
  bool stop_requested_{false};
  logical_time::Tag shutdown_bound_{};
};

class Scheduler final {
public:
  Scheduler(const ExecutionProperties& execution_properties, const physical_time::PhysicalClock& clock)
      : execution_properties_{execution_properties}
      , event_queue_{execution_properties, clock}
      , clock_{clock} {}

  void init(const core::ReactorModel& reactor_model, const RuntimeModel& runtime_model);

  auto get_present_value(std::uint64_t element_uid) const& -> const PresentValue& {
    return present_values_[element_uid];
  }
  auto get_present_value(std::uint64_t element_uid) const&& -> const PresentValue& = delete;

  void schedule_event(std::uint64_t element_uid, abi::AnyValue&& value, core::Duration delay);
  void schedule_event(std::uint64_t element_uid, abi::AnyValue&& value, const logical_time::Tag& tag);
  auto trigger_physical_event(std::uint64_t element_uid, abi::AnyValue&& value) -> abi::TriggerStatus {
    return event_queue_.trigger_physical_event(element_uid, std::move(value));
  }
  void set_port(std::uint64_t port_uid, abi::AnyValue&& value);
  void trigger_shutdown() {
    shutdown_bound_ = current_tag_ + core::Duration::zero();
    event_queue_.narrow_shutdown_bound(shutdown_bound_);
  }
  // Requests a prompt stop from any thread while execute() blocks: the
  // scheduler abandons all remaining events, runs the shutdown reactions one
  // microstep after the last processed tag, and execute() returns normally.
  // A stop requested before the scheduler processes its first tag abandons
  // the startup events too, and the shutdown reactions run at the start tag.
  void request_stop() noexcept { event_queue_.request_stop(); }

  void execute();

  auto get_current_tag() const& -> const logical_time::Tag& { return current_tag_; }
  auto get_current_tag() const&& -> const logical_time::Tag& = delete;
  auto get_start_tag() const& -> const logical_time::Tag& { return start_tag_; }
  auto get_start_tag() const&& -> const logical_time::Tag& = delete;
  [[nodiscard]] auto has_started() const noexcept -> bool { return started_.load(std::memory_order_acquire); }

private:
  ExecutionProperties execution_properties_;
  EventQueue event_queue_;
  std::reference_wrapper<const physical_time::PhysicalClock> clock_;
  // codeql::misra_deviation_next_line(xronos-allocation-per-event)
  std::deque<Reaction> triggered_reactions_{};
  logical_time::Tag start_tag_{};
  logical_time::Tag current_tag_{};
  logical_time::Tag shutdown_bound_{};
  std::atomic<bool> started_{false};

  // codeql::misra_deviation_next_line(xronos-allocation-sized-by-application)
  std::unordered_map<std::uint64_t, Reaction> reactions_{};
  // codeql::misra_deviation_next_line(xronos-allocation-per-event)
  mutable std::unordered_map<std::uint64_t, PresentValue> present_values_{};
  // The elements that hold a present value at the current tag.
  // codeql::misra_deviation_next_line(xronos-allocation-per-event)
  std::vector<std::uint64_t> present_elements_{};

  const RuntimeModel* runtime_model_{nullptr};
  const core::ReactorModel* reactor_model_{nullptr};
  bool has_physical_events_{false};
  std::exception_ptr active_exception_{nullptr};
  // One-shot request to stop executing the current tag's remaining
  // reactions. Either error site sets it; execute_triggered_reactions
  // consumes it and resets it after its loop, so shutdown reactions still
  // run.
  bool abort_execution_{false};

  void trigger_event(std::uint64_t element_uid, abi::AnyValue&& value);

  // Delivers `value` to every delivery and boundary crossing of the segment:
  // deliveries first, then one serialization per crossing and one
  // deserialization per deserializing port, recursing with the decoded box.
  // Returns false when a serializer or deserializer threw. A failure aborts
  // the entire remaining walk: it is logged, stored for the rethrow from
  // execute, and triggers shutdown.
  auto deliver_segment(const ResolvedConnectionSegment& segment, abi::AnyValue&& value) noexcept -> bool;

  enum class BoundaryOperation : std::uint8_t { Serialization, Deserialization };
  // Logs the failed `operation` on the crossing from `serialize_uid` to
  // `deserialize_uid`, records `error` as the active exception unless one is
  // already recorded, and triggers shutdown. `error` must not be null.
  void handle_boundary_error(std::uint64_t serialize_uid, std::uint64_t deserialize_uid, BoundaryOperation operation,
                             std::exception_ptr error) noexcept;

  // Extracts and processes the next tag's events. Returns false once
  // max_tag is reached or a stop request ends the wait.
  auto process_next_tag(const logical_time::Tag& max_tag) -> bool;
  // Runs the reactions scheduled at the shutdown tag. The wait ignores a
  // stop request: shutdown reactions are the point of a graceful stop.
  void process_shutdown_tag(const logical_time::Tag& shutdown_tag);
  // The shared tail of both: advances the current tag and runs the extracted
  // events' reactions. Returns false on an empty handle.
  auto process_events(std::map<logical_time::Tag, std::vector<Event>>::node_type event_handle) -> bool;
  void execute_triggered_reactions();
  void clear_present_values();
  void execute_reaction(abi::ReactionHandler& handler);
};

} // namespace xronos::runtime::default_::detail

#endif // XRONOS_RUNTIME_DEFAULT_DETAIL_SCHEDULER_HH
