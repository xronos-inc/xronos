// SPDX-FileCopyrightText: Copyright (c) Xronos Inc.
// SPDX-License-Identifier: BSD-3-Clause

#include "xronos/physical_time/physical_clock.hh"

#include <chrono>
#include <condition_variable>
#include <mutex>
#include <stop_token>

#include "xronos/core/time.hh"
#include "xronos/physical_time/interrupt.hh"

namespace xronos::physical_time {

auto SystemClock::now() const noexcept -> core::TimePoint { return std::chrono::system_clock::now(); }

auto SystemClock::wait_until(core::TimePoint time_point, const InterruptToken& interrupt) const noexcept -> bool {
  // A std::condition_variable_any would take the stop token directly, but
  // libstdc++ allocates its internal mutex on construction. A
  // std::condition_variable does not allocate, so a stop callback wakes it.
  // The callback notifies under the mutex, so an interrupt that comes after
  // the predicate's check notifies only once the waiter waits. The callback
  // runs in its constructor if the interrupt came earlier, so it is
  // constructed before the lock is taken. Its destructor waits for a running
  // callback, so the lock is declared after it and released before.
  std::mutex mutex{};
  std::condition_variable condition{};
  const std::stop_callback notify_on_interrupt{interrupt.stop_token(), [&mutex, &condition] {
                                                 const std::scoped_lock guard{mutex};
                                                 condition.notify_all();
                                               }};
  std::unique_lock<std::mutex> lock{mutex};
  const bool interrupted = condition.wait_until(lock, time_point, [&interrupt] { return interrupt.interrupted(); });
  return !interrupted;
}

} // namespace xronos::physical_time
