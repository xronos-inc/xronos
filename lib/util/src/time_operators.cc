// SPDX-FileCopyrightText: Copyright (c) Xronos Inc.
// SPDX-License-Identifier: BSD-3-Clause

#include "xronos/util/time_operators.hh"

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <ctime>
#include <iomanip>
#include <ostream>

namespace xronos::util::inline operators {

auto operator<<(std::ostream& os, std::chrono::time_point<std::chrono::system_clock, std::chrono::nanoseconds> tp)
    -> std::ostream& {
  constexpr std::size_t nanosecond_digits{9};

  const auto since_epoch = tp.time_since_epoch();
  // duration_cast truncates toward zero. The adjustment floors the seconds and keeps the sub-second part non-negative.
  // Subtracting floored seconds instead would overflow for the earliest time point, whose floored seconds exceed the
  // range of nanoseconds.
  auto seconds_since_epoch = std::chrono::duration_cast<std::chrono::seconds>(since_epoch);
  auto subsecond = since_epoch - seconds_since_epoch;
  if (subsecond.count() < 0) {
    subsecond += std::chrono::seconds{1};
    seconds_since_epoch -= std::chrono::seconds{1};
  }

  const auto time = static_cast<std::time_t>(seconds_since_epoch.count());
  std::tm local_time{};
  if (localtime_r(&time, &local_time) == nullptr) {
    return os << since_epoch;
  }
  // The sub-second part is non-negative, so the conversion to an unsigned type preserves its value.
  return os << std::put_time(&local_time, "%Y-%m-%d %H:%M:%S") << '.' << std::setw(static_cast<int>(nanosecond_digits))
            << std::setfill('0') << static_cast<std::uint64_t>(subsecond.count()) << std::put_time(&local_time, " %z");
}

} // namespace xronos::util::inline operators
