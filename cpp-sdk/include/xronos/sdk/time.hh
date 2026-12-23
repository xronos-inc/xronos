// SPDX-FileCopyrightText: Copyright (c) Xronos Inc.
// SPDX-License-Identifier: BSD-3-Clause

/** @file */

#ifndef XRONOS_SDK_TIME_HH
#define XRONOS_SDK_TIME_HH

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <ctime>
#include <iomanip>
#include <ostream>

namespace xronos::sdk {

/**
 * Data type used to represent durations.
 */
using Duration = std::chrono::nanoseconds;

/**
 * Data type used to represent time points.
 */
using TimePoint = std::chrono::time_point<std::chrono::system_clock, std::chrono::nanoseconds>;

/**
 * Contains convenience streaming operators that allow printing time points and durations including their units.
 */
inline namespace operators {

/**
 * Write a duration in seconds including the unit to an ostream.
 */
inline auto operator<<(std::ostream& os, std::chrono::seconds dur) -> std::ostream& { return os << dur.count() << 's'; }

/**
 * Write a duration in milliseconds including the unit to an ostream.
 */
inline auto operator<<(std::ostream& os, std::chrono::milliseconds dur) -> std::ostream& {
  return os << dur.count() << "ms";
}

/**
 * Write a duration in microseconds including the unit to an ostream.
 */
inline auto operator<<(std::ostream& os, std::chrono::microseconds dur) -> std::ostream& {
  return os << dur.count() << "us";
}

/**
 * Write a duration in nanoseconds including the unit to an ostream.
 */
inline auto operator<<(std::ostream& os, std::chrono::nanoseconds dur) -> std::ostream& {
  return os << dur.count() << "ns";
}

/**
 * Write a time point in local time to an ostream.
 *
 * The output has the format `YYYY-MM-DD HH:MM:SS.nnnnnnnnn +hhmm`, where `+hhmm` is the offset of local time from UTC.
 * If the C library cannot convert the time point to a calendar date, the output is the number of nanoseconds since the
 * epoch followed by `ns`.
 */
inline auto operator<<(std::ostream& os, TimePoint tp) -> std::ostream& {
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

} // namespace operators

} // namespace xronos::sdk

#endif // XRONOS_SDK_TIME_HH
