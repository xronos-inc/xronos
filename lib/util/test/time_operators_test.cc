// SPDX-FileCopyrightText: Copyright (c) Xronos Inc.
// SPDX-License-Identifier: BSD-3-Clause

#include <catch2/catch_test_macros.hpp>

#include <chrono>
#include <cstdlib>
#include <ctime>
#include <optional>
#include <sstream>
#include <string>

#include "xronos/util/time_operators.hh"

namespace {

using namespace std::chrono_literals;
using TimePoint = std::chrono::time_point<std::chrono::system_clock, std::chrono::nanoseconds>;

// The time point tests set TZ to POSIX TZ strings, which need no time zone database. A POSIX offset is the time to add
// to local time to get UTC, so its sign is the opposite of the printed offset.

// Sets the TZ environment variable for the lifetime of the object and restores the previous value afterwards.
// localtime_r need not re-read TZ, so both the constructor and the destructor call tzset.
class ScopedTimeZone {
public:
  explicit ScopedTimeZone(const char* time_zone) {
    const char* previous = std::getenv("TZ");
    if (previous != nullptr) {
      previous_ = previous;
    }
    setenv("TZ", time_zone, 1);
    tzset();
  }
  ~ScopedTimeZone() {
    if (previous_.has_value()) {
      setenv("TZ", previous_->c_str(), 1);
    } else {
      unsetenv("TZ");
    }
    tzset();
  }
  ScopedTimeZone(const ScopedTimeZone&) = delete;
  ScopedTimeZone(ScopedTimeZone&&) = delete;
  auto operator=(const ScopedTimeZone&) -> ScopedTimeZone& = delete;
  auto operator=(ScopedTimeZone&&) -> ScopedTimeZone& = delete;

private:
  std::optional<std::string> previous_;
};

auto to_string(TimePoint tp) -> std::string {
  using xronos::util::operators::operator<<;
  std::ostringstream out;
  out << tp;
  return out.str();
}

// 2026-01-15 08:30:00.123456789 UTC, in winter in central Europe.
constexpr TimePoint winter{std::chrono::nanoseconds{1'768'465'800'123'456'789}};
// 2026-07-15 07:30:00.123456789 UTC, in summer in central Europe.
constexpr TimePoint summer{std::chrono::nanoseconds{1'784'100'600'123'456'789}};

TEST_CASE("A time point streams in UTC", "[util]") {
  const ScopedTimeZone time_zone{"UTC0"};
  CHECK(to_string(TimePoint{}) == "1970-01-01 00:00:00.000000000 +0000");
  CHECK(to_string(TimePoint{-1ns}) == "1969-12-31 23:59:59.999999999 +0000");
  CHECK(to_string(TimePoint{-1s}) == "1969-12-31 23:59:59.000000000 +0000");
  CHECK(to_string(winter) == "2026-01-15 08:30:00.123456789 +0000");
  CHECK(to_string(summer) == "2026-07-15 07:30:00.123456789 +0000");
}

TEST_CASE("The extreme time points stream as dates", "[util]") {
  const ScopedTimeZone time_zone{"UTC0"};
  CHECK(to_string(TimePoint::min()) == "1677-09-21 00:12:43.145224192 +0000");
  CHECK(to_string(TimePoint::max()) == "2262-04-11 23:47:16.854775807 +0000");
}

TEST_CASE("A time point streams with a positive offset", "[util]") {
  const ScopedTimeZone time_zone{"<+01>-1"};
  CHECK(to_string(TimePoint{}) == "1970-01-01 01:00:00.000000000 +0100");
}

TEST_CASE("A time point streams with a negative half-hour offset", "[util]") {
  const ScopedTimeZone time_zone{"<-0930>9:30"};
  CHECK(to_string(TimePoint{}) == "1969-12-31 14:30:00.000000000 -0930");
}

TEST_CASE("A time point streams with daylight saving time", "[util]") {
  const ScopedTimeZone time_zone{"CET-1CEST,M3.5.0,M10.5.0/3"};
  CHECK(to_string(winter) == "2026-01-15 09:30:00.123456789 +0100");
  CHECK(to_string(summer) == "2026-07-15 09:30:00.123456789 +0200");
}

} // namespace
