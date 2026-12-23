// SPDX-FileCopyrightText: Copyright (c) Xronos Inc.
// SPDX-License-Identifier: BSD-3-Clause

#include <cstdlib>
#include <ctime>
#include <optional>
#include <sstream>
#include <string>
#include <thread>

#include "xronos/sdk.hh"

#include "gtest/gtest.h"

using namespace std::literals::chrono_literals;

namespace xronos::sdk::test {

TEST(time, TestTimGetters) {
  class GetTimeTest : public Reactor {
  private:
    using Reactor::Reactor;

    PeriodicTimer timer_{"timer", context(), 1s};

    TimePoint start_time_{};

    unsigned timer_count_{0};
    bool on_startup_executed_{false};
    bool on_shutdown_executed_{false};

    class OnStartup : public Reaction<GetTimeTest> {
      using Reaction<GetTimeTest>::Reaction;
      Trigger<void> startup_trigger{self().startup(), context()};
      void handler() final {
        self().start_time_ = current_time();
        EXPECT_EQ(elapsed_time(), 0s);
        EXPECT_FALSE(self().on_startup_executed_);
        self().on_startup_executed_ = true;
      }
    };

    class OnShutdown : public Reaction<GetTimeTest> {
      using Reaction<GetTimeTest>::Reaction;
      Trigger<void> shutdown_trigger{self().shutdown(), context()};
      void handler() final {
        EXPECT_EQ(elapsed_time(), 5s);
        EXPECT_EQ(elapsed_time(), current_time() - self().start_time_);
        EXPECT_FALSE(self().on_shutdown_executed_);
        self().on_shutdown_executed_ = true;
      }
    };

    class OnTimer : public Reaction<GetTimeTest> {
      using Reaction<GetTimeTest>::Reaction;
      Trigger<void> timer_trigger{self().timer_, context()};
      void handler() final {
        EXPECT_EQ(elapsed_time(), self().timer_count_ * 1s);
        EXPECT_EQ(current_time(), self().start_time_ + self().timer_count_ * 1s);
        self().timer_count_++;
      }
    };

    void assemble() final {
      add_reaction<OnStartup>("on_startup");
      add_reaction<OnTimer>("on_timer");
      add_reaction<OnShutdown>("on_shutdown");
    }

  public:
    void check_post_conditions() const {
      EXPECT_TRUE(on_startup_executed_);
      EXPECT_TRUE(on_shutdown_executed_);
      EXPECT_EQ(timer_count_, 6);
    }
  };

  TestEnvironment env{5s};
  GetTimeTest timer_test{"timer_test", env.context()};
  env.execute();
  timer_test.check_post_conditions();
}

TEST(time, TimeDoesNotPassInReaction) {
  class TimeDoesNotPassTest : public Reactor {
  private:
    using Reactor::Reactor;

    bool on_startup_executed_{false};

    class OnStartup : public Reaction<TimeDoesNotPassTest> {
      using Reaction<TimeDoesNotPassTest>::Reaction;
      Trigger<void> startup_trigger{self().startup(), context()};
      void handler() final {
        auto start_time_ = current_time();
        EXPECT_EQ(elapsed_time(), 0s);
        EXPECT_EQ(current_time() - start_time_, 0s);
        std::this_thread::sleep_for(100ms);
        EXPECT_EQ(elapsed_time(), 0s);
        EXPECT_EQ(current_time() - start_time_, 0s);

        EXPECT_FALSE(self().on_startup_executed_);
        self().on_startup_executed_ = true;
      }
    };

    void assemble() final { add_reaction<OnStartup>("on_startup"); }

  public:
    void check_post_conditions() const { EXPECT_TRUE(on_startup_executed_); }
  };

  TestEnvironment env{5s};
  TimeDoesNotPassTest test{"test", env.context()};
  env.execute();
  test.check_post_conditions();
}

TEST(time, TestGetLag) {
  class GetLagTest : public Reactor {
    using Reactor::Reactor;

    bool on_startup_executed_{false};

    class OnStartup : public Reaction<GetLagTest> {
      using Reaction<GetLagTest>::Reaction;
      Trigger<void> startup_trigger{self().startup(), context()};
      void handler() final {
        EXPECT_GT(lag(), 0s);
        auto lag1 = lag();
        auto lag2 = lag();
        EXPECT_GE(lag2, lag1);
        EXPECT_LT(lag2 - lag1, 1ms);
        std::this_thread::sleep_for(100ms);
        auto lag3 = lag();
        EXPECT_GT(lag3, lag2);
        EXPECT_GE(lag3 - lag2, 100ms);
        EXPECT_LT(lag3 - lag2, 300ms);

        EXPECT_FALSE(self().on_startup_executed_);
        self().on_startup_executed_ = true;
      }
    };

    void assemble() final { add_reaction<OnStartup>("on_startup"); }

  public:
    void check_post_conditions() const { EXPECT_TRUE(on_startup_executed_); }
  };

  TestEnvironment env{};
  GetLagTest test{"test", env.context()};
  env.execute();
  test.check_post_conditions();
}

// The reaction-scoped timing API remains callable during a reaction's
// construction / member initialization, where the runtime is not yet running.
// There it must return the defined placeholders (epoch / zero).
TEST(time, InitTimeDefaults) {
  class InitDefaultsTest : public Reactor {
    using Reactor::Reactor;

    bool on_startup_executed_{false};

    class OnStartup : public Reaction<InitDefaultsTest> {
      using Reaction<InitDefaultsTest>::Reaction;
      Trigger<void> startup_trigger{self().startup(), context()};

      // Captured while the reaction is being constructed (during assembly),
      // before the runtime starts. These must be the defined placeholders.
      TimePoint construction_time_{current_time()};
      Duration construction_lag_{lag()};
      Duration construction_time_since_startup_{elapsed_time()};

      void handler() final {
        EXPECT_EQ(construction_time_, TimePoint{});
        EXPECT_EQ(construction_lag_, 0s);
        EXPECT_EQ(construction_time_since_startup_, 0s);

        EXPECT_FALSE(self().on_startup_executed_);
        self().on_startup_executed_ = true;
      }
    };

    void assemble() final { add_reaction<OnStartup>("on_startup"); }

  public:
    void check_post_conditions() const { EXPECT_TRUE(on_startup_executed_); }
  };

  TestEnvironment env{};
  InitDefaultsTest test{"test", env.context()};
  env.execute();
  test.check_post_conditions();
}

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
  std::ostringstream out;
  out << tp;
  return out.str();
}

// 2026-01-15 08:30:00.123456789 UTC, in winter in central Europe.
constexpr TimePoint winter{Duration{1'768'465'800'123'456'789}};
// 2026-07-15 07:30:00.123456789 UTC, in summer in central Europe.
constexpr TimePoint summer{Duration{1'784'100'600'123'456'789}};

TEST(time, StreamTimePointInUtc) {
  const ScopedTimeZone time_zone{"UTC0"};
  EXPECT_EQ(to_string(TimePoint{}), "1970-01-01 00:00:00.000000000 +0000");
  EXPECT_EQ(to_string(TimePoint{-1ns}), "1969-12-31 23:59:59.999999999 +0000");
  EXPECT_EQ(to_string(TimePoint{-1s}), "1969-12-31 23:59:59.000000000 +0000");
  EXPECT_EQ(to_string(winter), "2026-01-15 08:30:00.123456789 +0000");
  EXPECT_EQ(to_string(summer), "2026-07-15 07:30:00.123456789 +0000");
}

TEST(time, StreamTimePointExtremes) {
  const ScopedTimeZone time_zone{"UTC0"};
  EXPECT_EQ(to_string(TimePoint::min()), "1677-09-21 00:12:43.145224192 +0000");
  EXPECT_EQ(to_string(TimePoint::max()), "2262-04-11 23:47:16.854775807 +0000");
}

TEST(time, StreamTimePointWithPositiveOffset) {
  const ScopedTimeZone time_zone{"<+01>-1"};
  EXPECT_EQ(to_string(TimePoint{}), "1970-01-01 01:00:00.000000000 +0100");
}

TEST(time, StreamTimePointWithNegativeHalfHourOffset) {
  const ScopedTimeZone time_zone{"<-0930>9:30"};
  EXPECT_EQ(to_string(TimePoint{}), "1969-12-31 14:30:00.000000000 -0930");
}

TEST(time, StreamTimePointWithDaylightSavingTime) {
  const ScopedTimeZone time_zone{"CET-1CEST,M3.5.0,M10.5.0/3"};
  EXPECT_EQ(to_string(winter), "2026-01-15 09:30:00.123456789 +0100");
  EXPECT_EQ(to_string(summer), "2026-07-15 09:30:00.123456789 +0200");
}

} // namespace xronos::sdk::test
