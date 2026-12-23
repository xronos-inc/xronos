// SPDX-FileCopyrightText: Copyright (c) Xronos Inc.
// SPDX-License-Identifier: BSD-3-Clause

#ifndef XRONOS_UTIL_LOGGING_HH
#define XRONOS_UTIL_LOGGING_HH

#include <cstdint>
#include <iostream>
#include <mutex>
#include <optional>
#include <source_location>
#include <string_view>
#include <utility>

#include "xronos/util/gen/config.hh"
#include "xronos/util/lifetimebound.hh"

namespace xronos::util::log {

enum class Severity : std::uint8_t { trace, debug, info, warn, error };

namespace detail {

#ifdef NDEBUG
constexpr bool print_source_location{false};
#else
constexpr bool print_source_location{true};
#endif

// One log line on the standard error stream. The logger holds the output lock
// from its construction to its destruction, and the destructor ends the line.
// A log function returns the logger as a prvalue, which needs no move.
class Logger {
public:
  // Starts a line with `prefix`, followed by `name` in parentheses unless
  // `name` is empty.
  Logger(std::string_view prefix, std::string_view name, std::optional<std::source_location> location)
      : location_{location} {
    std::cerr << prefix;
    if (!name.empty()) {
      std::cerr << '(' << name << ") ";
    }
  }
  ~Logger() {
    if constexpr (print_source_location) {
      if (location_.has_value()) {
        std::cerr << " (" << location_->function_name() << ", " << location_->file_name() << ":" << location_->line()
                  << ')';
      }
    }
    std::cerr << '\n';
  }
  Logger(const Logger&) = delete;
  Logger(Logger&&) = delete;
  auto operator=(const Logger&) & = delete;
  auto operator=(Logger&&) & = delete;

  // Not ref-qualified, because a log statement chains << on the temporary
  // that a log function returns.
  template <class T> auto operator<<(T&& arg) XRONOS_LIFETIMEBOUND -> Logger& {
    std::cerr << std::forward<T>(arg); // NOLINT
    return *this;
  }

private:
  // codeql::misra_deviation_next_line(xronos-process-wide-output-lock)
  static inline std::mutex mutex_;

  std::lock_guard<std::mutex> lock_{mutex_};
  std::optional<std::source_location> location_;
};

struct DisabledLogger {
  DisabledLogger() = default;
  DisabledLogger(const DisabledLogger&) = delete;
  DisabledLogger(DisabledLogger&&) noexcept = default;
  auto operator=(const DisabledLogger&) & = delete;
  auto operator=(DisabledLogger&&) & noexcept -> DisabledLogger& = default;
  ~DisabledLogger() = default;
  template <class T> auto operator<<([[maybe_unused]] T&& arg) XRONOS_LIFETIMEBOUND -> DisabledLogger& {
    return *this;
  }
};

// Returns the text that starts a line at `severity`. All prefixes have the
// same length, so that the messages of consecutive lines align.
constexpr auto line_prefix(const Severity severity) noexcept -> std::string_view {
  std::string_view prefix{"[ERROR] "};
  switch (severity) {
  case Severity::trace:
    prefix = "[TRACE] ";
    break;
  case Severity::debug:
    prefix = "[DEBUG] ";
    break;
  case Severity::info:
    prefix = "[INFO]  ";
    break;
  case Severity::warn:
    prefix = "[WARN]  ";
    break;
  case Severity::error:
    break;
  }
  return prefix;
}

// Starts a line with `prefix` and `name` if `enabled`, and otherwise returns
// a logger that discards its input.
template <bool enabled>
auto start_line([[maybe_unused]] std::string_view prefix, [[maybe_unused]] std::string_view name,
                [[maybe_unused]] std::source_location location) noexcept -> auto {
  if constexpr (enabled) {
    return Logger{prefix, name, location};
  } else {
    return DisabledLogger{};
  }
}

} // namespace detail

constexpr bool debug_enabled = 4 <= XRONOS_LOG_LEVEL;
constexpr bool info_enabled = 3 <= XRONOS_LOG_LEVEL;
constexpr bool warn_enabled = 2 <= XRONOS_LOG_LEVEL;
constexpr bool error_enabled = 1 <= XRONOS_LOG_LEVEL;

inline auto debug(std::source_location location = std::source_location::current()) noexcept -> auto {
  return detail::start_line<debug_enabled>(detail::line_prefix(Severity::debug), {}, location);
}

inline auto info(std::source_location location = std::source_location::current()) noexcept -> auto {
  return detail::start_line<info_enabled>(detail::line_prefix(Severity::info), {}, location);
}

inline auto warn(std::source_location location = std::source_location::current()) noexcept -> auto {
  return detail::start_line<warn_enabled>(detail::line_prefix(Severity::warn), {}, location);
}

inline auto error(std::source_location location = std::source_location::current()) noexcept -> auto {
  return detail::start_line<error_enabled>(detail::line_prefix(Severity::error), {}, location);
}

// Starts a line at `severity`, whatever XRONOS_LOG_LEVEL is. It serves
// messages that another library has already filtered by a level of its own.
// The line carries no source location, because the location of the
// forwarding call says nothing about where the message arose.
inline auto at(Severity severity) noexcept -> detail::Logger {
  return detail::Logger{detail::line_prefix(severity), {}, std::nullopt};
}

class NamedLogger {
public:
  explicit NamedLogger(std::string_view name)
      // codeql::misra_deviation_next_line(xronos-allocation-sized-by-application)
      : name_{name} {}

  [[nodiscard]] auto debug(std::source_location location = std::source_location::current()) const noexcept -> auto {
    return detail::start_line<debug_enabled>(detail::line_prefix(Severity::debug), name_, location);
  }
  [[nodiscard]] auto info(std::source_location location = std::source_location::current()) const noexcept -> auto {
    return detail::start_line<info_enabled>(detail::line_prefix(Severity::info), name_, location);
  }
  [[nodiscard]] auto warn(std::source_location location = std::source_location::current()) const noexcept -> auto {
    return detail::start_line<warn_enabled>(detail::line_prefix(Severity::warn), name_, location);
  }
  [[nodiscard]] auto error(std::source_location location = std::source_location::current()) const noexcept -> auto {
    return detail::start_line<error_enabled>(detail::line_prefix(Severity::error), name_, location);
  }

private:
  std::string name_;
};

} // namespace xronos::util::log

#endif // XRONOS_UTIL_LOGGING_HH
