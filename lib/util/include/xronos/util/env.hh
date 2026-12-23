// SPDX-FileCopyrightText: Copyright (c) Xronos Inc.
// SPDX-License-Identifier: BSD-3-Clause

#ifndef XRONOS_UTIL_ENV_HH
#define XRONOS_UTIL_ENV_HH

#include <optional>
#include <string>
#include <string_view>

namespace xronos::util {

// Returns a copy of the value of the environment variable `name`, or
// std::nullopt if the variable is unset. An empty value is returned as an
// empty string. The copy stays valid across later std::getenv calls, which
// may overwrite the string that std::getenv returns.
auto get_env(std::string_view name) -> std::optional<std::string>;

// Returns a copy of the value of the environment variable `name`, or a copy
// of `fallback` if the variable is unset or empty.
auto get_env_or_default(std::string_view name, std::string_view fallback) -> std::string;

} // namespace xronos::util

#endif // XRONOS_UTIL_ENV_HH
