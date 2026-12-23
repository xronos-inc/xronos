// SPDX-FileCopyrightText: Copyright (c) Xronos Inc.
// SPDX-License-Identifier: BSD-3-Clause

#include "xronos/util/env.hh"

#include <cstdlib>
#include <optional>
#include <string>
#include <string_view>
#include <utility>

namespace xronos::util {

// codeql::misra_deviation_begin(xronos-allocation-sized-by-application)
auto get_env(std::string_view name) -> std::optional<std::string> {
  // std::getenv needs a null-terminated name, which a string_view does not
  // guarantee.
  const std::string terminated_name{name};
  const char* const value = std::getenv(terminated_name.c_str());
  if (value == nullptr) {
    return std::nullopt;
  }
  return std::string{value};
}

auto get_env_or_default(std::string_view name, std::string_view fallback) -> std::string {
  auto value = get_env(name);
  if (!value.has_value() || value->empty()) {
    return std::string{fallback};
  }
  return *std::move(value);
}
// codeql::misra_deviation_end(xronos-allocation-sized-by-application)

} // namespace xronos::util
