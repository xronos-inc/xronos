// SPDX-FileCopyrightText: Copyright (c) Xronos Inc.
// SPDX-License-Identifier: BSD-3-Clause

#include "xronos/core/name.hh"

#include <optional>
#include <string>
#include <string_view>

#include "fmt/format.h"

namespace xronos::core {

auto check_name(std::string_view name) -> std::optional<std::string> {
  if (name.empty()) {
    return "must not be empty";
  }
  if (name.find_first_of(" \t\n\v\f\r") != std::string_view::npos) {
    return "must not contain whitespace";
  }
  const auto forbidden = name.find_first_of(forbidden_name_characters);
  if (forbidden != std::string_view::npos) {
    return fmt::format("must not contain '{}'", name.at(forbidden));
  }
  return std::nullopt;
}

} // namespace xronos::core
