// SPDX-FileCopyrightText: Copyright (c) Xronos Inc.
// SPDX-License-Identifier: BSD-3-Clause

#include <optional>
#include <string>

#include "catch2/catch_test_macros.hpp"
#include "xronos/core/name.hh"

namespace {

using xronos::core::check_name;

TEST_CASE("check_name accepts ordinary names", "[core]") {
  CHECK(check_name("camera") == std::nullopt);
  CHECK(check_name("camera_2") == std::nullopt);
  CHECK(check_name("front-left") == std::nullopt);
}

TEST_CASE("check_name rejects an empty name", "[core]") {
  CHECK(check_name("") == std::optional<std::string>{"must not be empty"});
}

TEST_CASE("check_name rejects whitespace", "[core]") {
  for (const auto* name : {"a b", "a\tb", "a\nb", "a\vb", "a\fb", "a\rb"}) {
    CAPTURE(name);
    CHECK(check_name(name) == std::optional<std::string>{"must not contain whitespace"});
  }
}

TEST_CASE("check_name names the first forbidden character", "[core]") {
  CHECK(check_name("swe6*") == std::optional<std::string>{"must not contain '*'"});
  CHECK(check_name("a/b.c") == std::optional<std::string>{"must not contain '/'"});
  for (const char forbidden : xronos::core::forbidden_name_characters) {
    const std::string name{'a', forbidden};
    CAPTURE(name);
    CHECK(check_name(name) == "must not contain '" + std::string{forbidden} + "'");
  }
}

} // namespace
