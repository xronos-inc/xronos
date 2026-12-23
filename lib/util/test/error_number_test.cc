// SPDX-FileCopyrightText: Copyright (c) Xronos Inc.
// SPDX-License-Identifier: BSD-3-Clause

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include <cerrno>
#include <cstdint>

#include "xronos/util/error_number.hh"

TEST_CASE("describe_error_number describes known error numbers", "[error_number]") {
  CHECK(xronos::util::describe_error_number(EPERM) == "Operation not permitted");
  CHECK(xronos::util::describe_error_number(ENOENT) == "No such file or directory");
}

TEST_CASE("describe_error_number describes an unknown error number", "[error_number]") {
  constexpr std::int32_t unknown_error_number{4711};
  CHECK_THAT(xronos::util::describe_error_number(unknown_error_number), Catch::Matchers::StartsWith("Unknown error"));
}
