// SPDX-FileCopyrightText: Copyright (c) Xronos Inc.
// SPDX-License-Identifier: BSD-3-Clause

#include <catch2/catch_test_macros.hpp>

#include <cstdlib>
#include <optional>
#include <string>

#include "xronos/util/env.hh"

namespace {

// Sets an environment variable for the lifetime of the object and unsets it
// afterwards.
class ScopedEnv {
public:
  ScopedEnv(const char* name, const char* value)
      : name_{name} {
    setenv(name_.c_str(), value, 1);
  }
  ~ScopedEnv() { unsetenv(name_.c_str()); }
  ScopedEnv(const ScopedEnv&) = delete;
  ScopedEnv(ScopedEnv&&) = delete;
  auto operator=(const ScopedEnv&) & -> ScopedEnv& = delete;
  auto operator=(ScopedEnv&&) & -> ScopedEnv& = delete;

private:
  std::string name_;
};

} // namespace

TEST_CASE("get_env returns nullopt for an unset variable", "[env]") {
  unsetenv("XRONOS_UTIL_TEST_GET_ENV_UNSET");
  CHECK(xronos::util::get_env("XRONOS_UTIL_TEST_GET_ENV_UNSET") == std::nullopt);
}

TEST_CASE("get_env returns an empty string for an empty variable", "[env]") {
  const ScopedEnv env{"XRONOS_UTIL_TEST_GET_ENV_EMPTY", ""};
  CHECK(xronos::util::get_env("XRONOS_UTIL_TEST_GET_ENV_EMPTY") == std::optional<std::string>{""});
}

TEST_CASE("get_env returns the value of a set variable", "[env]") {
  const ScopedEnv env{"XRONOS_UTIL_TEST_GET_ENV_SET", "value"};
  CHECK(xronos::util::get_env("XRONOS_UTIL_TEST_GET_ENV_SET") == std::optional<std::string>{"value"});
}

TEST_CASE("get_env_or_default returns the fallback for an unset variable", "[env]") {
  unsetenv("XRONOS_UTIL_TEST_GET_ENV_OR_DEFAULT_UNSET");
  CHECK(xronos::util::get_env_or_default("XRONOS_UTIL_TEST_GET_ENV_OR_DEFAULT_UNSET", "fallback") == "fallback");
}

TEST_CASE("get_env_or_default returns the fallback for an empty variable", "[env]") {
  const ScopedEnv env{"XRONOS_UTIL_TEST_GET_ENV_OR_DEFAULT_EMPTY", ""};
  CHECK(xronos::util::get_env_or_default("XRONOS_UTIL_TEST_GET_ENV_OR_DEFAULT_EMPTY", "fallback") == "fallback");
}

TEST_CASE("get_env_or_default returns the value of a set variable", "[env]") {
  const ScopedEnv env{"XRONOS_UTIL_TEST_GET_ENV_OR_DEFAULT_SET", "value"};
  CHECK(xronos::util::get_env_or_default("XRONOS_UTIL_TEST_GET_ENV_OR_DEFAULT_SET", "fallback") == "value");
}

TEST_CASE("get_env_or_default returns a value equal to the fallback", "[env]") {
  const ScopedEnv env{"XRONOS_UTIL_TEST_GET_ENV_OR_DEFAULT_EQUAL", "fallback"};
  CHECK(xronos::util::get_env_or_default("XRONOS_UTIL_TEST_GET_ENV_OR_DEFAULT_EQUAL", "fallback") == "fallback");
}
