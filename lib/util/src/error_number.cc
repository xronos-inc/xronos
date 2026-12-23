// SPDX-FileCopyrightText: Copyright (c) Xronos Inc.
// SPDX-License-Identifier: BSD-3-Clause

#include "xronos/util/error_number.hh"

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>
#include <type_traits>

namespace xronos::util {

namespace {

constexpr std::size_t description_buffer_size{256};
using DescriptionBuffer = std::array<char, description_buffer_size>;

// strerror_r has two signatures. glibc declares the GNU one when _GNU_SOURCE is
// defined, which g++ and clang++ do on Linux. Other C libraries, such as the
// one of macOS, declare the XSI one. The type of its result selects the branch
// below. The function is a template, because a discarded branch outside a
// template must still compile, and `return result;` does not compile for the
// XSI result.
//
// The GNU strerror_r returns the description. It may point into the buffer or
// to an immutable static string.
//
// The XSI strerror_r writes the description into the buffer and returns zero or
// an error number. glibc and macOS write text into the buffer for an unknown
// number as well, so the buffer holds a description regardless of the result.
template <class Result>
auto description_from([[maybe_unused]] Result result, [[maybe_unused]] const DescriptionBuffer& buffer) -> const char* {
  if constexpr (std::is_integral_v<Result>) {
    return buffer.data();
  } else {
    return result;
  }
}

} // namespace

auto describe_error_number(std::int32_t error_number) -> std::string {
  DescriptionBuffer buffer{};
  // codeql::misra_deviation_begin(xronos-allocation-sized-by-application)
  // Passing one byte less than the buffer size keeps the last byte zero, so
  // the buffer holds a terminated string even if strerror_r truncates without
  // terminating. strerror_r is POSIX and not part of std, so include-cleaner
  // asks for <string.h>, which modernize-deprecated-headers rejects.
  // NOLINTNEXTLINE(misc-include-cleaner)
  return std::string{description_from(::strerror_r(error_number, buffer.data(), buffer.size() - 1U), buffer)};
  // codeql::misra_deviation_end(xronos-allocation-sized-by-application)
}

} // namespace xronos::util
