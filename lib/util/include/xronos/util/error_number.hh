// SPDX-FileCopyrightText: Copyright (c) Xronos Inc.
// SPDX-License-Identifier: BSD-3-Clause

#ifndef XRONOS_UTIL_ERROR_NUMBER_HH
#define XRONOS_UTIL_ERROR_NUMBER_HH

#include <cstdint>
#include <string>

namespace xronos::util {

// Returns the C library's description of the POSIX error number
// `error_number`, such as "Operation not permitted" for EPERM. For a number
// the library does not know, it returns the library's text for an unknown
// error.
//
// The function is safe to call from concurrent threads. std::strerror is not,
// because it may return a buffer that another call overwrites. libstdc++
// before GCC 14 implements std::generic_category().message with
// std::strerror, so that is not safe either.
auto describe_error_number(std::int32_t error_number) -> std::string;

} // namespace xronos::util

#endif // XRONOS_UTIL_ERROR_NUMBER_HH
