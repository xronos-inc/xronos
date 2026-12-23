// SPDX-FileCopyrightText: Copyright (c) Xronos Inc.
// SPDX-License-Identifier: BSD-3-Clause

#ifndef XRONOS_ABI_EXCEPTIONS_HH
#define XRONOS_ABI_EXCEPTIONS_HH

#include <stdexcept>

#include "xronos/abi/contract.hh" // IWYU pragma: keep

// Exception types that cross the SDK/implementation boundary: thrown by the
// implementation, caught by name in SDK or user code. Their
// typeinfo must have default visibility in every `.so` involved, so the
// dynamic linker (or libstdc++'s name-based fallback) can match them across
// module boundaries; nothing may narrow the visibility of these types.
//
// Exceptions of every other type thrown by the implementation also
// propagate natively. Besides the types listed here, SDK or user code can
// catch by name only the standard library's exception types, whose typeinfo
// `libstdc++.so` defines once per process.

namespace xronos::abi::inline v2 {

// Thrown by `Backend::register_*` when the element name is malformed
// (empty, or containing whitespace or a reserved character) or already
// exists within the same parent. The message distinguishes the two cases.
// It carries no source location. The SDK decorates it before rethrowing
// to the user.
class InvalidNameError : public std::runtime_error {
public:
  using std::runtime_error::runtime_error;
};

// Thrown by `Backend::add_connection` for invalid connections and by the
// implementation's run preparation when the assembled model fails
// validation.
class ValidationError : public std::runtime_error {
public:
  using std::runtime_error::runtime_error;
};

} // namespace xronos::abi::inline v2

#endif // XRONOS_ABI_EXCEPTIONS_HH
