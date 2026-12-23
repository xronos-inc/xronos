// SPDX-FileCopyrightText: Copyright (c) Xronos Inc.
// SPDX-License-Identifier: BSD-3-Clause

#ifndef XRONOS_UTIL_LIFETIMEBOUND_HH
#define XRONOS_UTIL_LIFETIMEBOUND_HH

// Marks a parameter, or the implicit object parameter when placed after the
// parameter list, as one whose lifetime bounds the returned reference. Clang
// then warns when the result outlives the argument. The macro expands to
// nothing on other compilers, because GCC warns about unknown attributes.
#if __has_cpp_attribute(clang::lifetimebound)
#define XRONOS_LIFETIMEBOUND [[clang::lifetimebound]]
#else
#define XRONOS_LIFETIMEBOUND
#endif

#endif // XRONOS_UTIL_LIFETIMEBOUND_HH
