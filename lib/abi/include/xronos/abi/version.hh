// SPDX-FileCopyrightText: Copyright (c) Xronos Inc.
// SPDX-License-Identifier: BSD-3-Clause

#ifndef XRONOS_ABI_VERSION_HH
#define XRONOS_ABI_VERSION_HH

#include <cstdint>

// Deliberately included for its compile-time toolchain checks: version.hh is
// the header a minimal handshake consumer includes, and any translation unit
// that touches the ABI must satisfy the contract.
#include "xronos/abi/contract.hh" // IWYU pragma: keep

// The version of the ABI between the header-only SDK and its implementation.
//
// This pair decides whether an SDK-compiled artifact (a node `.so` or an
// executable with a `main()`) is compatible with an implementation `.so`.
// A host checks a node's pair against its own when it loads the node. A
// program that links `libxronos-sdk` passes its pair to the library when it
// constructs an `Environment`, and the library checks it. The SOVERSION of
// `libxronos-sdk` is the major version, so the dynamic loader also rejects a
// library of another major version. Package versions (SDK, CLI,
// implementation releases) are diagnostics only.
//
// Rules:
//  - Appending a virtual method to the end of an interface that the
//    implementation implements, or a field to the end of `NodeDescriptor`
//    (node.hh), bumps the minor version.
//  - An interface that consumers implement (`ValueManager`, `Node`, and the
//    callback interfaces in backend.hh) is frozen within a major version. A
//    caller of such an interface cannot tell which minor version compiled a
//    given object, so it cannot know whether an appended method exists.
//  - Any other change to the ABI surface (reordering, insertion, removal,
//    changing a signature or a frozen value type) bumps the major version
//    and resets the minor version to 0.
//  - An implementation accepts a consumer iff the majors are equal and the
//    implementation's minor is >= the consumer's minor (the `supports` check
//    below).
//
// Inline non-virtual members are outside the ABI surface, because each side
// of the boundary compiles its own copy.

namespace xronos::abi::inline v2 {

inline constexpr std::uint32_t version_major = 2;
inline constexpr std::uint32_t version_minor = 0;

// All ABI types live in the inline namespace `v2`, which encodes the major
// version: qualified names stay `xronos::abi::X`, but mangled names and
// typeinfo carry the major, so different majors are structurally unrelated
// types (a gate bug cannot silently mix their vtable layouts), and a future
// host can implement two majors side by side. A major bump renames the
// inline namespace together with this constant.
static_assert(version_major == 2, "keep the inline namespace (v2) in sync with version_major");

// The acceptance rule, evaluated by an implementation against the ABI
// version a consumer was compiled with (this header's constants, as seen at
// the implementation's own compile time).
[[nodiscard]] constexpr auto supports(std::uint32_t consumer_major, std::uint32_t consumer_minor) noexcept -> bool {
  return (consumer_major == version_major) && (consumer_minor <= version_minor);
}

} // namespace xronos::abi::inline v2

#endif // XRONOS_ABI_VERSION_HH
