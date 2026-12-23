// SPDX-FileCopyrightText: Copyright (c) Xronos Inc.
// SPDX-License-Identifier: BSD-3-Clause

#include <cstdint>

#include "xronos/abi/version.hh"
#include "xronos/sdk.hh"
#include "gtest/gtest.h"

namespace xronos::sdk::test {

namespace {

// Passes an arbitrary ABI version to the constructor that checks it, in place
// of the version of the headers this test was compiled with.
class VersionedEnvironment final : public Environment {
public:
  VersionedEnvironment(std::uint32_t abi_version_major, std::uint32_t abi_version_minor)
      : Environment{true, Duration::max(), false, abi_version_major, abi_version_minor} {}
};

} // namespace

TEST(abi_version, OwnVersionIsAccepted) {
  EXPECT_NO_THROW({ const VersionedEnvironment env(abi::version_major, abi::version_minor); });
}

TEST(abi_version, NewerMinorVersionIsRejected) {
  EXPECT_THROW({ const VersionedEnvironment env(abi::version_major, abi::version_minor + 1U); }, VersionMismatchError);
}

TEST(abi_version, OtherMajorVersionIsRejected) {
  EXPECT_THROW({ const VersionedEnvironment env(abi::version_major + 1U, 0U); }, VersionMismatchError);
}

} // namespace xronos::sdk::test
