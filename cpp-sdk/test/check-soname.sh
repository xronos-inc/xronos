#!/usr/bin/env bash
# Checks that the SONAME of libxronos-sdk.so is libxronos-sdk.so.<N>, where N
# is version_major in xronos/abi/version.hh. The comment on the SOVERSION in
# public/cpp-sdk/CMakeLists.txt gives the reason.
#
# Usage: check-soname.sh <path-to-libxronos-sdk.so> <path-to-version.hh>
set -euo pipefail

so="${1:?usage: check-soname.sh <shared-object> <version-header>}"
header="${2:?usage: check-soname.sh <shared-object> <version-header>}"

if ! command -v readelf >/dev/null 2>&1; then
  echo "check-soname: 'readelf' not found; cannot read the SONAME" >&2
  exit 1
fi

major="$(sed -nE 's/^inline constexpr std::uint32_t version_major = ([0-9]+);$/\1/p' "$header")"
if [[ -z "$major" ]]; then
  echo "check-soname: cannot read version_major from $header" >&2
  exit 1
fi

soname="$(readelf --dynamic "$so" | sed -nE 's/.*\(SONAME\).*\[(.*)\]$/\1/p')"
expected="libxronos-sdk.so.$major"
if [[ "$soname" != "$expected" ]]; then
  echo "FAIL: the SONAME of $so is '$soname', but ABI major version $major requires '$expected'" >&2
  exit 1
fi

echo "check-soname: OK ($so has SONAME $soname)"
