#!/usr/bin/env bash
# Usage: check-binaries.sh <file>...
#
# Checks every ELF executable and shared library among the given files. Each
# file is a package (.deb, .tar.gz, or .whl) or an ELF file. An ELF file fails
# the check if it has one of these properties:
#   - An executable stack. glibc 2.41 and later refuse to dlopen a library that
#     requests one.
#   - Text relocations. SELinux refuses to load a file that contains them.
#   - An RPATH or RUNPATH entry that does not start with $ORIGIN. The loader
#     searches an absolute entry as a fixed path on the target machine. It
#     resolves an empty or relative entry against the current directory.
#   - A glibc requirement newer than MAX_GLIBC. The default is 2.39, the glibc
#     of Ubuntu 24.04, the oldest supported distribution.
set -euo pipefail

max_glibc="${MAX_GLIBC:-2.39}"
failed=0

fail() {
  echo "error: $1: $2" >&2
  failed=1
}

check_elf() {
  local file="$1" name="$2"
  local headers dynamic stack rpath entry glibc
  headers=$(readelf -lW "$file")
  dynamic=$(readelf -dW "$file")

  # Without a GNU_STACK header, the loader assumes an executable stack.
  stack=$(awk '$1 == "GNU_STACK" { print $7 }' <<<"$headers")
  if [[ -z "$stack" || "$stack" == *E* ]]; then
    fail "$name" "requests an executable stack"
  fi

  if grep -q TEXTREL <<<"$dynamic"; then
    fail "$name" "contains text relocations"
  fi

  rpath=$(sed -nE 's/.*\((RPATH|RUNPATH)\).*\[(.*)\]$/\2/p' <<<"$dynamic" | paste -sd:)
  local -a entries=()
  if [[ -n "$rpath" ]]; then
    # read drops a trailing empty entry, and the appended colon preserves it.
    IFS=: read -ra entries <<<"$rpath:"
  fi
  for entry in "${entries[@]}"; do
    # $ORIGIN is a token of the dynamic loader, not a shell variable.
    # shellcheck disable=SC2016
    if [[ -z "$entry" ]]; then
      fail "$name" "searches the current directory for libraries (empty RPATH entry)"
    elif [[ "$entry" != '$ORIGIN' && "$entry" != '$ORIGIN/'* ]]; then
      fail "$name" "searches $entry for libraries"
    fi
  done

  # A static executable references no glibc symbol version, so grep finds no
  # match.
  glibc=$(readelf -VW "$file" | { grep -oE 'GLIBC_[0-9]+(\.[0-9]+)+' || true; } \
    | sed 's/^GLIBC_//' | sort -Vu | tail -n1)
  if [[ -n "$glibc" && "$(printf '%s\n' "$glibc" "$max_glibc" | sort -V | tail -n1)" != "$max_glibc" ]]; then
    fail "$name" "requires glibc $glibc, newer than $max_glibc"
  fi
}

is_elf() {
  [[ "$(head -c4 "$1")" == $'\x7fELF' ]]
}

# Unpacks a package into dest, or copies an ELF file there.
collect() {
  local input="$1" dest="$2"
  case "$input" in
    *.deb) dpkg-deb -x "$input" "$dest" ;;
    *.tar.gz) tar -xzf "$input" -C "$dest" ;;
    *.whl) python3 -m zipfile -e "$input" "$dest" ;;
    *)
      if ! is_elf "$input"; then
        echo "error: $input: neither a package nor an ELF file" >&2
        exit 2
      fi
      cp "$input" "$dest"
      ;;
  esac
}

if [[ $# -eq 0 ]]; then
  echo "usage: $0 <file>..." >&2
  exit 2
fi

workdir=$(mktemp -d)
trap 'rm -rf "$workdir"' EXIT

checked=0
for input in "$@"; do
  dest="$workdir/$(basename "$input")"
  mkdir -p "$dest"
  collect "$input" "$dest"
  while IFS= read -r -d '' file; do
    # Static archives and object files are not loaded, so only executables and
    # shared libraries are checked.
    if is_elf "$file" \
      && readelf -hW "$file" | grep -qE 'Type: +(EXEC|DYN)'; then
      check_elf "$file" "$(basename "$input"):${file#"$dest"/}"
      checked=$((checked + 1))
    fi
  done < <(find "$dest" -type f -print0)
done

echo "checked $checked ELF files"
exit "$failed"
