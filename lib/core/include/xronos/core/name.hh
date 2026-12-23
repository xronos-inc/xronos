// SPDX-FileCopyrightText: Copyright (c) Xronos Inc.
// SPDX-License-Identifier: BSD-3-Clause

#ifndef XRONOS_CORE_NAME_HH
#define XRONOS_CORE_NAME_HH

#include <optional>
#include <string>
#include <string_view>

namespace xronos::core {

// The characters a name must not contain, besides ASCII whitespace. The dot
// joins names into fully qualified names, so a name containing one would make
// those paths ambiguous. The other characters carry syntax where fully
// qualified names serve as addresses: assignment lists join them with commas,
// and network key expressions reserve the rest. An application name becomes a
// segment of those key expressions as well.
inline constexpr std::string_view forbidden_name_characters{".,/*$?#@"};

// Checks `name` against the rule for element and application names: a name
// is non-empty and contains neither ASCII whitespace nor any of
// `forbidden_name_characters`. Returns why `name` breaks the rule, phrased to
// follow "<subject> '<name>' ", as in "must not contain '*'". Returns
// std::nullopt for a legal name.
[[nodiscard]] auto check_name(std::string_view name) -> std::optional<std::string>;

} // namespace xronos::core

#endif // XRONOS_CORE_NAME_HH
