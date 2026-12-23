// SPDX-FileCopyrightText: Copyright (c) Xronos Inc.
// SPDX-License-Identifier: BSD-3-Clause

#include "xronos/core/element_registry.hh"

#include <functional>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>
#include <utility>

#include "fmt/format.h"
#include "nonstd/expected.hpp"
#include "xronos/core/element.hh"
#include "xronos/core/name.hh"

namespace xronos::core {

auto ElementRegistry::add_new_element(std::string_view name, ElementType type,
                                      const std::optional<ElementID>& parent_uid)
    -> nonstd::expected<std::reference_wrapper<const Element>, std::string> {
  if (check_name(name).has_value()) {
    return nonstd::make_unexpected(
        fmt::format("Cannot create the {} \"{}\": element names must be non-empty and must not contain "
                    "whitespace or any of \"{}\".",
                    core::element_type_as_string(type), name, forbidden_name_characters));
  }

  ElementID uid = elements_.size();
  std::string fqn = compute_fqn(name, parent_uid);

  if (fqns_.contains(fqn)) {
    return nonstd::make_unexpected(fmt::format("Cannot create the {} \"{}\" as there already is a {} with this name.",
                                               core::element_type_as_string(type), fqn,
                                               core::element_type_as_string(get_element_by_fqn(fqn).type)));
  }

  // preferring push_back() here over emplace_back() as it allows for
  // aggregate initialization with designated initializers
  // codeql::misra_deviation_begin(xronos-allocation-sized-by-application)
  elements_.push_back(Element{
      .name = std::string{name},
      .fqn = std::move(fqn),
      .uid = uid,
      .parent_uid = parent_uid,
      .type = std::move(type),
  });
  // codeql::misra_deviation_end(xronos-allocation-sized-by-application)
  const auto& element = elements_.back();
  try {
    std::ignore = fqns_.insert(element.fqn);
  } catch (...) {
    // An element missing from `fqns_` would let a later registration reuse
    // its FQN.
    elements_.pop_back();
    throw;
  }
  return element;
}

auto ElementRegistry::get_element_by_fqn(std::string_view fqn) const& -> const Element& {
  for (const Element& element : elements()) {
    if (element.fqn == fqn) {
      return element;
    }
  }
  throw std::out_of_range{fmt::format("\"{}\" does not refer to a known element", fqn)};
}

auto ElementRegistry::compute_fqn(std::string_view name, const std::optional<ElementID>& parent_uid) const
    -> std::string {
  if (!parent_uid.has_value()) {
    // codeql::misra_deviation_next_line(xronos-allocation-sized-by-application)
    return std::string{name};
  }

  std::string_view parent_fqn = this->get(parent_uid.value()).fqn;
  return fmt::format("{}.{}", parent_fqn, name);
}

} // namespace xronos::core
