// SPDX-FileCopyrightText: Copyright (c) Xronos Inc.
// SPDX-License-Identifier: BSD-3-Clause

#ifndef XRONOS_CORE_ELEMENT_REGISTRY_HH
#define XRONOS_CORE_ELEMENT_REGISTRY_HH

#include <deque>
#include <functional>
#include <optional>
#include <ranges>
#include <string>
#include <string_view>
#include <unordered_set>

#include "nonstd/expected.hpp"
#include "xronos/core/element.hh"

namespace xronos::core {

// codeql::misra_deviation_next_line(xronos-allocation-sized-by-application)
class ElementRegistry {
public:
  // Returns an error if the name duplicates a sibling's or breaks the rule of
  // `check_name()`. Throws `std::out_of_range` if `parent_uid` names no
  // element.
  [[nodiscard]] auto add_new_element(std::string_view name, ElementType type,
                                     const std::optional<ElementID>& parent_uid)
      -> nonstd::expected<std::reference_wrapper<const Element>, std::string>;

  [[nodiscard]] auto get(ElementID uid) const& -> const Element& { return elements_.at(uid); }
  [[nodiscard]] auto get(ElementID uid) const&& -> const Element& = delete;
  [[nodiscard]] auto get_element_by_fqn(std::string_view fqn) const&& -> const Element& = delete;

  [[nodiscard]] auto contains(ElementID uid) const noexcept -> bool { return uid < elements_.size(); }

  [[nodiscard]] auto elements() const& noexcept { return std::views::all(elements_); }
  [[nodiscard]] auto elements() const&& = delete;

  template <class T> [[nodiscard]] auto elements_of_type() const& noexcept {
    return elements() |
           std::views::filter([](const auto& elem) -> auto { return std::holds_alternative<T>(elem.type); });
  }
  template <class T> [[nodiscard]] auto elements_of_type() const&& = delete;

private:
  // using a deque because it allows keeping reference to the elements
  std::deque<Element> elements_;
  // We use a std::string_view here to avoid storing full fqns in the set. This
  // is safe as long as we keep the underlying elements in the deque above and
  // never delete elements.
  std::unordered_set<std::string_view> fqns_;

  [[nodiscard]] auto compute_fqn(std::string_view name, const std::optional<ElementID>& parent_uid) const
      -> std::string;

  // Lookup by FQN is not efficient and should only be used in rare cases
  [[nodiscard]] auto get_element_by_fqn(std::string_view fqn) const& -> const Element&;
};

} // namespace xronos::core

#endif // XRONOS_CORE_ELEMENT_REGISTRY_HH
