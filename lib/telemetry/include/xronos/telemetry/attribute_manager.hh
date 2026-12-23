// SPDX-FileCopyrightText: Copyright (c) Xronos Inc.
// SPDX-License-Identifier: BSD-3-Clause

#ifndef XRONOS_TELEMETRY_ATTRIBUTE_MANAGER_HH
#define XRONOS_TELEMETRY_ATTRIBUTE_MANAGER_HH

#include <cstdint>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <tuple>
#include <unordered_map>
#include <variant>

#include "xronos/core/element.hh"
#include "xronos/core/element_registry.hh"

namespace xronos::telemetry {

/// A variant type that lists all possible attribute types.
// The order of types matters for the pybind11 bindings. See
// https://pybind11.readthedocs.io/en/stable/advanced/cast/stl.html#c-17-library-containers
using AttributeValue = std::variant<std::string, bool, std::int64_t, double>;

using AttributeMap = std::unordered_map<std::string, AttributeValue>;

/// The outcome of adding attributes to an `AttributeManager`.
enum class AddAttributeStatus : std::uint8_t {
  Added,
  /// The element already has an attribute with the key. The existing value
  /// stays.
  KeyExists,
  /// The manager is sealed and leaves its attributes unchanged.
  Sealed,
};

/** Stores the attributes of elements and resolves them through the element hierarchy.
 *
 * Each key is added once per element, and an added value never changes. After
 * `seal()`, the manager rejects every addition, so readers see a fixed set of
 * attributes. Any thread may add or read attributes. A mutex therefore guards
 * every member, and it orders each addition before or after the seal.
 */
class AttributeManager {
public:
  /** Add an attribute to the given element unless the element already has the key.
   *
   * Returns `Sealed` without a change once `seal()` has been called.
   */
  [[nodiscard]] auto add_attribute(std::uint64_t uid, std::string_view key, const AttributeValue& value)
      -> AddAttributeStatus;

  /** Add multiple attributes to the given element.
   *
   * Adds each key the element does not have yet. Returns `KeyExists` if the
   * element already had at least one of the keys. Returns `Sealed` without a
   * change once `seal()` has been called.
   */
  [[nodiscard]] auto add_attributes(std::uint64_t uid, AttributeMap attributes) -> AddAttributeStatus;

  /// Reject all further additions.
  void seal();

  /** Retrieve the attributes of the given element.
   *
   * This also includes all attributes of the element's containers. If a
   * attribute key is set for an element and one of its containers, then
   * the element's attribute value takes precedence.
   */
  template <class MapType, class ValueType>
  auto get_attributes_converted(std::uint64_t uid, const core::ElementRegistry& element_registry,
                                const std::function<ValueType(const AttributeValue&)>& convert) const -> MapType;

  auto get_attributes(std::uint64_t uid, const core::ElementRegistry& element_registry) const -> AttributeMap {
    // codeql::misra_deviation_begin(xronos-allocation-per-event)
    return get_attributes_converted<AttributeMap, AttributeValue>(uid, element_registry,
                                                                  [](const auto& value) -> auto { return value; });
    // codeql::misra_deviation_end(xronos-allocation-per-event)
  }

private:
  // codeql::misra_deviation_next_line(xronos-allocation-sized-by-application)
  std::unordered_map<std::uint64_t, AttributeMap> attribute_maps_{};
  mutable std::mutex mutex_{};
  bool sealed_{false};

  auto try_emplace_and_get_attribute_map(std::uint64_t uid) & -> AttributeMap&;

  template <class MapType, class ValueType>
  void collect_attributes_with_ancestors(std::uint64_t uid, const core::ElementRegistry& element_registry,
                                         const std::function<ValueType(const AttributeValue&)>& convert,
                                         MapType& result) const;
};

template <class MapType, class ValueType>
auto AttributeManager::get_attributes_converted(std::uint64_t uid, const core::ElementRegistry& element_registry,
                                                const std::function<ValueType(const AttributeValue&)>& convert) const
    -> MapType {
  // codeql::misra_deviation_begin(xronos-allocation-per-event)
  MapType attributes{};
  collect_attributes_with_ancestors(uid, element_registry, convert, attributes);
  return attributes;
  // codeql::misra_deviation_end(xronos-allocation-per-event)
}

template <class MapType, class ValueType>
void AttributeManager::collect_attributes_with_ancestors(std::uint64_t uid,
                                                         const core::ElementRegistry& element_registry,
                                                         const std::function<ValueType(const AttributeValue&)>& convert,
                                                         MapType& result) const {
  std::optional<core::ElementID> current_uid{uid};
  while (current_uid.has_value()) {
    {
      std::scoped_lock lock{mutex_};
      auto iterator = attribute_maps_.find(*current_uid);
      if (iterator != attribute_maps_.end()) {
        for (const auto& attribute : iterator->second) {
          // The walk visits an element before its parents, so a failed
          // insertion keeps the attribute of the nearer element.
          std::ignore = result.try_emplace(attribute.first, convert(attribute.second));
        }
      }
    }
    current_uid = element_registry.get(*current_uid).parent_uid;
  }
}

} // namespace xronos::telemetry

#endif // XRONOS_TELEMETRY_ATTRIBUTE_MANAGER_HH
