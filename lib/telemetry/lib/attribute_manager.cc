// SPDX-FileCopyrightText: Copyright (c) Xronos Inc.
// SPDX-License-Identifier: BSD-3-Clause

#include "xronos/telemetry/attribute_manager.hh"

#include <cstdint>
#include <mutex>
#include <string_view>
#include <utility>

namespace xronos::telemetry {

auto AttributeManager::try_emplace_and_get_attribute_map(std::uint64_t uid) & -> AttributeMap& {
  // This retrieves the attribute map for the given element or creates an empty attribute map if it does not yet exist
  // codeql::misra_deviation_next_line(xronos-allocation-sized-by-application)
  auto result = attribute_maps_.try_emplace(uid, AttributeMap{});
  auto iterator = result.first; // try_emplace returns a tuple, the first entry is an iterator to the element
  return iterator->second;      // the element is a tuple of key and value; return the value
}

auto AttributeManager::add_attribute(std::uint64_t uid, std::string_view key, const AttributeValue& value)
    -> AddAttributeStatus {
  const std::scoped_lock lock{mutex_};
  if (sealed_) {
    return AddAttributeStatus::Sealed;
  }
  auto& current_attributes = try_emplace_and_get_attribute_map(uid);
  // codeql::misra_deviation_next_line(xronos-allocation-sized-by-application)
  const bool inserted = current_attributes.try_emplace(std::string{key}, value).second;
  return inserted ? AddAttributeStatus::Added : AddAttributeStatus::KeyExists;
}

auto AttributeManager::add_attributes(std::uint64_t uid, AttributeMap attributes) -> AddAttributeStatus {
  const std::scoped_lock lock{mutex_};
  if (sealed_) {
    return AddAttributeStatus::Sealed;
  }
  auto& current_attributes = try_emplace_and_get_attribute_map(uid);
  // `merge` leaves in `attributes` the entries whose keys the element already has.
  current_attributes.merge(attributes);
  return attributes.empty() ? AddAttributeStatus::Added : AddAttributeStatus::KeyExists;
}

void AttributeManager::seal() {
  const std::scoped_lock lock{mutex_};
  sealed_ = true;
}

} // namespace xronos::telemetry
