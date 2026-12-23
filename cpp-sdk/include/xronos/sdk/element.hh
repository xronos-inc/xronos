// SPDX-FileCopyrightText: Copyright (c) Xronos Inc.
// SPDX-License-Identifier: BSD-3-Clause

/** @file */

#ifndef XRONOS_SDK_ELEMENT_HH
#define XRONOS_SDK_ELEMENT_HH

#include <concepts>
#include <cstdint>
#include <initializer_list>
#include <memory>
#include <ranges>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <variant>

#include "xronos/abi/backend.hh"
#include "xronos/abi/exceptions.hh"
#include "xronos/sdk/context.hh"
#include "xronos/sdk/detail/context_access.hh"
#include "xronos/sdk/detail/program_context.hh"
#include "xronos/sdk/detail/source_location.hh"

namespace xronos::sdk {

/**
 * Possible value types for an attribute.
 */
using AttributeValue = std::variant<std::string, bool, std::int64_t, double>;

/**
 * Exception that is thrown when creating an element with an invalid name.
 *
 * A name is invalid if it is empty, if it contains whitespace or any of
 * `. , / * $ ? # @`, or if it is already in use within the same container.
 */
// NOLINTNEXTLINE(readability-redundant-qualified-alias): Doxygen skips using-declarations.
using InvalidNameError = abi::InvalidNameError;

/**
 * Base class for all elements.
 *
 * An element is a named part of an application that the runtime tracks: a
 * port, a timer, a physical event, startup, shutdown, a reaction, a metric, or
 * a reactor. Its container is a reactor or the environment.
 *
 * Elements cannot be copied or moved.
 */
class Element {
public:
  /**
   * Get the element's name.
   *
   * @returns The element's name.
   */
  [[nodiscard]] auto name() const& noexcept -> const std::string& { return name_; }
  [[nodiscard]] auto name() const&& -> const std::string& = delete;

  /**
   * Get the element's fully qualified name.
   *
   * The fully qualified name (FQN) represents the containment hierarchy. It
   * consists of the containing reactor's FQN plus the element's name separated
   * by a `.`. For top-level reactors (those contained by the Environment), the FQN
   * is equal to the name.
   *
   * @returns The element's fully qualified name.
   */
  [[nodiscard]] auto fqn() const& noexcept -> const std::string& { return fqn_; }
  [[nodiscard]] auto fqn() const&& -> const std::string& = delete;

  /**
   * Get the element's unique ID.
   *
   * Returns an integer ID that is unique within an environment.
   */
  [[nodiscard]] auto uid() const noexcept -> std::uint64_t { return uid_; }

  /**
   * Annotate an element with an attribute.
   *
   * Adding the attribute only succeeds, if the given key has not been set
   * before on the same element. Elements inherit the attributes of their
   * container.
   *
   * See <a href="../../telemetry.html#attributes">Attributes</a> for more information.
   *
   * @param key The name of the attribute to add.
   * @param value The value of the attribute to add.
   * @returns `true` if the attribute was successfully added.
   * @throws ValidationError If called once execution has started.
   * @see add_attributes()
   */
  auto add_attribute(std::string_view key, const AttributeValue& value) -> bool {
    auto& backend = program_context_->backend();
    // codeql::misra_deviation_next_line(xronos-allocation-sized-by-application)
    const std::string key_string{key};
    return std::visit(
        [&](const auto& alternative) -> bool { return backend.add_attribute(uid_, key_string, alternative); }, value);
  }

  /**
   * Annotate an element with multiple attributes.
   *
   * Attributes apply per key. Each attribute is added only if its key has not
   * been set before on the same element. Attributes with rejected keys do not
   * prevent the remaining attributes from being added.
   *
   * See <a href="../../telemetry.html#attributes">Attributes</a> for more information.
   *
   * @tparam R Type of the range.
   * @param range Range of key-value-pairs to be added as attributes.
   * @returns `true` only if all attributes were successfully added.
   * @throws ValidationError If called once execution has started.
   * @see add_attribute()
   */
  template <std::ranges::input_range R>
    requires requires(std::ranges::range_value_t<R> pair) {
      { pair.first } -> std::convertible_to<std::string_view>;
      { pair.second } -> std::convertible_to<AttributeValue>;
    }
  auto add_attributes(const R& range) -> bool {
    bool success{true};
    for (const auto& attribute : range) {
      if (!add_attribute(attribute.first, attribute.second)) {
        success = false;
      }
    }
    return success;
  }

  /**
   * @overload
   *
   * @details Accepts an initializer list of key value pairs.
   */
  auto add_attributes(std::initializer_list<std::pair<std::string_view, AttributeValue>> attributes) -> bool {
    return add_attributes(
        std::span<const std::pair<std::string_view, AttributeValue>>(attributes.begin(), attributes.size()));
  }

  /** Virtual destructor. */
  virtual ~Element() = default;

  // The backend registers each element once under its uid, and reactions and
  // reactors register callbacks that refer to the object itself. A copy or a
  // move would leave two objects claiming one registration, and the callbacks
  // pointing at the moved-from object.
  /** @internal */
  Element(Element&&) = delete;
  /** @internal */
  Element(const Element&) = delete;
  /** @internal */
  auto operator=(Element&&) & -> Element& = delete;
  /** @internal */
  auto operator=(const Element&) & -> Element& = delete;

protected:
  /** @internal */
  // codeql::misra_deviation_begin(xronos-allocation-sized-by-application)
  Element(std::uint64_t uid, std::string_view name, const Context& context)
      : uid_{uid}
      , name_{name}
      , program_context_{detail::ContextAccess::get_program_context(context)} {
    auto& backend = program_context_->backend();
    fqn_ = backend.element_fqn(uid);
    backend.register_source_location(uid, detail::ContextAccess::get_source_location(context).to_abi());
  }
  // codeql::misra_deviation_end(xronos-allocation-sized-by-application)

  /** @internal */
  [[nodiscard]] auto program_context() const& noexcept -> const auto& { return program_context_; }
  [[nodiscard]] auto program_context() const&& -> const auto& = delete;

private:
  std::uint64_t uid_;
  std::string name_;
  std::string fqn_;
  std::shared_ptr<detail::ProgramContext> program_context_;
};

} // namespace xronos::sdk

#endif // XRONOS_SDK_ELEMENT_HH
