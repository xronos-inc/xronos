// SPDX-FileCopyrightText: Copyright (c) Xronos Inc.
// SPDX-License-Identifier: BSD-3-Clause

/** @file */

#ifndef XRONOS_SDK_REACTION_PROPERTIES_HH
#define XRONOS_SDK_REACTION_PROPERTIES_HH

#include <cstdint>
#include <functional>
#include <optional>
#include <string_view>
#include <type_traits>
#include <typeinfo>

#include "xronos/abi/exceptions.hh"
#include "xronos/sdk/context.hh"
#include "xronos/sdk/detail/source_location.hh"
#include "xronos/sdk/fwd.hh"
#include "xronos/sdk/time.hh"

namespace xronos::sdk {

namespace detail {

template <class ReactionClass>
  requires(std::is_base_of_v<BaseReaction, ReactionClass>)
auto add_reaction(Reactor& reactor, std::string_view name, std::optional<Duration> deadline,
                  detail::SourceLocationView source_location) -> ReactionClass&;

} // namespace detail

/**
 * Opaque data type used for constructing reactions.
 *
 * May not be constructed directly.
 *
 * @see Reactor::add_reaction()
 * @see BaseReaction::BaseReaction()
 */
class ReactionProperties {
  ReactionProperties(std::string_view name, std::uint32_t position, std::optional<Duration> deadline,
                     Reactor& container, const std::type_info* reactor_type, const ReactorContext& context)
      : name_(name)
      , container_(container)
      , reactor_type_(reactor_type)
      , context_(context)
      , position_(position)
      , deadline_(deadline) {}

  std::string_view name_;
  std::reference_wrapper<Reactor> container_;
  // The R of the Reaction<R> base of the reaction class these properties were
  // created for, or nullptr if the class has no such base.
  const std::type_info* reactor_type_;
  ReactorContext context_;
  std::uint32_t position_;
  std::optional<Duration> deadline_;

  // Returns the container as an R. Throws ValidationError unless these
  // properties were created for a reaction class whose Reaction<R> base names
  // exactly R. The comparison uses the static type R, not the dynamic type of
  // the container, so a constructor may call this.
  template <class R> [[nodiscard]] auto container_as() const& -> R& {
    if ((reactor_type_ == nullptr) || (*reactor_type_ != typeid(R))) {
      throw abi::ValidationError{
          "A Reaction<R> was constructed from ReactionProperties created for a reaction not declared for R."};
    }
    // detail::add_reaction stores R only after it has checked that the
    // container is an R whose Reactor base is the container itself.
    return static_cast<R&>(container_.get());
  }

  friend BaseReaction;
  template <class R> friend class Reaction;
  template <class ReactionClass>
    requires(std::is_base_of_v<BaseReaction, ReactionClass>)
  friend auto detail::add_reaction(Reactor& reactor, std::string_view name, std::optional<Duration> deadline,
                                   detail::SourceLocationView source_location) -> ReactionClass&;
};

} // namespace xronos::sdk

#endif // XRONOS_SDK_REACTION_PROPERTIES_HH
