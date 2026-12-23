// SPDX-FileCopyrightText: Copyright (c) Xronos Inc.
// SPDX-License-Identifier: BSD-3-Clause

/** @file */

#ifndef XRONOS_SDK_SHUTDOWN_HH
#define XRONOS_SDK_SHUTDOWN_HH

#include <cstdint>
#include <string>
#include <string_view>

#include "xronos/sdk/context.hh"
#include "xronos/sdk/detail/context_access.hh"
#include "xronos/sdk/detail/element.hh"
#include "xronos/sdk/element.hh"

namespace xronos::sdk {

namespace detail {

inline auto register_shutdown(std::string_view name, const ReactorContext& context) -> std::uint64_t {
  return register_with_location(context, [&]() -> std::uint64_t {
    // codeql::misra_deviation_next_line(xronos-allocation-sized-by-application)
    return get_backend(context).register_shutdown(std::string{name}, ContextAccess::get_parent_uid(context));
  });
}

} // namespace detail

/**
 * An event source that emits one event before execution ends.
 *
 * The reactions it triggers may run even if the reactor's startup reactions
 * did not.
 *
 * Can be used as a reaction @ref BaseReaction::Trigger "trigger", or as a
 * @ref BaseReaction::ShutdownEffect "shutdown effect" to stop the application.
 */
class Shutdown final : public Element {
public:
  /**
   * Constructor.
   *
   * Typically user code should not need to instantiate this directly, as each
   * reactor provides an instance via Reactor::shutdown().
   *
   * @param name The name of the element.
   * @param context The containing reactor's context.
   */
  Shutdown(std::string_view name, ReactorContext context)
      : Element{detail::register_shutdown(name, context), name, context} {}
};

} // namespace xronos::sdk

#endif // XRONOS_SDK_SHUTDOWN_HH
