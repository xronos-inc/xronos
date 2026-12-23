// SPDX-FileCopyrightText: Copyright (c) Xronos Inc.
// SPDX-License-Identifier: BSD-3-Clause

#ifndef XRONOS_SDK_DETAIL_CONTEXT_ACCESS_HH
#define XRONOS_SDK_DETAIL_CONTEXT_ACCESS_HH

#include <cstdint>
#include <memory>
#include <optional>
#include <variant>

#include "xronos/sdk/context.hh"
#include "xronos/sdk/detail/program_context.hh"
#include "xronos/sdk/detail/source_location.hh"

namespace xronos::sdk::detail {

// The overloads that take a Context apply std::visit to it, which throws
// std::bad_variant_access if user code has made the Context valueless through
// an emplace that throws. Those overloads are therefore not noexcept.
struct ContextAccess {
  [[nodiscard]] static auto create_environment_context(const std::shared_ptr<ProgramContext>& program_context,
                                                       SourceLocationView source_location) noexcept
      -> EnvironmentContext {
    return {program_context, source_location};
  }
  [[nodiscard]] static auto create_reactor_context(const std::shared_ptr<ProgramContext>& program_context,
                                                   std::uint64_t reactor_uid,
                                                   SourceLocationView source_location) noexcept -> ReactorContext {
    return {program_context, reactor_uid, source_location};
  }

  [[nodiscard]] static auto get_parent_uid(const Context& context) -> std::optional<std::uint64_t> {
    return std::visit([](const auto& ctx) -> std::optional<std::uint64_t> { return get_parent_uid(ctx); }, context);
  }

  [[nodiscard]] static auto get_parent_uid([[maybe_unused]] const EnvironmentContext& context) noexcept
      -> std::nullopt_t {
    return std::nullopt;
  }

  [[nodiscard]] static auto get_parent_uid(const ReactorContext& context) noexcept -> std::uint64_t {
    return context.parent_uid_;
  }

  [[nodiscard]] static auto get_program_context(const EnvironmentContext& context) noexcept
      -> const std::shared_ptr<ProgramContext>& {
    return context.program_context_;
  }
  [[nodiscard]] static auto get_program_context(const ReactorContext& context) noexcept
      -> const std::shared_ptr<ProgramContext>& {
    return context.program_context_;
  }
  [[nodiscard]] static auto get_program_context(const Context& context) -> const std::shared_ptr<ProgramContext>& {
    return std::visit([](auto& ctx) -> const auto& { return get_program_context(ctx); }, context);
  }

  [[nodiscard]] static auto get_source_location(const EnvironmentContext& context) noexcept
      -> detail::SourceLocationView {
    return context.source_location_;
  }
  [[nodiscard]] static auto get_source_location(const ReactorContext& context) noexcept -> detail::SourceLocationView {
    return context.source_location_;
  }
  [[nodiscard]] static auto get_source_location(const Context& context) -> detail::SourceLocationView {
    return std::visit([](auto& ctx) { return get_source_location(ctx); }, context);
  }
};

} // namespace xronos::sdk::detail

#endif // XRONOS_SDK_DETAIL_CONTEXT_ACCESS_HH
