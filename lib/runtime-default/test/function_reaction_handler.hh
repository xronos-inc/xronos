// SPDX-FileCopyrightText: Copyright (c) Xronos Inc.
// SPDX-License-Identifier: BSD-3-Clause

#ifndef XRONOS_RUNTIME_DEFAULT_TESTING_FUNCTION_REACTION_HANDLER_HH
#define XRONOS_RUNTIME_DEFAULT_TESTING_FUNCTION_REACTION_HANDLER_HH

#include <functional>
#include <utility>

#include "xronos/abi/backend.hh"

namespace xronos::runtime::default_::testing {

// Adapts a callable to abi::ReactionHandler, so that a test can give a
// reaction its body as a lambda. The function must be non-empty.
class FunctionReactionHandler final : public abi::ReactionHandler {
public:
  explicit FunctionReactionHandler(std::function<void()> handler)
      : handler_{std::move(handler)} {}
  void invoke() final { handler_(); }

private:
  std::function<void()> handler_;
};

} // namespace xronos::runtime::default_::testing

#endif // XRONOS_RUNTIME_DEFAULT_TESTING_FUNCTION_REACTION_HANDLER_HH
