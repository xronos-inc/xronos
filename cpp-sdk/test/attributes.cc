// SPDX-FileCopyrightText: Copyright (c) Xronos Inc.
// SPDX-License-Identifier: BSD-3-Clause

#include <string>
#include <utility>
#include <vector>

#include "xronos/sdk.hh"
#include "xronos/sdk/environment.hh"

#include "gtest/gtest.h"

namespace xronos::sdk::test {

namespace {

class EmptyReactor : public Reactor {
  using Reactor::Reactor;
  void assemble() final {}
};

} // namespace

TEST(attributes, AddAttributeRejectsDuplicateKey) {
  TestEnvironment env{};
  EmptyReactor reactor{"reactor", env.context()};

  EXPECT_TRUE(reactor.add_attribute("asil", std::string{"B"}));
  EXPECT_FALSE(reactor.add_attribute("asil", std::string{"D"}));
}

TEST(attributes, AddAttributesReportsDuplicateKey) {
  TestEnvironment env{};
  EmptyReactor reactor{"reactor", env.context()};

  ASSERT_TRUE(reactor.add_attribute("asil", std::string{"B"}));

  // The batch holds a duplicate of "asil", so it must report failure.
  EXPECT_FALSE(reactor.add_attributes({
      {"asil", std::string{"D"}},
      {"revision", 3.0},
  }));

  // Attributes apply per key: the non-duplicate "revision" was still added.
  EXPECT_FALSE(reactor.add_attribute("revision", 4.0));
}

TEST(attributes, AddAttributesRangeReportsDuplicateKey) {
  TestEnvironment env{};
  EmptyReactor reactor{"reactor", env.context()};

  const std::vector<std::pair<std::string, AttributeValue>> attributes{
      {"key", std::string{"value"}},
      {"key", std::string{"other"}},
  };
  EXPECT_FALSE(reactor.add_attributes(attributes));
}

TEST(attributes, AddAttributesSucceedsWithoutDuplicates) {
  TestEnvironment env{};
  EmptyReactor reactor{"reactor", env.context()};

  EXPECT_TRUE(reactor.add_attributes({
      {"asil", std::string{"B"}},
      {"revision", 3.0},
  }));
}

TEST(attributes, AddAttributeSucceedsDuringAssembly) {
  class AssemblingReactor : public Reactor {
  public:
    using Reactor::Reactor;

    [[nodiscard]] auto added() const noexcept -> bool { return added_; }

  private:
    bool added_{false};

    void assemble() final { added_ = add_attribute("asil", std::string{"B"}); }
  };

  TestEnvironment env{};
  AssemblingReactor reactor{"reactor", env.context()};

  env.execute();
  EXPECT_TRUE(reactor.added());
}

TEST(attributes, AddAttributeFromReactionThrowsValidationError) {
  class LateAttributeReactor : public Reactor {
    using Reactor::Reactor;

    class OnStartupReaction : public Reaction<LateAttributeReactor> {
      using Reaction<LateAttributeReactor>::Reaction;
      Trigger<void> startup_trigger_{self().startup(), context()};
      void handler() final { self().add_attribute("asil", std::string{"B"}); }
    };

    void assemble() final { add_reaction<OnStartupReaction>("on_startup"); }
  };

  TestEnvironment env{};
  LateAttributeReactor reactor{"reactor", env.context()};

  try {
    env.execute();
    FAIL() << "expected execute() to rethrow the ValidationError";
  } catch (const ValidationError& error) {
    EXPECT_STREQ(error.what(), "Attributes may not be added once execution has started.");
  }
}

} // namespace xronos::sdk::test
