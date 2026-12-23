// SPDX-FileCopyrightText: Copyright (c) Xronos Inc.
// SPDX-License-Identifier: BSD-3-Clause

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

#include "catch2/catch_test_macros.hpp"
#include "xronos/core/element.hh"
#include "xronos/core/element_registry.hh"
#include "xronos/telemetry/attribute_manager.hh"

using namespace xronos;

TEST_CASE("Single reactor", "[attribute manager]") {
  core::ElementRegistry element_registry{};
  telemetry::AttributeManager attribute_manager{};

  const core::Element& reactor = element_registry.add_new_element("reactor", core::ReactorTag{}, std::nullopt).value();

  SECTION("Attributes should be empty initially") {
    auto attributes = attribute_manager.get_attributes(reactor.uid, element_registry);
    REQUIRE(attributes.empty());
  }

  SECTION("Add some attributes individually") {
    using telemetry::AddAttributeStatus;
    REQUIRE(attribute_manager.add_attribute(reactor.uid, "foo", 42) == AddAttributeStatus::Added);
    REQUIRE(attribute_manager.add_attribute(reactor.uid, "bar", "bar") == AddAttributeStatus::Added);

    auto attributes = attribute_manager.get_attributes(reactor.uid, element_registry);
    REQUIRE(attributes.size() == 2);
    REQUIRE(std::get<std::int64_t>(attributes["foo"]) == 42);
    REQUIRE(std::get<std::string>(attributes["bar"]) == "bar");

    SECTION("Adding an existing key keeps the first value") {
      REQUIRE(attribute_manager.add_attribute(reactor.uid, "bar", "barrrr") == AddAttributeStatus::KeyExists);
      REQUIRE(attribute_manager.add_attribute(reactor.uid, "baz", 42.0) == AddAttributeStatus::Added);

      auto attributes = attribute_manager.get_attributes(reactor.uid, element_registry);
      REQUIRE(attributes.size() == 3);
      REQUIRE(std::get<std::int64_t>(attributes["foo"]) == 42);
      REQUIRE(std::get<std::string>(attributes["bar"]) == "bar");
      REQUIRE(std::get<double>(attributes["baz"]) == 42.0);
    }

    SECTION("A sealed manager rejects new attributes and keeps the existing ones") {
      attribute_manager.seal();
      REQUIRE(attribute_manager.add_attribute(reactor.uid, "baz", 42.0) == AddAttributeStatus::Sealed);
      REQUIRE(attribute_manager.add_attribute(reactor.uid, "bar", "barrrr") == AddAttributeStatus::Sealed);
      REQUIRE(attribute_manager.add_attributes(reactor.uid, {{"qux", true}}) == AddAttributeStatus::Sealed);

      auto attributes = attribute_manager.get_attributes(reactor.uid, element_registry);
      REQUIRE(attributes.size() == 2);
      REQUIRE(std::get<std::int64_t>(attributes["foo"]) == 42);
      REQUIRE(std::get<std::string>(attributes["bar"]) == "bar");
    }
  }

  SECTION("Add some attributes using a dict") {
    using telemetry::AddAttributeStatus;
    REQUIRE(attribute_manager.add_attributes(reactor.uid, {{"foo", 42}, {"bar", "bar"}}) == AddAttributeStatus::Added);

    auto attributes = attribute_manager.get_attributes(reactor.uid, element_registry);
    REQUIRE(attributes.size() == 2);
    REQUIRE(std::get<std::int64_t>(attributes["foo"]) == 42);
    REQUIRE(std::get<std::string>(attributes["bar"]) == "bar");

    SECTION("A dict with an existing key adds the new keys and keeps the first value") {
      REQUIRE(attribute_manager.add_attributes(reactor.uid, {{"bar", "barrrr"}, {"baz", 42.0}}) ==
              AddAttributeStatus::KeyExists);

      auto attributes = attribute_manager.get_attributes(reactor.uid, element_registry);
      REQUIRE(attributes.size() == 3);
      REQUIRE(std::get<std::int64_t>(attributes["foo"]) == 42);
      REQUIRE(std::get<std::string>(attributes["bar"]) == "bar");
      REQUIRE(std::get<double>(attributes["baz"]) == 42.0);
    }
  }
}

TEST_CASE("Hierarchy", "[attribute manager]") {
  core::ElementRegistry element_registry{};
  telemetry::AttributeManager attribute_manager{};

  const core::Element& top = element_registry.add_new_element("top", core::ReactorTag{}, std::nullopt).value();
  const core::Element& nested1 = element_registry.add_new_element("nested1", core::ReactorTag{}, top.uid).value();
  const core::Element& nested2 = element_registry.add_new_element("nested2", core::ReactorTag{}, top.uid).value();
  const core::Element& timer1 =
      element_registry.add_new_element("timer", core::PeriodicTimerTag{}, nested1.uid).value();
  const core::Element& timer2 =
      element_registry.add_new_element("timer", core::PeriodicTimerTag{}, nested2.uid).value();
  const core::Element& reaction1 =
      element_registry.add_new_element("reaction", core::ReactionTag{}, nested1.uid).value();
  const core::Element& reaction2 =
      element_registry.add_new_element("reaction", core::ReactionTag{}, nested2.uid).value();

  std::vector<std::uint64_t> uids{top.uid,    nested1.uid,   nested2.uid,  timer1.uid,
                                  timer2.uid, reaction1.uid, reaction2.uid};

  SECTION("Attributes should be empty initially") {
    for (auto uid : uids) {
      REQUIRE(attribute_manager.get_attributes(uid, element_registry).empty());
    }
  }

  SECTION("All elements inherit attributes from the top level") {
    REQUIRE(attribute_manager.add_attribute(top.uid, "foo", 42) == telemetry::AddAttributeStatus::Added);
    for (auto uid : uids) {
      auto attributes = attribute_manager.get_attributes(uid, element_registry);
      REQUIRE(attributes.size() == 1);
      REQUIRE(std::get<std::int64_t>(attributes["foo"]) == 42);
    }

    SECTION("Nested elements may define additional attributes") {
      REQUIRE(attribute_manager.add_attribute(nested1.uid, "bar", "one") == telemetry::AddAttributeStatus::Added);
      REQUIRE(attribute_manager.add_attribute(nested2.uid, "bar", "two") == telemetry::AddAttributeStatus::Added);

      auto top_attributes = attribute_manager.get_attributes(top.uid, element_registry);
      REQUIRE(top_attributes.size() == 1);
      REQUIRE(std::get<std::int64_t>(top_attributes["foo"]) == 42);

      for (auto uid : {nested1.uid, timer1.uid, reaction1.uid}) {
        auto attributes = attribute_manager.get_attributes(uid, element_registry);
        REQUIRE(attributes.size() == 2);
        REQUIRE(std::get<std::string>(attributes["bar"]) == "one");
      }
      for (auto uid : {nested2.uid, timer2.uid, reaction2.uid}) {
        auto attributes = attribute_manager.get_attributes(uid, element_registry);
        REQUIRE(attributes.size() == 2);
        REQUIRE(std::get<std::string>(attributes["bar"]) == "two");
      }

      SECTION("Nested elements may override their container's attributes") {
        REQUIRE(attribute_manager.add_attribute(timer1.uid, "bar", "timer") == telemetry::AddAttributeStatus::Added);
        REQUIRE(attribute_manager.add_attribute(timer2.uid, "bar", "timer") == telemetry::AddAttributeStatus::Added);
        REQUIRE(attribute_manager.add_attribute(nested1.uid, "foo", 1) == telemetry::AddAttributeStatus::Added);

        SECTION("Check that top is unmodified") {
          auto attributes = attribute_manager.get_attributes(top.uid, element_registry);
          REQUIRE(attributes.size() == 1);
          REQUIRE(std::get<std::int64_t>(attributes["foo"]) == 42);
        }
        SECTION("Check that nested1 uses overwritten value for 'foo'") {
          for (auto uid : {nested1.uid, timer1.uid, reaction1.uid}) {
            auto attributes = attribute_manager.get_attributes(uid, element_registry);
            REQUIRE(attributes.size() == 2);
            REQUIRE(std::get<std::int64_t>(attributes["foo"]) == 1);
          }
        }
        SECTION("Check that nested2 is unmodified") {
          for (auto uid : {nested2.uid, timer2.uid, reaction2.uid}) {
            auto attributes = attribute_manager.get_attributes(uid, element_registry);
            REQUIRE(attributes.size() == 2);
            REQUIRE(std::get<std::int64_t>(attributes["foo"]) == 42);
          }
        }
        SECTION("Check that timers use overwritten value for 'bar'") {
          for (auto uid : {timer1.uid, timer2.uid}) {
            auto attributes = attribute_manager.get_attributes(uid, element_registry);
            REQUIRE(std::get<std::string>(attributes["bar"]) == "timer");
          }
        }
        SECTION("Check that other elements are not modified") {
          for (auto uid : {nested1.uid, reaction1.uid, nested2.uid, reaction2.uid}) {
            auto attributes = attribute_manager.get_attributes(uid, element_registry);
            REQUIRE(std::get<std::string>(attributes["bar"]) != "timer");
          }
        }
      }
    }
  }
}
