// SPDX-FileCopyrightText: Copyright (c) Xronos Inc.
// SPDX-License-Identifier: BSD-3-Clause

#include <cstdint>
#include <string>
#include <variant>

#include "catch2/catch_test_macros.hpp"
#include "opentelemetry/sdk/resource/resource.h"
#include "opentelemetry/sdk/trace/tracer_provider.h"
#include "opentelemetry/trace/provider.h"
#include "xronos/core/element_registry.hh"
#include "xronos/telemetry/attribute_manager.hh"
#include "xronos/telemetry/otel/otel_telemetry_backend.hh"
#include "xronos/telemetry/telemetry.hh"

using namespace xronos;

namespace {

// The resource attributes of the tracer provider that the backend installed.
auto installed_resource_attributes() -> opentelemetry::sdk::resource::ResourceAttributes {
  const auto provider = opentelemetry::trace::Provider::GetTracerProvider();
  const auto* sdk_provider = dynamic_cast<const opentelemetry::sdk::trace::TracerProvider*>(provider.get());
  REQUIRE(sdk_provider != nullptr);
  return sdk_provider->GetResource().GetAttributes();
}

auto string_attribute(const opentelemetry::sdk::resource::ResourceAttributes& attributes, const std::string& key)
    -> std::string {
  return std::get<std::string>(attributes.at(key));
}

} // namespace

TEST_CASE("The resource holds the given resource attributes", "[otel telemetry backend]") {
  const core::ElementRegistry element_registry{};
  const telemetry::AttributeManager attribute_manager{};
  telemetry::otel::OtelTelemetryBackend backend{attribute_manager,
                                                element_registry,
                                                "app",
                                                "localhost:4317",
                                                "host",
                                                std::int64_t{42},
                                                {{.key = "example.key", .value = "example value"}}};
  backend.initialize();

  const auto attributes = installed_resource_attributes();
  REQUIRE(string_attribute(attributes, "example.key") == "example value");
  REQUIRE(string_attribute(attributes, "service.name") == "app");
  REQUIRE(string_attribute(attributes, "host.name") == "host");
  REQUIRE(std::get<std::int64_t>(attributes.at("process.pid")) == 42);
  REQUIRE_FALSE(string_attribute(attributes, "deployment.id").empty());
}

TEST_CASE("A resource attribute does not replace an attribute of the backend", "[otel telemetry backend]") {
  const core::ElementRegistry element_registry{};
  const telemetry::AttributeManager attribute_manager{};
  telemetry::otel::OtelTelemetryBackend backend{
      attribute_manager,
      element_registry,
      "app",
      "localhost:4317",
      "host",
      std::int64_t{42},
      {{.key = "service.name", .value = "other"}, {.key = "deployment.id", .value = "fixed"}}};
  backend.initialize();

  const auto attributes = installed_resource_attributes();
  REQUIRE(string_attribute(attributes, "service.name") == "app");
  REQUIRE(string_attribute(attributes, "deployment.id") != "fixed");
}
