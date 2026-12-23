// SPDX-FileCopyrightText: Copyright (c) Xronos Inc.
// SPDX-License-Identifier: BSD-3-Clause

#include "xronos/telemetry/otel/otel_telemetry_backend.hh"

#include <chrono>
#include <cstdint>
#include <ios>
#include <limits>
#include <memory>
#include <random>
#include <sstream>
#include <string_view>
#include <tuple>
#include <utility>
#include <vector>

#include "opentelemetry/exporters/otlp/otlp_grpc_exporter_factory.h"
#include "opentelemetry/exporters/otlp/otlp_grpc_exporter_options.h"
#include "opentelemetry/sdk/resource/resource.h"
#include "opentelemetry/sdk/trace/batch_span_processor_factory.h"
#include "opentelemetry/sdk/trace/batch_span_processor_options.h"
#include "opentelemetry/sdk/trace/tracer_provider_factory.h"
#include "opentelemetry/semconv/incubating/deployment_attributes.h"
#include "opentelemetry/semconv/incubating/host_attributes.h"
#include "opentelemetry/semconv/incubating/process_attributes.h"
#include "opentelemetry/semconv/service_attributes.h"
#include "opentelemetry/trace/noop.h"
#include "opentelemetry/trace/provider.h"
#include "xronos/telemetry/telemetry.hh"

namespace xronos::telemetry::otel {

namespace {

constexpr auto BATCH_EXPORT_INTERVAL = std::chrono::milliseconds(500);

auto create_exporter(std::string_view endpoint) {
  using opentelemetry::exporter::otlp::OtlpGrpcExporterFactory;
  using opentelemetry::exporter::otlp::OtlpGrpcExporterOptions;
  OtlpGrpcExporterOptions options{};
  options.endpoint = endpoint;
  options.use_ssl_credentials = endpoint.starts_with("https://");
  return OtlpGrpcExporterFactory::Create(options);
}

auto create_span_processor(std::string_view endpoint) {
  auto exporter = create_exporter(endpoint);
  using opentelemetry::sdk::trace::BatchSpanProcessorFactory;
  using opentelemetry::sdk::trace::BatchSpanProcessorOptions;
  BatchSpanProcessorOptions options{};
  options.schedule_delay_millis = BATCH_EXPORT_INTERVAL;
  return BatchSpanProcessorFactory::Create(std::move(exporter), options);
}

auto get_deployment_id() -> std::string {
  auto time = std::chrono::system_clock::now();
  std::int64_t time_since_epoch_ns = time.time_since_epoch() / std::chrono::nanoseconds(1);
  std::random_device platform_rng;
  // XOR with the current time in case the platform RNG does not provide the required randomness.
  // random_device's behavior is underspecified and has even been a fixed constant in at least one case:
  // https://gcc.gnu.org/bugzilla/show_bug.cgi?id=85494
  std::mt19937 rng{static_cast<std::mt19937::result_type>(platform_rng() ^ static_cast<uint32_t>(time_since_epoch_ns))};
  std::uniform_int_distribution<uint64_t> dist{std::numeric_limits<uint64_t>::min(),
                                               std::numeric_limits<uint64_t>::max()};
  auto random_id = dist(rng);
  // codeql::misra_deviation_next_line(xronos-allocation-sized-by-application)
  std::ostringstream oss;
  oss << std::hex << random_id;
  random_id = dist(rng);
  oss << std::hex << random_id;
  return oss.str();
}

// The backend's own attributes take precedence over an extra attribute with
// the same key, as the updating resource does in OTel's `Resource::Merge`.
auto create_resource(std::string_view application_name, std::string_view hostname, std::int64_t pid,
                     const std::vector<ResourceAttribute>& extra_resource_attributes) {
  using opentelemetry::sdk::resource::Resource;
  using opentelemetry::sdk::resource::ResourceAttributes;
  namespace semconv = opentelemetry::semconv;
  ResourceAttributes attributes{};
  for (const auto& attribute : extra_resource_attributes) {
    std::ignore = attributes.SetAttribute(attribute.key, std::string_view{attribute.value});
  }
  std::ignore = attributes.SetAttribute(semconv::service::kServiceName, application_name);
  std::ignore = attributes.SetAttribute(semconv::deployment::kDeploymentId, get_deployment_id());
  std::ignore = attributes.SetAttribute(semconv::process::kProcessPid, pid);
  std::ignore = attributes.SetAttribute(semconv::host::kHostName, hostname);
  return Resource::Create(attributes);
}

} // namespace

void OtelTelemetryBackend::initialize() {
  using opentelemetry::sdk::trace::TracerProviderFactory;
  using opentelemetry::trace::Provider;
  auto processor = create_span_processor(endpoint_);
  auto resource = create_resource(application_name_, hostname_, pid_, extra_resource_attributes_);
  auto tracer_provider = TracerProviderFactory::Create(std::move(processor), resource);
  Provider::SetTracerProvider(std::move(tracer_provider));
}

OtelTelemetryBackend::~OtelTelemetryBackend() {
  using opentelemetry::trace::NoopTracerProvider;
  using opentelemetry::trace::Provider;
  // This will destroy the previously configured trace provider and flush all pending data
  // codeql::misra_deviation_next_line(xronos-allocation-sized-by-application)
  Provider::SetTracerProvider(std::make_shared<NoopTracerProvider>());
}

} // namespace xronos::telemetry::otel
