// SPDX-FileCopyrightText: Copyright (c) Xronos Inc.
// SPDX-License-Identifier: BSD-3-Clause

#ifndef XRONOS_TELEMETRY_TELEMETRY_HH
#define XRONOS_TELEMETRY_TELEMETRY_HH

#include <string>

#include "xronos/telemetry/metric.hh"
#include "xronos/telemetry/reaction.hh"

namespace xronos::telemetry {

// A string-valued attribute of the resource that a telemetry backend reports.
// codeql::misra_deviation_next_line(xronos-allocation-sized-by-application)
struct ResourceAttribute {
  std::string key;
  std::string value;
};

class TelemetryBackend {
public:
  TelemetryBackend() = default;
  virtual ~TelemetryBackend() = default;
  TelemetryBackend(const TelemetryBackend&) = delete;
  TelemetryBackend(TelemetryBackend&&) = delete;
  auto operator=(const TelemetryBackend&) & -> TelemetryBackend& = delete;
  auto operator=(TelemetryBackend&&) & -> TelemetryBackend& = delete;
  virtual void initialize() = 0;
  virtual auto reaction_span_logger() & -> ReactionSpanLogger& = 0;
  virtual auto metric_data_logger() & -> MetricDataLogger& = 0;
};

class NoopTelemetryBackend : public TelemetryBackend {
public:
  void initialize() final {}
  auto reaction_span_logger() & -> ReactionSpanLogger& final { return reaction_span_logger_; }
  auto metric_data_logger() & -> MetricDataLogger& final { return metric_data_logger_; }

private:
  NoopReactionSpanLogger reaction_span_logger_{};
  NoopMetricDataLogger metric_data_logger_{};
};

} // namespace xronos::telemetry

#endif
