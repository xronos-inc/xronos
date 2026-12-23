// SPDX-FileCopyrightText: Copyright (c) Xronos Inc.
// SPDX-License-Identifier: BSD-3-Clause

#include <cassert>
#include <csignal>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <string_view>
#include <tuple>
#include <unordered_map>
#include <utility>

#include "pybind11/cast.h"
#include "pybind11/chrono.h"     // IWYU pragma: keep
#include "pybind11/functional.h" // IWYU pragma: keep
#include "pybind11/gil.h"
#include "pybind11/pybind11.h"
#include "pybind11/pytypes.h"
#include "pybind11/stl.h" // IWYU pragma: keep

#include "xronos/sdk.hh"
#include "xronos/sdk/context.hh"
#include "xronos/sdk/detail/source_location.hh"
#include "xronos/sdk/element.hh"
#include "xronos/sdk/periodic_timer.hh"
#include "xronos/sdk/port.hh"
#include "xronos/sdk/reaction.hh"
#include "xronos/sdk/shutdown.hh"
#include "xronos/sdk/startup.hh"
#include "xronos/sdk/time.hh"

using xronos::sdk::AttributeValue;
using xronos::sdk::BaseReaction;
using xronos::sdk::Context;
using xronos::sdk::Duration;
using xronos::sdk::Element;
using xronos::sdk::Environment;
using xronos::sdk::EnvironmentContext;
using xronos::sdk::InputPort;
using xronos::sdk::InvalidNameError;
using xronos::sdk::Metric;
using xronos::sdk::OutputPort;
using xronos::sdk::PeriodicTimer;
using xronos::sdk::PhysicalEvent;
using xronos::sdk::ProgrammableTimer;
using xronos::sdk::ReactionContext;
using xronos::sdk::Reactor;
using xronos::sdk::ReactorContext;
using xronos::sdk::Shutdown;
using xronos::sdk::Startup;
using xronos::sdk::ValidationError;
namespace detail = xronos::sdk::detail;
namespace py = pybind11;

// Helper class that wraps arbitrary Python objects for handling in C++.
class GilWrapper {
private:
  py::object object_;

public:
  // This is called from Python and we should already hold the GIL
  explicit GilWrapper(py::object object)
      : object_{std::move(object)} {}

  ~GilWrapper() {
    // This is called from C++ and we need to acquire the GIL
    py::gil_scoped_acquire acquire;
    auto ref = object_.release();
    ref.dec_ref();
  }

  GilWrapper(const GilWrapper&) = delete;
  GilWrapper(GilWrapper&&) = default;
  auto operator=(const GilWrapper&) & -> GilWrapper& = delete;
  auto operator=(GilWrapper&&) & -> GilWrapper& = default;

  // This must be called while holding the GIL
  [[nodiscard]] auto get() const -> py::object { return object_; }
};

class PyReaction : public BaseReaction {
public:
  using BaseReaction::BaseReaction;
  using BaseReaction::context;
  using BaseReaction::current_time;
  using BaseReaction::deadline;
  using BaseReaction::elapsed_time;
  using BaseReaction::is_before_deadline;
  using BaseReaction::lag;
  using BaseReaction::MetricEffect;
  using BaseReaction::PortEffect;
  using BaseReaction::ProgrammableTimerEffect;
  using BaseReaction::ShutdownEffect;
  using BaseReaction::slack;
  using BaseReaction::Trigger;

  void set_handler(std::function<void()> handler) noexcept {
    assert(handler_ == nullptr);
    handler_ = std::move(handler);
  }

private:
  void handler() final {
    assert(handler_ != nullptr);
    handler_();
  }

  std::function<void()> handler_{nullptr};
};

class PyEnvironment : public Environment {
public:
  // Replaces Python's signal handler with the default handler and restores
  // Python's handler when destructed. This ensures that Ctrl+C aborts the
  // program immediately, but it does not raise a KeyboardInterrupt while a
  // Xronos application is running.
  class SigintHandler {
  public:
    SigintHandler()
        : python_sigint_handler(signal(SIGINT, SIG_DFL)) {}
    ~SigintHandler() {
      // Restore the Python handler
      std::ignore = signal(SIGINT, python_sigint_handler);
    }
    SigintHandler(const SigintHandler&) = delete;
    SigintHandler(SigintHandler&&) = delete;
    void operator=(const SigintHandler&) & = delete;
    void operator=(SigintHandler&&) & = delete;

  private:
    void (*python_sigint_handler)(int){nullptr};
  };

  PyEnvironment(bool fast, bool render_reactor_graph, Duration timeout = Duration::max())
      : Environment(fast, timeout, render_reactor_graph) {}

  void execute() {
    py::gil_scoped_release release;
    SigintHandler sigint_handler{}; // acts as a scoped guard
    Environment::execute();
  }
};

class PyReactor : public Reactor {
public:
  PyReactor(std::string_view name, Context parent_context, std::function<void()> assemble_callback)
      : Reactor{name, parent_context}
      , assemble_callback_{std::move(assemble_callback)} {}

  using Reactor::context;
  using Reactor::shutdown;
  using Reactor::startup;

  static auto add_reaction(Reactor& reactor, std::string_view name, std::optional<Duration> deadline,
                           detail::SourceLocationView location) -> const PyReaction& {
    return detail::add_reaction<PyReaction>(reactor, name, deadline, location);
  }

  void connect(const InputPort<GilWrapper>& from, const InputPort<GilWrapper>& to) { Reactor::connect(from, to); }
  void connect(const OutputPort<GilWrapper>& from, const InputPort<GilWrapper>& to) { Reactor::connect(from, to); }
  void connect(const OutputPort<GilWrapper>& from, const OutputPort<GilWrapper>& to) { Reactor::connect(from, to); }
  void connect(const InputPort<GilWrapper>& from, const InputPort<GilWrapper>& to, Duration delay) {
    Reactor::connect(from, to, delay);
  }
  void connect(const OutputPort<GilWrapper>& from, const InputPort<GilWrapper>& to, Duration delay) {
    Reactor::connect(from, to, delay);
  }
  void connect(const OutputPort<GilWrapper>& from, const OutputPort<GilWrapper>& to, Duration delay) {
    Reactor::connect(from, to, delay);
  }

private:
  void assemble() final { assemble_callback_(); }

  std::function<void()> assemble_callback_;
};

PYBIND11_MODULE(_cpp_sdk, mod, py::mod_gil_not_used()) {
  mod.doc() = "Python bindings for the Xronos C++ SDK";

  auto validation_error = py::register_exception<ValidationError>(mod, "ValidationError");
  validation_error.doc() = "Exception that is thrown when an application reaches an invalid state.";
  // Overwriting the module ensures that Python tracebacks show
  // `xronos.ValidationError` instead of `xronos._cpp_sdk.ValidationError` when
  // the exception is thrown.
  validation_error.attr("__module__") = "xronos";

  auto invalid_name_error = py::register_exception<InvalidNameError>(mod, "InvalidNameError");
  // The character list is an RST inline literal (double backticks). Sphinx
  // renders this docstring, and a bare `*` would open inline emphasis that
  // never closes, which fails the docs build.
  invalid_name_error.doc() = "Exception that is thrown when creating an element with an invalid name: one that is "
                             "empty, contains whitespace or any of ``.,/*$?#@``, or is already in use within the same "
                             "container.";
  invalid_name_error.attr("__module__") = "xronos";

  py::class_<detail::SourceLocationView>(mod, "SourceLocation")
      .def(py::init<std::string_view, std::string_view, std::uint32_t, std::uint32_t, std::uint32_t, std::uint32_t>(),
           py::arg("file_"), py::arg("function"), py::arg("start_line"), py::arg("end_line"), py::arg("start_column"),
           py::arg("end_column"))
      .def_readonly("file_", &detail::SourceLocationView::file)
      .def_readonly("function", &detail::SourceLocationView::function)
      .def_readonly("start_line", &detail::SourceLocationView::start_line)
      .def_readonly("end_line", &detail::SourceLocationView::end_line)
      .def_readonly("start_column", &detail::SourceLocationView::start_column)
      .def_readonly("end_column", &detail::SourceLocationView::end_column);

  py::class_<EnvironmentContext>(mod, "EnvironmentContext");
  py::class_<ReactorContext>(mod, "ReactorContext");

  py::class_<Environment>(mod, "BaseEnvironment");

  py::class_<PyEnvironment, Environment>(mod, "Environment")
      .def(py::init<bool, bool>(), py::arg("fast"), py::arg("render_reactor_graph"))
      .def(py::init<bool, bool, Duration>(), py::arg("fast"), py::arg("render_reactor_graph"), py::arg("timeout"))
      .def("execute", &PyEnvironment::execute)
      .def("enable_telemetry", &PyEnvironment::enable_telemetry, py::arg("application_name"), py::arg("endpoint"))
      .def("connect",
           static_cast<void (Environment::*)(const InputPort<GilWrapper>&, const InputPort<GilWrapper>&)>(
               &Environment::connect),
           py::arg("from_"), py::arg("to"))
      .def("connect",
           static_cast<void (Environment::*)(const OutputPort<GilWrapper>&, const OutputPort<GilWrapper>&)>(
               &Environment::connect),
           py::arg("from_"), py::arg("to"))
      .def("connect",
           static_cast<void (Environment::*)(const OutputPort<GilWrapper>&, const InputPort<GilWrapper>&)>(
               &Environment::connect),
           py::arg("from_"), py::arg("to"))
      .def("connect_delayed",
           static_cast<void (Environment::*)(const InputPort<GilWrapper>&, const InputPort<GilWrapper>&, Duration)>(
               &Environment::connect),
           py::arg("from_"), py::arg("to"), py::arg("delay"))
      .def("connect_delayed",
           static_cast<void (Environment::*)(const OutputPort<GilWrapper>&, const OutputPort<GilWrapper>&, Duration)>(
               &Environment::connect),
           py::arg("from_"), py::arg("to"), py::arg("delay"))
      .def("connect_delayed",
           static_cast<void (Environment::*)(const OutputPort<GilWrapper>&, const InputPort<GilWrapper>&, Duration)>(
               &Environment::connect),
           py::arg("from_"), py::arg("to"), py::arg("delay"))
      .def("context", py::overload_cast<detail::SourceLocationView>(&PyEnvironment::context),
           py::arg("source_location"));

  py::class_<Element>(mod, "Element")
      .def_property_readonly("name", [](const Element& self) -> const std::string& { return self.name(); })
      .def_property_readonly("fqn", [](const Element& self) -> const std::string& { return self.fqn(); })
      .def("add_attribute", &Element::add_attribute)
      .def("add_attributes", &Element::add_attributes<std::unordered_map<std::string, AttributeValue>>);

  py::class_<Reactor, Element>(mod, "BaseReactor");

  auto reactor_class = py::class_<PyReactor, Reactor>(mod, "Reactor")
                           .def(py::init<std::string_view, EnvironmentContext, std::function<void()>>(),
                                py::arg("name"), py::arg("context"), py::arg("assemble_callback"))
                           .def(py::init<std::string_view, ReactorContext, std::function<void()>>(), py::arg("name"),
                                py::arg("context"), py::arg("assemble_callback"));

  reactor_class.def_property_readonly("startup", [](const PyReactor& self) -> const Startup& { return self.startup(); })
      .def_property_readonly("shutdown", [](PyReactor& self) -> Shutdown& { return self.shutdown(); })
      .def("add_reaction", &PyReactor::add_reaction, py::return_value_policy::reference, py::arg("name"),
           py::arg("deadline"), py::arg("source_location"))
      .def("connect",
           py::overload_cast<const InputPort<GilWrapper>&, const InputPort<GilWrapper>&>(&PyReactor::connect),
           py::arg("from_"), py::arg("to"))
      .def("connect",
           py::overload_cast<const OutputPort<GilWrapper>&, const OutputPort<GilWrapper>&>(&PyReactor::connect),
           py::arg("from_"), py::arg("to"))
      .def("connect",
           py::overload_cast<const OutputPort<GilWrapper>&, const InputPort<GilWrapper>&>(&PyReactor::connect),
           py::arg("from_"), py::arg("to"))
      .def("connect_delayed",
           py::overload_cast<const InputPort<GilWrapper>&, const InputPort<GilWrapper>&, Duration>(&PyReactor::connect),
           py::arg("from_"), py::arg("to"), py::arg("delay"))
      .def("connect_delayed",
           py::overload_cast<const OutputPort<GilWrapper>&, const OutputPort<GilWrapper>&, Duration>(
               &PyReactor::connect),
           py::arg("from_"), py::arg("to"), py::arg("delay"))
      .def(
          "connect_delayed",
          py::overload_cast<const OutputPort<GilWrapper>&, const InputPort<GilWrapper>&, Duration>(&PyReactor::connect),
          py::arg("from_"), py::arg("to"), py::arg("delay"))
      .def("context", py::overload_cast<detail::SourceLocationView>(&PyReactor::context), py::arg("source_location"));

  py::class_<Startup, Element>(mod, "Startup");

  py::class_<Shutdown, Element>(mod, "Shutdown");

  py::class_<PeriodicTimer, Element>(mod, "PeriodicTimer")
      .def(py::init<std::string_view, ReactorContext, Duration, Duration>(), py::arg("name"), py::arg("context"),
           py::arg("period"), py::arg("offset"))
      .def("offset", [](const PeriodicTimer& self) -> const Duration& { return self.offset(); })
      .def("period", [](const PeriodicTimer& self) -> const Duration& { return self.period(); })
      .def("set_offset", &detail::set_timer_offset, py::arg("offset"))
      .def("set_period", &detail::set_timer_period, py::arg("period"));

  py::class_<InputPort<GilWrapper>, Element>(mod, "InputPort")
      .def(py::init<std::string_view, ReactorContext>(), py::arg("name"), py::arg("context"));

  py::class_<OutputPort<GilWrapper>, Element>(mod, "OutputPort")
      .def(py::init<std::string_view, ReactorContext>(), py::arg("name"), py::arg("context"));

  py::class_<ProgrammableTimer<GilWrapper>, Element>(mod, "ProgrammableTimer")
      .def(py::init<std::string_view, ReactorContext>(), py::arg("name"), py::arg("context"));

  py::class_<PhysicalEvent<GilWrapper>, Element>(mod, "PhysicalEvent")
      .def(py::init<std::string_view, ReactorContext>(), py::arg("name"), py::arg("context"))
      .def(
          "trigger",
          // The status crosses as its frozen integer value; the Python layer
          // wraps it in its own enum.
          [](PhysicalEvent<GilWrapper>& event, const py::object& value) {
            return static_cast<int>(event.trigger(GilWrapper{value}));
          },
          py::arg("value"));

  py::class_<Metric, Element>(mod, "Metric")
      .def(py::init<std::string_view, ReactorContext, std::string_view, std::string_view>(), py::arg("name"),
           py::arg("context"), py::arg("description"), py::arg("unit"))
      .def_property_readonly("description", [](const Metric& self) -> const std::string& { return self.description(); })
      .def_property_readonly("unit", [](const Metric& self) -> const std::string& { return self.unit(); });

  py::class_<ReactionContext>(mod, "ReactionContext");

  py::class_<BaseReaction, Element>(mod, "BaseReaction");

  py::class_<PyReaction, BaseReaction>(mod, "Reaction")
      .def("set_handler", &PyReaction::set_handler, py::arg("handler"))
      .def("context", &PyReaction::context)
      .def("lag", &PyReaction::lag)
      .def("current_time", &PyReaction::current_time)
      .def("elapsed_time", &PyReaction::elapsed_time)
      .def("deadline", &PyReaction::deadline)
      .def("slack",
           [](const PyReaction& reaction) -> py::object {
             auto slack = reaction.slack();
             // When there is no deadline, the SDK reports Duration::max() as a
             // sentinel for "unbounded". Translate this to the idiomatic Python
             // sentinel datetime.timedelta.max. The comparison is exact since
             // this is the only case that yields Duration::max().
             if (slack == Duration::max()) {
               return py::module_::import("datetime").attr("timedelta").attr("max");
             }
             return py::cast(slack);
           })
      .def("is_before_deadline", &PyReaction::is_before_deadline);

  py::class_<PyReaction::Trigger<void>>(mod, "VoidTrigger")
      .def(py::init<const PeriodicTimer&, ReactionContext>(), py::arg("trigger"), py::arg("context"))
      .def(py::init<const Startup&, ReactionContext>(), py::arg("trigger"), py::arg("context"))
      .def(py::init<const Shutdown&, ReactionContext>(), py::arg("trigger"), py::arg("context"))
      .def("is_present", &PyReaction::Trigger<void>::is_present);

  py::class_<PyReaction::Trigger<GilWrapper>>(mod, "Trigger")
      .def(py::init<const InputPort<GilWrapper>&, ReactionContext>(), py::arg("trigger"), py::arg("context"))
      .def(py::init<const OutputPort<GilWrapper>&, ReactionContext>(), py::arg("trigger"), py::arg("context"))
      .def(py::init<const PhysicalEvent<GilWrapper>&, ReactionContext>(), py::arg("trigger"), py::arg("context"))
      .def(py::init<const ProgrammableTimer<GilWrapper>&, ReactionContext>(), py::arg("trigger"), py::arg("context"))
      .def("is_present", &PyReaction::Trigger<GilWrapper>::is_present)
      .def("get", [](const PyReaction::Trigger<GilWrapper>& trigger) { return trigger.get()->get(); });

  py::class_<PyReaction::PortEffect<GilWrapper>>(mod, "PortEffect")
      .def(py::init<InputPort<GilWrapper>&, ReactionContext>(), py::arg("effect"), py::arg("context"))
      .def(py::init<OutputPort<GilWrapper>&, ReactionContext>(), py::arg("effect"), py::arg("context"))
      .def(
          "set",
          [](PyReaction::PortEffect<GilWrapper>& effect, const py::object& value) { effect.set(GilWrapper{value}); },
          py::arg("value"))
      .def("is_present", &PyReaction::PortEffect<GilWrapper>::is_present)
      .def("get", [](const PyReaction::PortEffect<GilWrapper>& effect) { return effect.get()->get(); });

  py::class_<PyReaction::ProgrammableTimerEffect<GilWrapper>>(mod, "ProgrammableTimerEffect")
      .def(py::init<ProgrammableTimer<GilWrapper>&, ReactionContext>(), py::arg("programmable_timer"),
           py::arg("context"))
      .def(
          "schedule",
          [](PyReaction::ProgrammableTimerEffect<GilWrapper>& effect, const py::object& value, Duration delay) {
            effect.schedule(GilWrapper{value}, delay);
          },
          py::arg("value"), py::arg("delay"));

  py::class_<PyReaction::MetricEffect>(mod, "MetricEffect")
      .def(py::init<Metric&, ReactionContext>(), py::arg("metric"), py::arg("context"))
      .def("record", py::overload_cast<std::int64_t>(&PyReaction::MetricEffect::record), py::arg("value"))
      .def("record", py::overload_cast<double>(&PyReaction::MetricEffect::record), py::arg("value"));

  py::class_<PyReaction::ShutdownEffect>(mod, "ShutdownEffect")
      .def(py::init<Shutdown&, ReactionContext>(), py::arg("shutdown"), py::arg("context"))
      .def("trigger_shutdown", &PyReaction::ShutdownEffect::trigger_shutdown);
}
