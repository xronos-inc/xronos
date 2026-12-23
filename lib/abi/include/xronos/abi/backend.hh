// SPDX-FileCopyrightText: Copyright (c) Xronos Inc.
// SPDX-License-Identifier: BSD-3-Clause

#ifndef XRONOS_ABI_BACKEND_HH
#define XRONOS_ABI_BACKEND_HH

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>

#include "xronos/abi/types.hh"
#include "xronos/abi/value.hh"

// The virtual-interface ABI between the header-only SDK and its
// implementation.
//
// Growth discipline: version.hh states which interfaces in this header may
// gain methods in a minor version and which are frozen within a major
// version.
//
// Ownership: every interface here is owned by the implementation.
// `Backend` and `RuntimeBackend` live inside the implementation's engine
// (`backend::Engine`, which every host wraps in a backend class of its
// own); consumers only ever borrow references, and the small hot-path
// interfaces remain valid until the engine is destroyed. Callback objects are
// the one ownership transfer ACROSS the boundary in this header, passed as
// `std::unique_ptr` (the opaque node object in node.hh is the other). Either
// side may destroy such an object with plain `delete`, which is safe across
// `.so` boundaries on Linux because glibc's allocator is process-wide.
//
// Exceptions propagate natively across all methods that are not `noexcept`.
// exceptions.hh states which types the other side can catch by name.

namespace xronos::abi::inline v2 {

// -- Hot-path interfaces ----------------------------------------------------
//
// Each is obtained from `RuntimeBackend` (see the `get_*` lookups below),
// typically cached by the consumer, and then called directly on the hot
// path. They are not destructible through the interface; the implementation
// owns them.

// `get` returns the value of the event at the current tag; the empty value
// means that no event is present. Valueless events (`void` event sources)
// carry a boxed `abi::Void`, never the empty value. The reference remains
// valid until the runtime advances past the current tag.
class GettableTrigger {
public:
  [[nodiscard]] virtual auto get() const& noexcept -> const AnyValue& = 0;

  GettableTrigger(const GettableTrigger&) = delete;
  GettableTrigger(GettableTrigger&&) = delete;
  auto operator=(const GettableTrigger&) & -> GettableTrigger& = delete;
  auto operator=(GettableTrigger&&) & -> GettableTrigger& = delete;

protected:
  GettableTrigger() = default;
  ~GettableTrigger() = default;
};

// Write methods take the value by rvalue reference: a send always hands
// over a fresh box (or a copy the caller made deliberately), so the
// implementation moves it into storage -- for shared payloads that is a
// pointer steal with no reference-count traffic.
class SettableEffect {
public:
  virtual void set(AnyValue&& value) noexcept = 0;
  [[nodiscard]] virtual auto get() const& noexcept -> const AnyValue& = 0;

  SettableEffect(const SettableEffect&) = delete;
  SettableEffect(SettableEffect&&) = delete;
  auto operator=(const SettableEffect&) & -> SettableEffect& = delete;
  auto operator=(SettableEffect&&) & -> SettableEffect& = delete;

protected:
  SettableEffect() = default;
  ~SettableEffect() = default;
};

class SchedulableEffect {
public:
  virtual void schedule(AnyValue&& value, Duration delay) noexcept = 0;

  SchedulableEffect(const SchedulableEffect&) = delete;
  SchedulableEffect(SchedulableEffect&&) = delete;
  auto operator=(const SchedulableEffect&) & -> SchedulableEffect& = delete;
  auto operator=(SchedulableEffect&&) & -> SchedulableEffect& = delete;

protected:
  SchedulableEffect() = default;
  ~SchedulableEffect() = default;
};

class ShutdownEffect {
public:
  virtual void trigger_shutdown() noexcept = 0;

  ShutdownEffect(const ShutdownEffect&) = delete;
  ShutdownEffect(ShutdownEffect&&) = delete;
  auto operator=(const ShutdownEffect&) & -> ShutdownEffect& = delete;
  auto operator=(ShutdownEffect&&) & -> ShutdownEffect& = delete;

protected:
  ShutdownEffect() = default;
  ~ShutdownEffect() = default;
};

class TimeAccess {
public:
  [[nodiscard]] virtual auto get_timestamp() const noexcept -> TimePoint = 0;
  [[nodiscard]] virtual auto get_start_timestamp() const noexcept -> TimePoint = 0;

  TimeAccess(const TimeAccess&) = delete;
  TimeAccess(TimeAccess&&) = delete;
  auto operator=(const TimeAccess&) & -> TimeAccess& = delete;
  auto operator=(TimeAccess&&) & -> TimeAccess& = delete;

protected:
  TimeAccess() = default;
  ~TimeAccess() = default;
};

class MetricRecorder {
public:
  virtual void record(double value) noexcept = 0;
  virtual void record(std::int64_t value) noexcept = 0;

  MetricRecorder(const MetricRecorder&) = delete;
  MetricRecorder(MetricRecorder&&) = delete;
  auto operator=(const MetricRecorder&) & -> MetricRecorder& = delete;
  auto operator=(MetricRecorder&&) & -> MetricRecorder& = delete;

protected:
  MetricRecorder() = default;
  ~MetricRecorder() = default;
};

// Receives serialized bytes from a port serializer. Implemented by the
// implementation (which decides where the bytes go, e.g. straight into a
// transport buffer) and handed to the serializer callback for the duration
// of one serialization. Passing bytes as pointer + length keeps owned
// container types off the boundary entirely.
class ByteSink {
public:
  // Appends the `size` bytes at `data` to the serialized message, which holds
  // the bytes of all calls in call order. Throws if the serialized message
  // cannot hold the bytes, and the serialized message then holds what it held
  // before the call.
  virtual void write(const std::byte* data, std::size_t size) = 0;
  // Returns the start of `size` bytes that the caller may write into. The
  // bytes are valid only until the next call on the sink, which may move the
  // serialized message. Throws as `write` throws for `size` bytes, and the
  // serialized message then holds what it held before the call.
  [[nodiscard]] virtual auto lend(std::size_t size) & -> std::byte* = 0;
  // Appends the first `size` bytes of the bytes that the preceding `lend`
  // returned. A lend followed by another lend, a write, or the end of the
  // serialization appends nothing. The caller calls `commit` only directly
  // after a `lend`, with a `size` no larger than the lend's.
  virtual void commit(std::size_t size) = 0;

  ByteSink(const ByteSink&) = delete;
  ByteSink(ByteSink&&) = delete;
  auto operator=(const ByteSink&) & -> ByteSink& = delete;
  auto operator=(ByteSink&&) & -> ByteSink& = delete;

protected:
  ByteSink() = default;
  ~ByteSink() = default;
};

// -- Callback interfaces -----------------------------------------------------
//
// Callbacks cross the boundary as virtual interfaces implemented on the SDK
// side, not as std::function objects: virtual dispatch rests on the Itanium
// vtable layout the whole ABI is built on (and that the ABI-diff tooling can
// see), rather than on libstdc++'s unexported function-manager protocol.
//
// Ownership: unlike the hot-path interfaces above, callback objects are
// OWNED by the implementation. Every method that takes a callback takes it
// as a `std::unique_ptr` by value. The parameter owns the object during the
// call, so the object is destroyed even when the call throws. After a call
// returns, the implementation keeps the object until the backend is torn
// down, the object is replaced, or its registration is removed. It destroys
// the object through its public virtual destructor.
//
// Exceptions thrown by callback implementations propagate natively through
// the invoking call, like any other cross-boundary exception.

class AssembleCallback {
public:
  virtual void invoke() = 0;
  AssembleCallback() = default;
  virtual ~AssembleCallback() = default;
  AssembleCallback(const AssembleCallback&) = delete;
  AssembleCallback(AssembleCallback&&) = delete;
  auto operator=(const AssembleCallback&) & -> AssembleCallback& = delete;
  auto operator=(AssembleCallback&&) & -> AssembleCallback& = delete;
};

class ReactionHandler {
public:
  virtual void invoke() = 0;
  ReactionHandler() = default;
  virtual ~ReactionHandler() = default;
  ReactionHandler(const ReactionHandler&) = delete;
  ReactionHandler(ReactionHandler&&) = delete;
  auto operator=(const ReactionHandler&) & -> ReactionHandler& = delete;
  auto operator=(ReactionHandler&&) & -> ReactionHandler& = delete;
};

class PortSerializer {
public:
  virtual void serialize(const AnyValue& value, ByteSink& sink) = 0;
  [[nodiscard]] virtual auto deserialize(const std::byte* data, std::size_t size) -> AnyValue = 0;
  PortSerializer() = default;
  virtual ~PortSerializer() = default;
  PortSerializer(const PortSerializer&) = delete;
  PortSerializer(PortSerializer&&) = delete;
  auto operator=(const PortSerializer&) & -> PortSerializer& = delete;
  auto operator=(PortSerializer&&) & -> PortSerializer& = delete;
};

// -- RuntimeBackend ----------------------------------------------------------

// The hot-path lookup surface of a program run, owned by the
// implementation and obtained from `Backend::runtime_backend()`. How and
// when a run is prepared and started is not part of the ABI: the lifecycle
// is driven by the host, which is always version-locked to its
// implementation and uses implementation-side interfaces.
class RuntimeBackend {
public:
  // Hot-path lookups. Each returns nullptr while no run is prepared, and
  // during a run if the queried dependency was not registered during
  // assembly. `get_time_access` and `get_metric_recorder` also return
  // nullptr until the run has started, since the start time does not exist
  // before then. The returned pointers remain valid until the `Backend` is
  // destroyed.
  [[nodiscard]] virtual auto get_trigger(ElementUid reaction, ElementUid trigger) const& noexcept
      -> const GettableTrigger* = 0;
  [[nodiscard]] virtual auto get_settable_effect(ElementUid reaction, ElementUid effect) & noexcept
      -> SettableEffect* = 0;
  [[nodiscard]] virtual auto get_schedulable_effect(ElementUid reaction, ElementUid effect) & noexcept
      -> SchedulableEffect* = 0;
  [[nodiscard]] virtual auto get_shutdown_effect(ElementUid reaction, ElementUid effect) & noexcept
      -> ShutdownEffect* = 0;
  [[nodiscard]] virtual auto get_time_access(ElementUid reactor) const& noexcept -> const TimeAccess* = 0;
  [[nodiscard]] virtual auto get_metric_recorder(ElementUid metric) & noexcept -> MetricRecorder* = 0;

  // Delivers an event on the physical event `physical_event` if the program
  // is live; the status reports the outcome. `Accepted` means the event is
  // queued for processing. Otherwise the event is dropped: `NotStarted`
  // before the program starts, `Stopped` once it has stopped, and
  // `UnknownPhysicalEvent` when the running program resolves the uid to no
  // physical event. Before the program starts there is nothing to resolve
  // against, so a bad uid also reports `NotStarted`. The payload is
  // consumed only on `Accepted`; a rejected payload stays in the argument
  // and is destroyed by the caller.
  //
  // Safe to call from arbitrary threads, including threads the
  // implementation knows nothing about, until the `Backend` is destroyed --
  // concurrent with startup, with the run, and with the run ending.
  [[nodiscard]] virtual auto trigger_physical_event(ElementUid physical_event, AnyValue&& value) noexcept
      -> TriggerStatus = 0;

  RuntimeBackend(const RuntimeBackend&) = delete;
  RuntimeBackend(RuntimeBackend&&) = delete;
  auto operator=(const RuntimeBackend&) & -> RuntimeBackend& = delete;
  auto operator=(RuntimeBackend&&) & -> RuntimeBackend& = delete;

protected:
  RuntimeBackend() = default;
  // Owned by the implementation; nothing destroys it through the interface.
  ~RuntimeBackend() = default;
};

// -- Backend -----------------------------------------------------------------

// The entry interface, obtained from an implementation-provided factory.
// Covers assembly of the reactor program (cold path, one virtual method per
// element kind) — the operations issued by inline SDK glue compiled into
// applications and node modules. Driving the lifecycle (completing the
// model, preparing and starting a run) is not part of the ABI: only hosts do
// that, and a host is always version-locked to its implementation. All
// `register_*` methods return the registered element's uid and throw
// `InvalidNameError` if `name` already exists within `parent` or is invalid:
// element names must be non-empty and must not contain (ASCII) whitespace or
// any of `.,/*$?#@`, so that fully qualified names remain unambiguous
// dot-joined paths and stay usable as addresses in network key expressions
// and selection lists. Every method throws `std::out_of_range` if a uid
// argument names no element. Callback objects (reaction handlers,
// serializers, assemble callbacks) transfer ownership to the implementation;
// see the callback interfaces above.
class Backend {
public:
  // The backend's hot-path lookup facade; may be called at any time, from
  // any thread, and the result stays valid until the backend is destroyed.
  [[nodiscard]] virtual auto runtime_backend() & noexcept -> RuntimeBackend& = 0;

  // Top-level reactors (those owned by the environment) have no parent and
  // use the dedicated method rather than a sentinel or optional.
  [[nodiscard]] virtual auto register_reactor(const std::string& name, ElementUid parent) -> ElementUid = 0;
  [[nodiscard]] virtual auto register_top_level_reactor(const std::string& name) -> ElementUid = 0;
  [[nodiscard]] virtual auto register_input_port(const std::string& name, ElementUid parent) -> ElementUid = 0;
  [[nodiscard]] virtual auto register_output_port(const std::string& name, ElementUid parent) -> ElementUid = 0;
  // Serialized bytes cross as pointer + length: serializing writes into the
  // implementation-provided ByteSink, deserializing reads from a buffer that
  // only needs to stay valid for the duration of the call. Replaces any
  // serializer the port already carries. Throws `std::invalid_argument` if
  // `port` is not a port.
  virtual void set_port_serializer(ElementUid port, std::unique_ptr<PortSerializer> serializer) = 0;
  [[nodiscard]] virtual auto register_periodic_timer(const std::string& name, ElementUid parent, Duration offset,
                                                     Duration period) -> ElementUid = 0;
  // Both throw `std::invalid_argument` if `timer` is not a periodic timer.
  virtual void set_periodic_timer_offset(ElementUid timer, Duration offset) = 0;
  virtual void set_periodic_timer_period(ElementUid timer, Duration period) = 0;
  [[nodiscard]] virtual auto register_programmable_timer(const std::string& name, ElementUid parent) -> ElementUid = 0;
  [[nodiscard]] virtual auto register_physical_event(const std::string& name, ElementUid parent) -> ElementUid = 0;
  [[nodiscard]] virtual auto register_startup(const std::string& name, ElementUid parent) -> ElementUid = 0;
  [[nodiscard]] virtual auto register_shutdown(const std::string& name, ElementUid parent) -> ElementUid = 0;
  // Both throw `std::invalid_argument` if `handler` is null.
  [[nodiscard]] virtual auto register_reaction(const std::string& name, ElementUid parent,
                                               std::unique_ptr<ReactionHandler> handler, std::uint32_t position)
      -> ElementUid = 0;
  [[nodiscard]] virtual auto register_reaction_with_deadline(const std::string& name, ElementUid parent,
                                                             std::unique_ptr<ReactionHandler> handler,
                                                             std::uint32_t position, Duration deadline)
      -> ElementUid = 0;
  // Both throw `ValidationError` once a run has been prepared (the program
  // is sealed).
  virtual void register_reaction_trigger(ElementUid reaction, ElementUid element) = 0;
  virtual void register_reaction_effect(ElementUid reaction, ElementUid element) = 0;
  [[nodiscard]] virtual auto register_metric(const std::string& name, ElementUid parent, const std::string& description,
                                             const std::string& unit) -> ElementUid = 0;

  // Both throw `ValidationError` if `to` already has an incoming
  // connection, or once a run has been prepared (the program is sealed).
  // A delayed connection with a zero delay is not the same as an undelayed
  // connection (the message still hops a microstep), hence two methods
  // rather than a sentinel.
  virtual void add_connection(ElementUid from, ElementUid to) = 0;
  virtual void add_delayed_connection(ElementUid from, ElementUid to, Duration delay) = 0;

  // Assemble callbacks run inside `assemble`, in registration order.
  // Unregistration supports destroying a reactor before the program runs.
  virtual void register_assemble_callback(ElementUid reactor, std::unique_ptr<AssembleCallback> callback) = 0;
  virtual void unregister_assemble_callback(ElementUid reactor) = 0;

  // One overload per supported attribute value type; supporting a new type
  // later means appending another overload (append-only friendly). Returns
  // false, and leaves the existing attribute unchanged, if `element` already
  // has an attribute named `key`. Any thread may call it. Once `assemble`
  // has returned or thrown, it throws `ValidationError`, even for a key the
  // element already has. A call made while elements are being registered is
  // not supported.
  [[nodiscard]] virtual auto add_attribute(ElementUid element, const std::string& key, const std::string& value)
      -> bool = 0;
  [[nodiscard]] virtual auto add_attribute(ElementUid element, const std::string& key, bool value) -> bool = 0;
  [[nodiscard]] virtual auto add_attribute(ElementUid element, const std::string& key, std::int64_t value) -> bool = 0;
  [[nodiscard]] virtual auto add_attribute(ElementUid element, const std::string& key, double value) -> bool = 0;

  virtual void register_source_location(ElementUid element, const SourceLocation& location) = 0;

  [[nodiscard]] virtual auto element_fqn(ElementUid element) const -> std::string = 0;

  // Declares `port` as part of `node`'s interface so something outside the
  // node can connect to it.
  //
  // `value_type` and `encoding` are the port's identity — what it carries and
  // how those values are laid out in bytes. Both are non-empty and opaque to
  // the implementation, which only compares them for equality.
  //
  // `serializer` follows the same contract and ownership transfer as
  // `set_port_serializer`; it is non-null and replaces any serializer already
  // set on the port.
  //
  // Throws `std::invalid_argument` if `serializer` is null, either name is
  // empty, or `port` is not a port, and
  // `ValidationError` if `port` is not a child of `node`, or is already
  // exported.
  virtual void export_port(ElementUid node, ElementUid port, const std::string& value_type, const std::string& encoding,
                           std::unique_ptr<PortSerializer> serializer) = 0;

  Backend(const Backend&) = delete;
  Backend(Backend&&) = delete;
  auto operator=(const Backend&) & -> Backend& = delete;
  auto operator=(Backend&&) & -> Backend& = delete;

protected:
  Backend() = default;
  // Owned by the implementation; nothing destroys it through the interface.
  ~Backend() = default;
};

} // namespace xronos::abi::inline v2

#endif // XRONOS_ABI_BACKEND_HH
