// SPDX-FileCopyrightText: Copyright (c) Xronos Inc.
// SPDX-License-Identifier: BSD-3-Clause

/** @file */

#ifndef XRONOS_SDK_REACTOR_HH
#define XRONOS_SDK_REACTOR_HH

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <source_location>
#include <string>
#include <string_view>
#include <tuple>
#include <type_traits>
#include <typeinfo>
#include <utility>
#include <vector>

#include "xronos/abi/backend.hh"
#include "xronos/sdk/context.hh"
#include "xronos/sdk/detail/connect.hh"
#include "xronos/sdk/detail/element.hh"
#include "xronos/sdk/detail/source_location.hh"
#include "xronos/sdk/element.hh"
#include "xronos/sdk/environment.hh"
#include "xronos/sdk/fwd.hh"
#include "xronos/sdk/port.hh"
#include "xronos/sdk/reaction.hh"
#include "xronos/sdk/reaction_properties.hh"
#include "xronos/sdk/shutdown.hh"
#include "xronos/sdk/startup.hh"
#include "xronos/sdk/time.hh"

namespace xronos::sdk {

namespace detail {

inline auto register_reactor(std::string_view name, const Context& parent_context) -> std::uint64_t {
  return register_with_location(parent_context, [&]() -> std::uint64_t {
    auto parent = ContextAccess::get_parent_uid(parent_context);
    if (parent.has_value()) {
      // codeql::misra_deviation_next_line(xronos-allocation-sized-by-application)
      return get_backend(parent_context).register_reactor(std::string{name}, *parent);
    }
    // codeql::misra_deviation_next_line(xronos-allocation-sized-by-application)
    return get_backend(parent_context).register_top_level_reactor(std::string{name});
  });
}

} // namespace detail

/**
 * An abstract reactor that can be subclassed to define new reactors.
 */
class Reactor : public Element {
public:
  /**
   * Constructor.
   *
   * @param name The name of the reactor instance.
   * @param parent_context Either the environment's or the containing reactor's context.
   */
  Reactor(std::string_view name, const Context& parent_context)
      : Element{detail::register_reactor(name, parent_context), name, parent_context}
      , startup_{"startup", this->context()}
      , shutdown_{"shutdown", this->context()} {
    // codeql::misra_deviation_next_line(xronos-allocation-sized-by-application)
    program_context()->backend().register_assemble_callback(uid(), std::make_unique<AssembleCallbackImpl>(*this));
  }

  // Element already deletes copy and move. Reactor deletes them as well because
  // the reactions and contained elements assembled within a reactor hold
  // references back to it (e.g. ReactionProperties::container_), so relocating
  // the reactor would leave those dangling.
  Reactor(Reactor&&) = delete;
  Reactor(const Reactor&) = delete;
  auto operator=(Reactor&&) & = delete;
  auto operator=(const Reactor&) & = delete;
  ~Reactor() override { program_context()->backend().unregister_assemble_callback(uid()); }

protected:
  /**
   * Get a context object for constructing elements and contained
   * reactors.
   *
   * @param source_location Source location of the call site. Normally this
   * should be omitted to use the default argument.
   * @returns This reactors's context.
   */
  [[nodiscard]] auto context(std::source_location source_location = std::source_location::current()) noexcept
      -> ReactorContext {
    return context(detail::SourceLocationView::from_std(source_location));
  }

  /**
   * @internal
   */
  [[nodiscard]] auto context(detail::SourceLocationView source_location) noexcept -> ReactorContext {
    return detail::ContextAccess::create_reactor_context(program_context(), uid(), source_location);
  }

  /**
   * Get the startup event source.
   *
   * @returns The event source that emits one event as execution begins.
   */
  [[nodiscard]] auto startup() const& noexcept -> const Startup& { return startup_; }
  [[nodiscard]] auto startup() const&& -> const Startup& = delete;

  /**
   * Get the shutdown event source.
   *
   * @returns The event source that emits one event before execution ends.
   */
  [[nodiscard]] auto shutdown() & noexcept -> Shutdown& { return shutdown_; }

  /**
   * @copydoc Environment::connect(const InputPort<T, FromSerializer>&, const InputPort<T, ToSerializer>&)
   *
   * A reactor connects only its own ports and those of the reactors it directly
   * contains, never deeper or across.
   *
   * @see assemble()
   */
  template <class T, template <class> class FromSerializer, template <class> class ToSerializer>
    requires std::is_same_v<FromSerializer<T>, NoSerializer<T>> || std::is_same_v<ToSerializer<T>, NoSerializer<T>> ||
             std::is_same_v<FromSerializer<T>, ToSerializer<T>>
  void connect(const InputPort<T, FromSerializer>& from, const InputPort<T, ToSerializer>& to) {
    detail::connect_impl(*program_context(), from, to, std::nullopt);
  }
  /**
   * @overload
   */
  template <class T, template <class> class FromSerializer, template <class> class ToSerializer>
    requires std::is_same_v<FromSerializer<T>, NoSerializer<T>> || std::is_same_v<ToSerializer<T>, NoSerializer<T>> ||
             std::is_same_v<FromSerializer<T>, ToSerializer<T>>
  void connect(const OutputPort<T, FromSerializer>& from, const OutputPort<T, ToSerializer>& to) {
    detail::connect_impl(*program_context(), from, to, std::nullopt);
  }
  /**
   * @overload
   */
  template <class T, template <class> class FromSerializer, template <class> class ToSerializer>
    requires std::is_same_v<FromSerializer<T>, NoSerializer<T>> || std::is_same_v<ToSerializer<T>, NoSerializer<T>> ||
             std::is_same_v<FromSerializer<T>, ToSerializer<T>>
  void connect(const OutputPort<T, FromSerializer>& from, const InputPort<T, ToSerializer>& to) {
    detail::connect_impl(*program_context(), from, to, std::nullopt);
  }

  /**
   * @copydoc Environment::connect(const InputPort<T, FromSerializer>&, const InputPort<T, ToSerializer>&, Duration)
   *
   * A reactor connects only its own ports and those of the reactors it directly
   * contains, never deeper or across.
   *
   * @see assemble()
   */
  template <class T, template <class> class FromSerializer, template <class> class ToSerializer>
    requires std::is_same_v<FromSerializer<T>, NoSerializer<T>> || std::is_same_v<ToSerializer<T>, NoSerializer<T>> ||
             std::is_same_v<FromSerializer<T>, ToSerializer<T>>
  void connect(const InputPort<T, FromSerializer>& from, const InputPort<T, ToSerializer>& to, Duration delay) {
    detail::connect_impl(*program_context(), from, to, delay);
  }
  /**
   * @overload
   */
  template <class T, template <class> class FromSerializer, template <class> class ToSerializer>
    requires std::is_same_v<FromSerializer<T>, NoSerializer<T>> || std::is_same_v<ToSerializer<T>, NoSerializer<T>> ||
             std::is_same_v<FromSerializer<T>, ToSerializer<T>>
  void connect(const OutputPort<T, FromSerializer>& from, const OutputPort<T, ToSerializer>& to, Duration delay) {
    detail::connect_impl(*program_context(), from, to, delay);
  }
  /**
   * @overload
   */
  template <class T, template <class> class FromSerializer, template <class> class ToSerializer>
    requires std::is_same_v<FromSerializer<T>, NoSerializer<T>> || std::is_same_v<ToSerializer<T>, NoSerializer<T>> ||
             std::is_same_v<FromSerializer<T>, ToSerializer<T>>
  void connect(const OutputPort<T, FromSerializer>& from, const InputPort<T, ToSerializer>& to, Duration delay) {
    detail::connect_impl(*program_context(), from, to, delay);
  }

  /**
   * Instantiate and add a new reaction to the reactor.
   *
   * This factory method must be called from assemble(). It instantiates a
   * reaction and registers it for execution by the runtime.
   *
   * The order in which a reactor adds its reactions is its reaction order. When
   * multiple reactions of this reactor trigger at the same timestamp, they run
   * in this order. It implies no order between different reactors' reactions.
   *
   * @tparam ReactionClass The reaction class to instantiate. This is typically a
   * subclass of Reaction.
   *
   * @param name The name of the reaction
   * @param source_location Source location of the call site. Normally this
   * should be omitted to use the default argument.
   *
   * @throws ValidationError if called outside assemble(), or if ReactionClass
   * is a subclass of Reaction<R> and this reactor is not an R.
   *
   * @see assemble()
   * @see add_reaction_with_deadline()
   */
  template <class ReactionClass>
    requires(std::is_base_of_v<BaseReaction, ReactionClass>)
  void add_reaction(std::string_view name, std::source_location source_location = std::source_location::current()) {
    require_assembling(name);
    std::ignore = detail::add_reaction<ReactionClass>(*this, name, std::nullopt,
                                                      detail::SourceLocationView::from_std(source_location));
  }

  /**
   * Instantiate and add a new reaction with a deadline to the reactor.
   *
   * This factory method must be called from assemble(). It instantiates a
   * reaction and registers it for execution by the runtime.
   *
   * In contrast to add_reaction(), this method annotates the added reaction
   * with a deadline. The deadline is relative to the current time of the
   * triggering event. The deadline is missed if the handler does not
   * complete within this duration.
   *
   * @tparam ReactionClass The reaction class to instantiate. This is typically a
   * subclass of Reaction.
   *
   * @param name The name of the reaction
   * @param deadline Relative deadline of the reaction
   * @param source_location Source location of the call site. Normally this
   * should be omitted to use the default argument.
   *
   * @throws ValidationError if called outside assemble(), if the deadline is
   * negative, or if ReactionClass is a subclass of Reaction<R> and this reactor
   * is not an R.
   *
   * @see assemble()
   * @see add_reaction()
   */
  template <class ReactionClass>
    requires(std::is_base_of_v<BaseReaction, ReactionClass>)
  void add_reaction_with_deadline(std::string_view name, Duration deadline,
                                  std::source_location source_location = std::source_location::current()) {
    require_assembling(name);
    std::ignore = detail::add_reaction<ReactionClass>(*this, name, deadline,
                                                      detail::SourceLocationView::from_std(source_location));
  }

private:
  /**
   * Assemble the reactor.
   *
   * Assembly is the phase in which reactors create their elements and declare
   * connections, triggers, and effects, before execution begins. The runtime
   * calls this method on every reactor before execution starts, and concrete
   * subclasses must override it. An implementation of assemble() should call
   * add_reaction() to instantiate the reactor's reactions. If the reactor
   * contains other reactors, their ports may be connected using connect().
   */
  virtual void assemble() = 0;

  // detail::add_reaction states when it requires a fully constructed reactor.
  // The runtime calls assemble() only on fully constructed reactors.
  void require_assembling(std::string_view reaction_name) const {
    if (!assembling_) {
      // codeql::misra_deviation_begin(xronos-allocation-sized-by-application)
      throw ValidationError{"Reaction " + fqn() + "." + std::string{reaction_name} +
                            " may only be added from the assemble() function of its reactor."};
      // codeql::misra_deviation_end(xronos-allocation-sized-by-application)
    }
  }

  // Invokes assemble() through the ABI's assemble-callback interface; the
  // backend owns the callback object.
  class AssembleCallbackImpl final : public abi::AssembleCallback {
  public:
    explicit AssembleCallbackImpl(Reactor& reactor)
        : abi::AssembleCallback{}
        , reactor_{reactor} {}

    void invoke() final {
      Reactor& reactor = reactor_.get();
      reactor.assembling_ = true;
      try {
        reactor.assemble();
      } catch (...) {
        reactor.assembling_ = false;
        throw;
      }
      reactor.assembling_ = false;
    }

  private:
    std::reference_wrapper<Reactor> reactor_;
  };

  Startup startup_;
  Shutdown shutdown_;
  // codeql::misra_deviation_next_line(xronos-allocation-sized-by-application)
  std::vector<std::unique_ptr<BaseReaction>> reactions_{};
  // Whether assemble() of this reactor is running.
  bool assembling_{false};

  using Element::program_context;

  friend BaseReaction;
  template <class ReactionClass>
    requires(std::is_base_of_v<BaseReaction, ReactionClass>)
  friend auto detail::add_reaction(Reactor& reactor, std::string_view name, std::optional<Duration> deadline,
                                   detail::SourceLocationView source_location) -> ReactionClass&;
};

} // namespace xronos::sdk

namespace xronos::sdk::detail {

// Selects the Reaction<R> base of a reaction class. Only its return type is
// used, in unevaluated operands, so it has no definition.
template <class R> auto reactor_type_of(const Reaction<R>& reaction) -> std::type_identity<R>;

// A reaction class with a Reaction<R> base, whose constructor binds the
// containing reactor as an R.
template <class ReactionClass>
concept TypedReaction = requires(const ReactionClass& reaction) { detail::reactor_type_of(reaction); };

template <class ReactionClass>
using ReactorTypeOf = decltype(detail::reactor_type_of(std::declval<const ReactionClass&>()))::type;

// Returns the R of the Reaction<R> base of ReactionClass, or nullptr if
// ReactionClass is not a TypedReaction. For a TypedReaction, it first checks
// that `reactor` is an R and throws ValidationError otherwise. The check reads
// the dynamic type of `reactor`, so `reactor` must be fully constructed: while
// a constructor runs, the dynamic type is the constructor's class, and MISRA
// C++:2023 Rule 15.1.1 forbids reading it.
template <class ReactionClass>
auto checked_reactor_type(const Reactor& reactor, std::string_view name) -> const std::type_info* {
  if constexpr (TypedReaction<ReactionClass>) {
    using R = ReactorTypeOf<ReactionClass>;
    // The comparison converts the result back to Reactor*, so it also rejects
    // a cross-cast. If the most-derived reactor has several Reactor
    // subobjects, the cast may reach an R whose Reactor base is not `reactor`,
    // and a static_cast from `reactor` to R would then be undefined.
    if (dynamic_cast<const R*>(&reactor) != &reactor) {
      // codeql::misra_deviation_begin(xronos-allocation-sized-by-application)
      throw ValidationError{"Reactor " + reactor.fqn() + " is not of the reactor type that reaction " + reactor.fqn() +
                            "." + std::string{name} + " is declared for."};
      // codeql::misra_deviation_end(xronos-allocation-sized-by-application)
    }
    return &typeid(R);
  } else {
    return nullptr;
  }
}

// Constructs a reaction of class ReactionClass contained in `reactor` and
// transfers its ownership to the reactor.
//
// It records the result of checked_reactor_type in the ReactionProperties
// before it constructs the reaction, and Reaction<R>'s constructor relies on
// it. `reactor` must therefore be fully constructed if ReactionClass is a
// TypedReaction.
template <class ReactionClass>
  requires(std::is_base_of_v<BaseReaction, ReactionClass>)
auto add_reaction(Reactor& reactor, std::string_view name, std::optional<Duration> deadline,
                  detail::SourceLocationView source_location) -> ReactionClass& {
  if (deadline.has_value() && *deadline < Duration::zero()) {
    throw ValidationError{"A reaction deadline may not be negative."};
  }
  const std::type_info* const reactor_type{checked_reactor_type<ReactionClass>(reactor, name)};
  // codeql::misra_deviation_begin(xronos-allocation-sized-by-application)
  auto reaction = std::make_unique<ReactionClass>(
      ReactionProperties{name, static_cast<std::uint32_t>(reactor.reactions_.size()), deadline, reactor, reactor_type,
                         reactor.context(source_location)});
  // codeql::misra_deviation_end(xronos-allocation-sized-by-application)
  auto& ref = *reaction;
  std::ignore = reactor.reactions_.emplace_back(std::move(reaction));
  return ref;
}

} // namespace xronos::sdk::detail

#endif // XRONOS_SDK_REACTOR_HH
