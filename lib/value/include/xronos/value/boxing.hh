// SPDX-FileCopyrightText: Copyright (c) Xronos Inc.
// SPDX-License-Identifier: BSD-3-Clause

#ifndef XRONOS_VALUE_BOXING_HH
#define XRONOS_VALUE_BOXING_HH

#include <cstddef>
#include <cstring>
#include <memory>
#include <new>
#include <string_view>
#include <tuple>
#include <type_traits>
#include <typeinfo>
#include <utility>

#include "xronos/abi/value.hh"

// The boxing machinery behind `abi::AnyValue` (see xronos/abi/value.hh for
// the frozen contract): the per-payload-type managers, the storage strategy,
// and the typed API -- `make`, `holds`, `get_if`, `from_shared_ptr`,
// `as_shared_ptr`.
//
// Unlike the contract, everything in this component is a private, evolvable
// implementation detail of the side that boxes a value. Code that only
// stores, copies, moves, or destroys values -- ports, event queues,
// connections -- must depend on the abi contract only; without this header,
// payloads cannot be created or inspected, which enforces by construction
// that such code never interprets payloads.
//
// Evolution discipline: a change to the storage protocol implemented here
// must also bump the inline namespace `detail::storage_vN`, so that processes
// mixing SDK versions never resolve one version's boxing code against another
// version's merged manager instance.

namespace xronos::value {

namespace detail::inline storage_v2 {

// True if a payload of type `T` is stored inline. The manager copies inline
// payloads with `std::memcpy`, which requires `T` and each of its subobjects
// to be of a trivially copyable implicit-lifetime type. A trivial default,
// copy, or move constructor ensures this for every subobject; an aggregate or
// array type does not.
template <class T>
inline constexpr bool uses_inline_value_storage =
    std::is_trivially_copyable_v<T> &&
    (std::is_trivially_default_constructible_v<T> || std::is_trivially_copy_constructible_v<T> ||
     std::is_trivially_move_constructible_v<T>) &&
    (sizeof(T) <= abi::AnyValue::inline_capacity) && (alignof(T) <= alignof(abi::ValueStorage));

// True if boxing a `T` constructed from `Args` cannot throw. Inline storage
// needs no allocation, so only the payload's constructor can throw. The
// constructor check takes `Args&&`, the types the constructor receives. For
// an rvalue argument, `Args` is the class itself, which may be incomplete, and
// `std::is_nothrow_constructible` rejects incomplete argument types.
template <class T, class... Args>
inline constexpr bool is_nothrow_boxable =
    uses_inline_value_storage<T> && std::is_nothrow_constructible_v<T, Args&&...>;

// Shared payloads are managed by a `std::shared_ptr<const T>` that lives in
// the value's inline storage (16 bytes, within the 56-byte buffer). The
// shared_ptr is a private storage detail of the boxing side and never
// crosses a library boundary itself. `as_shared_ptr` reads it directly rather
// than through the manager stamped into the value. This read requires that
// code built against the caller's SDK version boxed the payload. Storing a
// shared_ptr (rather than a bespoke control block) lets values share
// ownership with external `std::shared_ptr` holders in both directions
// without copying the payload (see `from_shared_ptr` and `as_shared_ptr`).
template <class T> using SharedPayload = std::shared_ptr<const T>;

inline auto bytes(abi::ValueStorage& storage) noexcept -> std::byte* { return storage.buf.data(); }
inline auto bytes(const abi::ValueStorage& storage) noexcept -> const std::byte* { return storage.buf.data(); }

// Constructs a `SharedPayload<T>` from `pointer` in `storage`. The storage
// must not hold a live object.
template <class T> void emplace_shared_payload(abi::ValueStorage& storage, SharedPayload<T> pointer) noexcept {
  static_assert((sizeof(SharedPayload<T>) <= abi::AnyValue::inline_capacity) &&
                (alignof(SharedPayload<T>) <= alignof(abi::ValueStorage)));
  ::new (static_cast<void*>(bytes(storage))) SharedPayload<T>(std::move(pointer));
}

// codeql::misra_deviation_begin(xronos-small-buffer-object-access)
template <class T> auto shared_payload(abi::ValueStorage& storage) noexcept -> SharedPayload<T>& {
  // NOLINTNEXTLINE(cppcoreguidelines-pro-type-reinterpret-cast)
  return *std::launder(reinterpret_cast<SharedPayload<T>*>(bytes(storage)));
}
template <class T> auto shared_payload(const abi::ValueStorage& storage) noexcept -> const SharedPayload<T>& {
  // NOLINTNEXTLINE(cppcoreguidelines-pro-type-reinterpret-cast)
  return *std::launder(reinterpret_cast<const SharedPayload<T>*>(bytes(storage)));
}
// codeql::misra_deviation_end(xronos-small-buffer-object-access)

// Deriving from `abi::ValueManager` grants access to the protected storage
// accessors -- the contract's one sanctioned door into `AnyValue`'s
// internals. The static boxing helpers live here (rather than on the free
// functions) for the same reason.
template <class T> class TypedValueManager final : public abi::ValueManager {
public:
  void copy(abi::AnyValue& dst, const abi::AnyValue& src) const final {
    if constexpr (uses_inline_value_storage<T>) {
      // codeql::misra_deviation_next_line(xronos-memcpy-creates-implicit-lifetime-object)
      std::ignore = std::memcpy(bytes(storage(dst)), bytes(storage(src)), sizeof(T));
    } else {
      emplace_shared_payload<T>(storage(dst), shared_payload<T>(storage(src)));
    }
    set_manager(dst, this);
  }

  void move(abi::AnyValue& dst, abi::AnyValue& src) const noexcept final {
    if constexpr (uses_inline_value_storage<T>) {
      // codeql::misra_deviation_next_line(xronos-memcpy-creates-implicit-lifetime-object)
      std::ignore = std::memcpy(bytes(storage(dst)), bytes(storage(src)), sizeof(T));
    } else {
      auto& source = shared_payload<T>(storage(src));
      emplace_shared_payload<T>(storage(dst), std::move(source));
      std::destroy_at(&source);
    }
    set_manager(dst, this);
    set_manager(src, nullptr);
  }

  void destroy([[maybe_unused]] abi::AnyValue& value) const noexcept final {
    if constexpr (!uses_inline_value_storage<T>) {
      std::destroy_at(&shared_payload<T>(storage(value)));
    }
    // Inline payloads are trivially destructible; nothing to do.
  }

  [[nodiscard]] auto payload(const abi::AnyValue& value) const noexcept -> const void* final {
    if constexpr (uses_inline_value_storage<T>) {
      return static_cast<const void*>(bytes(storage(value)));
    } else {
      return shared_payload<T>(storage(value)).get();
    }
  }

  [[nodiscard]] auto type_name() const noexcept -> const char* final { return typeid(T).name(); }

  // Boxing helpers for the free functions below; defined after
  // `typed_value_manager` so they can reference the merged instance.
  template <class... Args>
  [[nodiscard]] static auto box(Args&&... args) noexcept(is_nothrow_boxable<T, Args...>) -> abi::AnyValue;
  [[nodiscard]] static auto box_shared(SharedPayload<T> pointer) -> abi::AnyValue;
  [[nodiscard]] static auto shared_of(const abi::AnyValue& value) -> SharedPayload<T>;
};

// One immortal instance per payload type. As an inline variable with default
// visibility this is a weak symbol, so the dynamic linker merges the
// instances of all objects that box the same type, making pointer identity a
// valid fast-path type check.
template <class T> inline constexpr TypedValueManager<T> typed_value_manager{};

template <class T>
template <class... Args>
auto TypedValueManager<T>::box(Args&&... args) noexcept(is_nothrow_boxable<T, Args...>) -> abi::AnyValue {
  abi::AnyValue result;
  if constexpr (uses_inline_value_storage<T>) {
    ::new (static_cast<void*>(bytes(storage(result)))) T(std::forward<Args>(args)...);
  } else {
    // codeql::misra_deviation_next_line(xronos-allocation-per-event)
    emplace_shared_payload<T>(storage(result), std::make_shared<T>(std::forward<Args>(args)...));
  }
  set_manager(result, &typed_value_manager<T>);
  return result;
}

template <class T> auto TypedValueManager<T>::box_shared(SharedPayload<T> pointer) -> abi::AnyValue {
  abi::AnyValue result;
  emplace_shared_payload<T>(storage(result), std::move(pointer));
  set_manager(result, &typed_value_manager<T>);
  return result;
}

template <class T> auto TypedValueManager<T>::shared_of(const abi::AnyValue& value) -> SharedPayload<T> {
  return shared_payload<T>(storage(value));
}

} // namespace detail::inline storage_v2

// True if the payload of `value` is of type `T`. Compares manager identity
// first. A shared library that hides its symbols boxes `T` with its own
// manager, so the check falls back to comparing mangled type names. Two
// types with internal linkage that share a name, such as same-named types
// in the anonymous namespaces of two libraries, compare equal under the
// fallback.
template <class T> [[nodiscard]] auto holds(const abi::AnyValue& value) noexcept -> bool {
  static_assert(std::is_same_v<T, std::remove_cvref_t<T>>, "query decayed value types only");
  const auto* manager = value.manager();
  if (manager == nullptr) {
    return false;
  }
  if (manager == &detail::typed_value_manager<T>) {
    return true;
  }
  return std::string_view{manager->type_name()} == typeid(T).name();
}

// Typed payload access; nullptr if `value` is empty or the payload is not a
// `T`. The pointer is valid as long as the value (or, for shared payloads,
// any copy of it) is alive and unmodified.
template <class T> [[nodiscard]] auto get_if(const abi::AnyValue& value) noexcept -> const T* {
  // codeql::misra_deviation_next_line(xronos-type-erased-payload-cast)
  return holds<T>(value) ? static_cast<const T*>(value.payload()) : nullptr;
}

// Boxes a payload of type `T` constructed from `args`.
template <class T, class... Args>
[[nodiscard]] auto make(Args&&... args) noexcept(detail::is_nothrow_boxable<T, Args...>) -> abi::AnyValue {
  static_assert(std::is_same_v<T, std::remove_cvref_t<T>>, "box decayed value types only");
  return detail::TypedValueManager<T>::box(std::forward<Args>(args)...);
}

// Boxes a payload that is already managed by a `std::shared_ptr`, sharing
// ownership with the given pointer instead of copying the payload. The
// payload must not be modified through any other reference for as long as
// any value shares it -- the same contract as sharing a
// `std::shared_ptr<const T>`. A `std::unique_ptr<T>` converts implicitly,
// handing over exclusive ownership with no aliasing at all.
//
// Payload types that qualify for inline storage are copied out of the given
// pointer instead of shared (which is cheaper than sharing for such types).
// A null pointer yields the empty value.
template <class T> [[nodiscard]] auto from_shared_ptr(std::shared_ptr<const T> pointer) -> abi::AnyValue {
  static_assert(std::is_same_v<T, std::remove_cvref_t<T>>, "box decayed value types only");
  if (pointer == nullptr) {
    return abi::AnyValue{};
  }
  if constexpr (detail::uses_inline_value_storage<T>) {
    return detail::TypedValueManager<T>::box(*pointer);
  } else {
    return detail::TypedValueManager<T>::box_shared(std::move(pointer));
  }
}

// Retrieves the payload as a `std::shared_ptr`. For payloads in shared
// storage the returned pointer shares ownership with the value and pointer
// identity is preserved; payloads in inline storage are copied into a fresh
// allocation on every call. Returns null if the value is empty or does not
// hold a `T`.
template <class T> [[nodiscard]] auto as_shared_ptr(const abi::AnyValue& value) -> std::shared_ptr<const T> {
  if constexpr (detail::uses_inline_value_storage<T>) {
    const T* const payload = get_if<T>(value);
    if (payload == nullptr) {
      return nullptr;
    }
    // codeql::misra_deviation_next_line(xronos-allocation-per-event)
    return std::make_shared<T>(*payload);
  } else {
    if (!holds<T>(value)) {
      return nullptr;
    }
    return detail::TypedValueManager<T>::shared_of(value);
  }
}

} // namespace xronos::value

#endif // XRONOS_VALUE_BOXING_HH
