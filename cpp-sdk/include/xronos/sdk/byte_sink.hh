// SPDX-FileCopyrightText: Copyright (c) Xronos Inc.
// SPDX-License-Identifier: BSD-3-Clause

/** @file */

#ifndef XRONOS_SDK_BYTE_SINK_HH
#define XRONOS_SDK_BYTE_SINK_HH

#include <concepts>
#include <cstddef>
#include <functional>
#include <span>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>

#include "xronos/abi/backend.hh"

namespace xronos::sdk {

namespace detail {

template <class T, class Serializer> class PortSerializerImpl;

} // namespace detail

/**
 * @brief Receives a serializer's bytes and appends them to the serialized
 * message, or lends the serializer a span of the message to write into.
 *
 * A port hands a ByteSink to a serializer that defines
 * `void serialize(const T& value, ByteSink& sink)` (see IsSerializer). The
 * sink is valid only for the duration of that call, and only the SDK
 * constructs one.
 */
class ByteSink final {
public:
  /**
   * @brief Append @p bytes to the serialized message.
   *
   * A serializer may call write any number of times. The serialized message
   * holds the bytes of all calls in call order.
   *
   * Throws if the serialized message cannot hold @p bytes, for example when
   * the transport limits the size of a serialized message. The serialized
   * message then holds what it held before the call. The serializer must let
   * the exception propagate. The exception type depends on the implementation
   * the program runs on.
   *
   * @param bytes The bytes to append.
   */
  void write(std::span<const std::byte> bytes) { sink_.get().write(bytes.data(), bytes.size()); }

  /**
   * @brief Lend @p fill a span of the serialized message to write into, and
   * append the bytes it wrote.
   *
   * A serializer that needs one contiguous destination, such as protobuf's
   * `SerializeToArray`, writes into the span directly instead of into a
   * buffer of its own that write then copies.
   *
   * lend calls @p fill once with a span of @p max_size bytes. @p fill writes
   * the value's bytes to the start of the span and returns how many it wrote.
   * lend then appends that many bytes to the serialized message. Writes and
   * lends mix in call order.
   *
   * While @p fill runs, the serializer calls nothing else on the sink. The
   * span is valid only until @p fill returns, because the next call on the
   * sink may move the serialized message.
   *
   * Throws as write throws for @p max_size bytes, before @p fill runs. The
   * serializer may catch that exception and append the bytes with write
   * instead, for example when @p max_size is only an upper bound of their
   * size. Throws
   * `std::logic_error` if @p fill returns more than @p max_size. If @p fill
   * throws, lend lets the exception propagate. In each case, the serialized
   * message holds what it held before the call.
   *
   * @param max_size The size of the span.
   * @param fill Called as `fill(span)` with a `std::span<std::byte>`. Returns
   * the number of bytes written, as `std::size_t`.
   */
  template <class Fill>
    requires std::invocable<Fill, std::span<std::byte>> &&
             std::same_as<std::invoke_result_t<Fill, std::span<std::byte>>, std::size_t>
  void lend(std::size_t max_size, Fill&& fill) {
    abi::ByteSink& sink = sink_.get();
    const std::size_t size = std::invoke(std::forward<Fill>(fill), std::span<std::byte>{sink.lend(max_size), max_size});
    if (size > max_size) {
      throw std::logic_error{"A serializer wrote " + std::to_string(size) + " bytes into a span of " +
                             std::to_string(max_size) + " bytes that a byte sink lent it."};
    }
    sink.commit(size);
  }

  ~ByteSink() = default;
  ByteSink(const ByteSink&) = delete;
  ByteSink(ByteSink&&) = delete;
  auto operator=(const ByteSink&) & -> ByteSink& = delete;
  auto operator=(ByteSink&&) & -> ByteSink& = delete;

private:
  explicit ByteSink(abi::ByteSink& sink) noexcept
      : sink_{sink} {}

  std::reference_wrapper<abi::ByteSink> sink_;

  template <class T, class Serializer> friend class detail::PortSerializerImpl;
};

} // namespace xronos::sdk

#endif // XRONOS_SDK_BYTE_SINK_HH
