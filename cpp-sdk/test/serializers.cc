// SPDX-FileCopyrightText: Copyright (c) Xronos Inc.
// SPDX-License-Identifier: BSD-3-Clause

// These tests carry a value across a boundary crossing between two SDK ports,
// which serializes it with the sending port's serializer and deserializes it
// with the receiving port's. The SDK alone cannot create a crossing, so each
// test hosts an engine the way `xronos run` does: it builds the nodes against
// the engine, connects their ports with a crossing, and runs the program on the
// default runtime.

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <limits>
#include <memory>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>
#include <vector>

#include "xronos/abi/node.hh"
#include "xronos/backend/engine.hh"
#include "xronos/core/connection_graph.hh"
#include "xronos/runtime/default/default_runtime.hh"
#include "xronos/runtime/interfaces.hh"
#include "xronos/sdk.hh"
#include "gtest/gtest.h"

namespace xronos::sdk::test {

namespace {

using Count = std::uint64_t;

// Little-endian bytes, least significant first.
auto encode(Count value) -> std::array<std::byte, sizeof(Count)> {
  std::array<std::byte, sizeof(Count)> bytes{};
  for (std::size_t i = 0; i < bytes.size(); ++i) {
    bytes.at(i) = static_cast<std::byte>(value >> (i * 8U));
  }
  return bytes;
}

// Throws if `data` is not the size of an encoded value, so a serializer that
// appends too many or too few bytes fails the round trip.
auto decode(std::span<const std::byte> data) -> Count {
  if (data.size() != sizeof(Count)) {
    throw std::invalid_argument{"An encoded count has " + std::to_string(sizeof(Count)) + " bytes, not " +
                                std::to_string(data.size()) + "."};
  }
  Count value{0};
  for (std::size_t i = 0; i < data.size(); ++i) {
    value |= std::to_integer<Count>(data[i]) << (i * 8U);
  }
  return value;
}

// A value the tests never send. Serializers encode it where only a fault
// would send it.
constexpr Count unsent_value{0xDEAD};

// Writes the encoded value with one call.
template <class T> struct SinkSerializer {
  static constexpr std::string_view encoding = "count.v1";

  static void serialize(const T& value, ByteSink& sink) { sink.write(encode(value)); }
  static auto deserialize(std::span<const std::byte> data) -> T { return decode(data); }
};

// Writes the encoded value with one call per byte.
template <class T> struct PiecewiseSinkSerializer {
  static constexpr std::string_view encoding = "count.v1";

  static void serialize(const T& value, ByteSink& sink) {
    for (const std::byte byte : encode(value)) {
      sink.write(std::span{&byte, 1});
    }
  }
  static auto deserialize(std::span<const std::byte> data) -> T { return decode(data); }
};

// Lends a span of the encoded value's size and fills it.
template <class T> struct LendingSerializer {
  static constexpr std::string_view encoding = "count.v1";

  static void serialize(const T& value, ByteSink& sink) {
    sink.lend(sizeof(Count), [&value](std::span<std::byte> span) {
      std::ignore = std::ranges::copy(encode(value), span.begin());
      return span.size();
    });
  }
  static auto deserialize(std::span<const std::byte> data) -> T { return decode(data); }
};

// Lends a span of the encoded value's size to a fill that takes the span as
// an rvalue reference, which lend's constraints admit.
template <class T> struct RvalueFillLendingSerializer {
  static constexpr std::string_view encoding = "count.v1";

  static void serialize(const T& value, ByteSink& sink) {
    sink.lend(sizeof(Count), [&value](std::span<std::byte>&& span) {
      std::ignore = std::ranges::copy(encode(value), span.begin());
      return span.size();
    });
  }
  static auto deserialize(std::span<const std::byte> data) -> T { return decode(data); }
};

// Lends twice the encoded value's size, an upper bound, and commits only the
// encoded value.
template <class T> struct UpperBoundLendingSerializer {
  static constexpr std::string_view encoding = "count.v1";

  static void serialize(const T& value, ByteSink& sink) {
    sink.lend(2U * sizeof(Count), [&value](std::span<std::byte> span) {
      std::ignore = std::ranges::fill(span, std::byte{0xFF});
      std::ignore = std::ranges::copy(encode(value), span.begin());
      return sizeof(Count);
    });
  }
  static auto deserialize(std::span<const std::byte> data) -> T { return decode(data); }
};

// Writes the first two bytes of the encoded value, lends a span for the next
// four, and writes the last two.
template <class T> struct WritingAndLendingSerializer {
  static constexpr std::string_view encoding = "count.v1";

  static void serialize(const T& value, ByteSink& sink) {
    const auto bytes = encode(value);
    const std::span<const std::byte> all{bytes};
    sink.write(all.first(2U));
    sink.lend(4U, [lent = all.subspan(2U, 4U)](std::span<std::byte> span) {
      std::ignore = std::ranges::copy(lent, span.begin());
      return span.size();
    });
    sink.write(all.last(2U));
  }
  static auto deserialize(std::span<const std::byte> data) -> T { return decode(data); }
};

// Fills a lent span with the encoded unsent_value and throws. Once lend lets
// the exception through, it writes the encoded value instead.
template <class T> struct ThrowingFillSerializer {
  static constexpr std::string_view encoding = "count.v1";

  static void serialize(const T& value, ByteSink& sink) {
    try {
      sink.lend(sizeof(Count), [](std::span<std::byte> span) -> std::size_t {
        std::ignore = std::ranges::copy(encode(unsent_value), span.begin());
        throw std::runtime_error{"The fill failed."};
      });
    } catch (const std::runtime_error&) {
      sink.write(encode(value));
    }
  }
  static auto deserialize(std::span<const std::byte> data) -> T { return decode(data); }
};

// Fills a lent span and returns one byte more than the span holds. Once lend
// rejects the count, it writes the encoded value instead.
template <class T> struct OvercountingFillSerializer {
  static constexpr std::string_view encoding = "count.v1";

  static void serialize(const T& value, ByteSink& sink) {
    try {
      sink.lend(sizeof(Count), [](std::span<std::byte> span) {
        std::ignore = std::ranges::copy(encode(unsent_value), span.begin());
        return span.size() + 1U;
      });
    } catch (const std::logic_error&) {
      sink.write(encode(value));
    }
  }
  static auto deserialize(std::span<const std::byte> data) -> T { return decode(data); }
};

// Writes the first two bytes of the encoded value and lends a span larger
// than any message, together with those two bytes. Once lend rejects the
// size, it writes the last six bytes instead.
template <class T> struct OversizedLendingSerializer {
  static constexpr std::string_view encoding = "count.v1";

  static void serialize(const T& value, ByteSink& sink) {
    const auto bytes = encode(value);
    const std::span<const std::byte> all{bytes};
    sink.write(all.first(2U));
    try {
      sink.lend(std::numeric_limits<std::size_t>::max() - 1U, [](std::span<std::byte> span) -> std::size_t {
        ADD_FAILURE() << "The sink lent a span of " << span.size() << " bytes.";
        return 0U;
      });
    } catch (const std::exception&) {
      sink.write(all.subspan(2U));
    }
  }
  static auto deserialize(std::span<const std::byte> data) -> T { return decode(data); }
};

// Returns the encoded value.
template <class T> struct VectorSerializer {
  static constexpr std::string_view encoding = "count.v1";

  static auto serialize(const T& value) -> std::vector<std::byte> {
    const auto bytes = encode(value);
    return {bytes.begin(), bytes.end()};
  }
  static auto deserialize(std::span<const std::byte> data) -> T { return decode(data); }
};

// Defines both forms, which encode different values, so the received value
// shows which form serialized it.
template <class T> struct BothFormsSerializer {
  static constexpr std::string_view encoding = "count.v1";

  static void serialize(const T& value, ByteSink& sink) { SinkSerializer<T>::serialize(value, sink); }
  static auto serialize([[maybe_unused]] const T& value) -> std::vector<std::byte> {
    return VectorSerializer<T>::serialize(unsent_value);
  }
  static auto deserialize(std::span<const std::byte> data) -> T { return decode(data); }
};

// Converts, but in neither form a port accepts.
template <class T> struct NeitherFormSerializer {
  static constexpr std::string_view encoding = "count.v1";

  static auto serialize(const T& value) -> std::array<std::byte, sizeof(Count)> { return encode(value); }
  static auto deserialize(std::span<const std::byte> data) -> T { return decode(data); }
};

static_assert(IsSerializer<SinkSerializer<Count>, Count>);
static_assert(IsSerializer<PiecewiseSinkSerializer<Count>, Count>);
static_assert(IsSerializer<LendingSerializer<Count>, Count>);
static_assert(IsSerializer<VectorSerializer<Count>, Count>);
static_assert(IsSerializer<BothFormsSerializer<Count>, Count>);
static_assert(!IsSerializer<NeitherFormSerializer<Count>, Count>);

// The value every test sends. Each of its bytes differs from the others, so a
// serializer that reorders or drops bytes changes the received value.
constexpr Count sent_value{0x0123456789ABCDEF};

// Sends sent_value on its output at startup.
template <template <class> class Serializer> class Producer final : public Node {
public:
  using Node::Node;

  [[nodiscard]] auto output_uid() const noexcept -> std::uint64_t { return output_.uid(); }

private:
  OutputPort<Count, Serializer> output_{"output", context()};

  class Send final : public Reaction<Producer> {
    using Reaction<Producer>::Reaction;
    BaseReaction::Trigger<void> startup_{this->self().startup(), this->context()};
    BaseReaction::PortEffect<Count> output_{this->self().output_, this->context()};
    void handler() final { output_.set(sent_value); }
  };

  void assemble() final { add_reaction<Send>("send"); }
};

// Records the value arriving at its input.
template <template <class> class Serializer> class Consumer final : public Node {
public:
  using Node::Node;

  [[nodiscard]] auto input_uid() const noexcept -> std::uint64_t { return input_.uid(); }
  [[nodiscard]] auto received() const noexcept -> std::optional<Count> { return received_; }

private:
  std::optional<Count> received_;
  InputPort<Count, Serializer> input_{"input", context()};

  class Receive final : public Reaction<Consumer> {
    using Reaction<Consumer>::Reaction;
    BaseReaction::Trigger<Count> input_{this->self().input_, this->context()};
    void handler() final { this->self().received_ = *input_.get(); }
  };

  void assemble() final { add_reaction<Receive>("receive"); }
};

// Sends sent_value from a producer to a consumer across a crossing whose ports
// both carry Serializer, and returns the value the consumer received.
template <template <class> class Serializer> auto send_across_crossing() -> std::optional<Count> {
  backend::Engine engine{};
  // The nodes are declared after the engine, so they are destroyed first: a
  // node's destruction still calls into the engine.
  const std::unique_ptr<abi::Node> producer_node{detail::create_node<Producer<Serializer>>("producer", &engine.abi())};
  const std::unique_ptr<abi::Node> consumer_node{detail::create_node<Consumer<Serializer>>("consumer", &engine.abi())};
  const auto& producer = dynamic_cast<const Producer<Serializer>&>(*producer_node);
  const auto& consumer = dynamic_cast<const Consumer<Serializer>&>(*consumer_node);

  engine.add_cross_boundary_connection(producer.output_uid(), consumer.input_uid(), core::BoundaryCrossing::Complete);
  engine.assemble();
  EXPECT_TRUE(engine.validate().empty());
  engine.run(std::make_unique<runtime::default_::DefaultRuntime>(), runtime::ExecutionProperties{});
  return consumer.received();
}

} // namespace

TEST(serializers, SinkFormRoundTripsAcrossACrossing) { EXPECT_EQ(send_across_crossing<SinkSerializer>(), sent_value); }

TEST(serializers, SinkFormWritingInSeveralPiecesRoundTrips) {
  EXPECT_EQ(send_across_crossing<PiecewiseSinkSerializer>(), sent_value);
}

TEST(serializers, SerializerDefiningBothFormsSerializesThroughItsSinkForm) {
  EXPECT_EQ(send_across_crossing<BothFormsSerializer>(), sent_value);
}

TEST(serializers, LendingTheExactSizeRoundTrips) { EXPECT_EQ(send_across_crossing<LendingSerializer>(), sent_value); }

TEST(serializers, AFillTakingTheSpanAsAnRvalueReferenceRoundTrips) {
  EXPECT_EQ(send_across_crossing<RvalueFillLendingSerializer>(), sent_value);
}

TEST(serializers, LendingAnUpperBoundAppendsOnlyTheBytesCommitted) {
  EXPECT_EQ(send_across_crossing<UpperBoundLendingSerializer>(), sent_value);
}

TEST(serializers, WritesAndLendsAppendInCallOrder) {
  EXPECT_EQ(send_across_crossing<WritingAndLendingSerializer>(), sent_value);
}

TEST(serializers, AFillThatThrowsAppendsNothingAndAWriteMayFollow) {
  EXPECT_EQ(send_across_crossing<ThrowingFillSerializer>(), sent_value);
}

TEST(serializers, AFillReturningMoreThanTheSpanThrowsAndAppendsNothing) {
  EXPECT_EQ(send_across_crossing<OvercountingFillSerializer>(), sent_value);
}

TEST(serializers, ALendLargerThanAnyMessageThrowsAndAppendsNothing) {
  EXPECT_EQ(send_across_crossing<OversizedLendingSerializer>(), sent_value);
}

TEST(serializers, VectorFormRoundTripsAcrossACrossing) {
  EXPECT_EQ(send_across_crossing<VectorSerializer>(), sent_value);
}

} // namespace xronos::sdk::test
