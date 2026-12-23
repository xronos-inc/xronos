// SPDX-FileCopyrightText: Copyright (c) Xronos Inc.
// SPDX-License-Identifier: BSD-3-Clause

#ifndef XRONOS_ABI_NODE_HH
#define XRONOS_ABI_NODE_HH

#include <cstdint>

// Included for its compile-time toolchain checks: every translation unit
// that touches the ABI must satisfy the contract.
#include "xronos/abi/contract.hh" // IWYU pragma: keep
#include "xronos/abi/types.hh"

// The contract between a node module (a `.so` registered with
// XRONOS_REGISTER_NODE) and the host that loads and runs it (`xronos run`).
// This header is the ENTIRE node/host contract: everything else the two
// sides exchange crosses through the interfaces in backend.hh, and all
// SDK-level types (Context, reactors, ...) remain private to each side's
// own compilation.
//
// The host's protocol: dlopen the module, resolve the three entry points
// (the descriptor and both creators), read the descriptor, apply the
// version gate (accept iff same major and host minor >= module minor --
// see version.hh) BEFORE calling anything else the module defines, resolve
// the node name (an explicit override, or the descriptor's default), then
// create the node against a `Backend` the host keeps alive for the node's
// whole lifetime -- at the top level, or under a host reactor named by its
// uid. Everything else the node needs -- including the hot-path lookup
// surface once a run is prepared -- is reachable from the backend (see
// backend.hh).

namespace xronos::abi::inline v2 {

class Backend;

// Compatibility information a node module advertises, returned by the
// `xronos_node_descriptor` entry point and read by the host before anything
// node-defined executes.
//
// The first two fields carry the version gate itself and are therefore read
// BEFORE the gate: they are frozen forever, across all major versions.
// Everything after them is only read once the gate has passed and follows
// the ordinary append-only growth rule. A host reads a field appended in
// minor version N only from a descriptor whose `abi_version_minor` is at
// least N, because an older module's descriptor ends before that field.
struct NodeDescriptor {
  // ABI major/minor version the module was compiled against; the gate.
  std::uint32_t abi_version_major;
  std::uint32_t abi_version_minor;
  // SDK package version the module was compiled against; diagnostics only.
  const char* sdk_version;
  // The node's default name, applied by the host when no override is given.
  const char* default_name;
};

// Pins the layout of `NodeDescriptor` as a tripwire against accidental
// repacking; append-only growth updates these alongside the minor version
// bump.
// NOLINTBEGIN(*-magic-numbers)
static_assert(sizeof(NodeDescriptor) == 24);
static_assert(alignof(NodeDescriptor) == 8);
// NOLINTEND(*-magic-numbers)

// The host's handle on a created node: opaque, owned by the host, destroyed
// with plain `delete` (safe across `.so` boundaries on Linux, see
// backend.hh). Everything the host needs to know about the node beyond its
// lifetime -- its name, its version -- comes from the descriptor and the
// host's own name resolution, so no further operations are needed.
class Node {
public:
  Node() = default;
  virtual ~Node() = default;
  Node(const Node&) = delete;
  Node(Node&&) = delete;
  auto operator=(const Node&) & -> Node& = delete;
  auto operator=(Node&&) & -> Node& = delete;
};

} // namespace xronos::abi::inline v2

// The entry points of a node module. A well-formed node module defines all
// three. The host calls `xronos_create_top_level_node` to create a top-level
// node and `xronos_create_node` to create a node under a host reactor,
// mirroring the backend's `register_top_level_reactor` and `register_reactor`.
//
// The declarations carry default visibility, so a definition that omits the
// attribute still exports its entry point from a node module built with
// hidden visibility. The creators are not noexcept, because an exception
// thrown by a creator propagates to the host.
// codeql::misra_deviation_begin(xronos-entry-point-exported-from-shared-library)
extern "C" {

// Returns the node module's descriptor, which has static storage duration. A
// well-formed node module never returns null.
__attribute__((visibility("default"))) auto xronos_node_descriptor() -> const xronos::abi::NodeDescriptor*;

// Constructs the registered node under the host reactor `parent` and transfers
// ownership of it to the host. `name` is the host-resolved name and is never
// null or empty. `backend` is never null and outlives the node. `parent` is a
// uid the host obtained from the same backend.
__attribute__((visibility("default"))) auto xronos_create_node(const char* name, xronos::abi::Backend* backend,
                                                               xronos::abi::ElementUid parent) -> xronos::abi::Node*;

// Constructs the registered node at the top level and transfers ownership of
// it to the host. `name` and `backend` are as for `xronos_create_node`.
__attribute__((visibility("default"))) auto xronos_create_top_level_node(const char* name,
                                                                         xronos::abi::Backend* backend)
    -> xronos::abi::Node*;

} // extern "C"
// codeql::misra_deviation_end(xronos-entry-point-exported-from-shared-library)

namespace xronos::abi::inline v2 {

inline constexpr const char* node_descriptor_symbol_name = "xronos_node_descriptor";
inline constexpr const char* create_node_symbol_name = "xronos_create_node";
inline constexpr const char* create_top_level_node_symbol_name = "xronos_create_top_level_node";
using NodeDescriptorFunction = decltype(&xronos_node_descriptor);
using CreateNodeFunction = decltype(&xronos_create_node);
using CreateTopLevelNodeFunction = decltype(&xronos_create_top_level_node);

} // namespace xronos::abi::inline v2

#endif // XRONOS_ABI_NODE_HH
