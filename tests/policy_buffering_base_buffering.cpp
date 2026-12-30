// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// The concept archetypes for policy/buffering/base_buffering.hpp, checked
// against their concepts and the real policies. Compile-time only.
#include <cstddef>

#include "policy/buffering/base_buffering.hpp"
#include "policy/buffering/double_buffering.hpp"
#include "policy/buffering/single_buffering.hpp"

using achilles::policy::buffering::BufferingPolicyLike;
using achilles::policy::buffering::BufferParity;
using achilles::policy::buffering::BufferSide;
using achilles::policy::buffering::DoubleBuffering;
using achilles::policy::buffering::GroupBufferedLike;
using achilles::policy::buffering::SingleBuffering;

namespace {

struct Group;
using Reader = DoubleBuffering<Group, BufferSide::kRead>;
using Writer = DoubleBuffering<Group, BufferSide::kWrite>;

// Exactly what BufferingPolicyLike requires. Nothing else.
struct BufferingPolicyArchetype {
  static constexpr std::size_t kBlockCount = 1;
  static std::size_t
  ReadOffset(const BufferParity* /*parity*/, std::size_t /*n*/) {
    return 0;
  }
  static void Replicate(std::byte* /*region*/, std::size_t /*n*/) {}
};
static_assert(BufferingPolicyLike<BufferingPolicyArchetype>);
static_assert(BufferingPolicyLike<SingleBuffering>);
static_assert(BufferingPolicyLike<Reader>);
static_assert(BufferingPolicyLike<Writer>);
static_assert(!BufferingPolicyLike<int>);
static_assert(GroupBufferedLike<Reader>);
static_assert(!GroupBufferedLike<SingleBuffering>);

// Exactly what GroupBufferedLike requires: the group it belongs to.
struct GroupBufferedArchetype {
  using BufferGroup = Group;
};
static_assert(GroupBufferedLike<GroupBufferedArchetype>);

}  // namespace
