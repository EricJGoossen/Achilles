// The concept archetype for policy/source/base_source.hpp, checked against
// its concept. Compile-time only.
#include "policy/source/base_source.hpp"

using achilles::policy::source::SourceLike;

namespace {

// Exactly what SourceLike requires: an empty type saying whether it
// batches.
struct SourceArchetype {
  static constexpr bool kBatchable = false;
};
static_assert(SourceLike<SourceArchetype>);
static_assert(!SourceLike<int>);

}  // namespace
