// The concept archetype for policy/ordering/list_ordering.hpp, checked
// against its concept. Compile-time only; ListOrdering's behavior is tested
// with the other orderings (policy_ordering_base_ordering.cpp).
#include <string_view>

#include "policy/ordering/list_ordering.hpp"

using achilles::policy::ordering::ListTagLike;

namespace {

// Exactly what ListTagLike requires: a list name.
struct ListTagArchetype {
  static constexpr std::string_view kListName = "list";
};
static_assert(ListTagLike<ListTagArchetype>);
static_assert(!ListTagLike<int>);

}  // namespace
