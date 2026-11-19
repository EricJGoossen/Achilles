// The attachment algorithm: its fields, their traits and its view.

#pragma once

#include <cstddef>
#include <cstdint>
#include <string_view>
#include <tuple>
#include <type_traits>

#include "algorithms/attachment_kinds/attachment_bindings.hpp"
#include "algorithms/attachment_kinds/attachment_kinds.hpp"
#include "algorithms/shared_slots.hpp"
#include "algorithms/sim_types.hpp"
#include "domain/attachment/attachment.hpp"
#include "domain/attachment/sim_quantities.hpp"
#include "domain/math/scalar.hpp"
#include "domain/math/vector3.hpp"
#include "domain/spatial/transform.hpp"
#include "engine/algorithm.hpp"
#include "engine/assembly/assembler.hpp"
#include "engine/spec/field_contract.hpp"
#include "engine/spec/view_contract.hpp"
#include "engine/view/view_factory.hpp"
#include "policy/buffering/base_buffering.hpp"
#include "policy/buffering/double_buffering.hpp"
#include "policy/buffering/single_buffering.hpp"
#include "policy/layout/base_layout.hpp"
#include "policy/layout/planar_layout.hpp"
#include "policy/layout/segmented_layout.hpp"
#include "policy/ordering/base_ordering.hpp"
#include "policy/ordering/linear_ordering.hpp"
#include "policy/ordering/list_ordering.hpp"
#include "policy/ordering/pair_ordering.hpp"
#include "policy/ordering/topological_ordering.hpp"
#include "util/tmp.hpp"

namespace achilles::algorithms::attachment {

enum class AttachmentField : std::uint8_t {
  kConfig,     // each attachment itself
  kCommand,    // its kind's Command, the caller's latest
  kState,      // its kind's State
  kOutput,     // what the Read and Drive passes write
  kPublished,  // the last complete output, what the user reads
  // How each body looks, from the .arow -- per joint, read by a camera at
  // every body (quantity::Visual*, OwnInput):
  kVisualPose,     // the seen shape's frame, in the body's own
  kVisualExtents,  // its half-extents, or zero to be unseen
  kVisualColor,    // rgb in [0, 1]; zero lets the camera pick one
  kVisualShape,    // which shape, a domain::geometry::VisualShape code
  kFirstInput,  // then one per AttachmentInputs entry, read at the mount joint
                // or, by a scanning kind, at every body

  kCount = kFirstInput + util::kSizeV<attachment_kinds::AttachmentInputs>
};
static_assert(engine::spec::FieldEnumLike<AttachmentField>);

template <AttachmentField F>
struct AttachmentFieldTraits;

// Config, command, state and output hold a different record type per kind, so
// they use SegmentedLayout: each kind's rows take exactly its own records'
// size.
template <>
struct AttachmentFieldTraits<AttachmentField::kConfig> {
  using Assembler = util::ApplyT<
      engine::assembly::LeafAssembler,
      attachment_kinds::AttachmentKinds>;
  using Ordering = attachment_kinds::AttachmentOrdering;
  using Layout = policy::layout::SegmentedLayout;
};
template <>
struct AttachmentFieldTraits<AttachmentField::kCommand> {
  using Assembler = util::ApplyT<
      engine::assembly::LeafAssembler,
      attachment_kinds::AttachmentCommands>;
  using Ordering = attachment_kinds::AttachmentOrdering;
  using Layout = policy::layout::SegmentedLayout;
};
template <>
struct AttachmentFieldTraits<AttachmentField::kState> {
  using Assembler = util::ApplyT<
      engine::assembly::LeafAssembler,
      attachment_kinds::AttachmentStates>;
  using Ordering = attachment_kinds::AttachmentOrdering;
  using Layout = policy::layout::SegmentedLayout;
};
// Only the output is double-buffered: it's the one thing handed to the
// user. This is the sim's side, the half this tick's output goes into;
// ReadStep flips the group once its passes are done, so it becomes kPublished.
template <>
struct AttachmentFieldTraits<AttachmentField::kOutput> {
  using Assembler = util::ApplyT<
      engine::assembly::LeafAssembler,
      attachment_kinds::AttachmentOutputs>;
  using SharedAs = AttachmentOutputSlot;
  using Buffering = policy::buffering::DoubleBuffering<
      AttachmentOutputSlot,
      policy::buffering::BufferSide::kWrite>;
  using Ordering = attachment_kinds::AttachmentOrdering;
  using Layout = policy::layout::SegmentedLayout;
};
// The user's side: the last complete output, read between ticks, and by the
// Read and Drive passes as the output to carry forward when none is due.
template <>
struct AttachmentFieldTraits<AttachmentField::kPublished> {
  using Assembler = util::ApplyT<
      engine::assembly::LeafAssembler,
      attachment_kinds::AttachmentOutputs>;
  using SharedAs = AttachmentOutputSlot;
  using Buffering = policy::buffering::DoubleBuffering<
      AttachmentOutputSlot,
      policy::buffering::BufferSide::kRead>;
  using Ordering = attachment_kinds::AttachmentOrdering;
  using Layout = policy::layout::SegmentedLayout;
};
// The visual fields are one value per joint, loaded from the .arow under their
// kName; nothing writes them after.
template <>
struct AttachmentFieldTraits<AttachmentField::kVisualPose> {
  using Assembler = algorithms::TransformAssembler<ScalarOperationT>;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
  static constexpr std::string_view kName = "visual_pose";
};
template <>
struct AttachmentFieldTraits<AttachmentField::kVisualExtents> {
  using Assembler = algorithms::Vector3Assembler<ScalarOperationT>;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
  static constexpr std::string_view kName = "visual_extents";
};
template <>
struct AttachmentFieldTraits<AttachmentField::kVisualColor> {
  using Assembler = algorithms::Vector3Assembler<ScalarOperationT>;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
  static constexpr std::string_view kName = "visual_color";
};
template <>
struct AttachmentFieldTraits<AttachmentField::kVisualShape> {
  using Assembler = algorithms::ScalarAssembler<ScalarOperationT>;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
  static constexpr std::string_view kName = "visual_shape";
};
// An input's source field, exactly as its own Algorithm declared it -- the
// same SharedAs slot, so this is the source's block, not a copy -- minus
// any kName (the source already populates it).
template <AttachmentField F>
  requires(F >= AttachmentField::kFirstInput && F < AttachmentField::kCount)
struct AttachmentFieldTraits<F> {
  using Source = attachment_kinds::InputSource<std::tuple_element_t<
      static_cast<std::size_t>(F) -
          static_cast<std::size_t>(AttachmentField::kFirstInput),
      util::ToTupleT<attachment_kinds::AttachmentInputs>>>;
  using Assembler = typename Source::Type::Assembler;
  using SharedAs = typename Source::Type::SharedAs;
  using Ordering = typename Source::Ordering;
  using Indexing = typename Source::Indexing;
  using Buffering = typename Source::Buffering;
  using Layout = typename Source::Layout;
};
static_assert(engine::spec::
                  FieldTraitsLike<AttachmentField, AttachmentFieldTraits>);

using AttachmentView =
    engine::view::ViewFactory<AttachmentField, AttachmentFieldTraits>;
static_assert(engine::spec::ViewLike<AttachmentView, AttachmentField>);

using AttachmentAlgorithm =
    engine::Algorithm<AttachmentField, AttachmentFieldTraits>;
static_assert(engine::AlgorithmLike<AttachmentAlgorithm>);

}  // namespace achilles::algorithms::attachment
