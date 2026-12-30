// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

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

// The attachments' fields: every sensor's and actuator's own records, each
// body's look for cameras, and one field per input quantity, aliasing its
// source's block.
enum class AttachmentField : std::uint8_t {
  kConfig,     // each attachment itself
  kCommand,    // its kind's Command, the caller's latest
  kState,      // its kind's State
  kOutput,     // what the Read and Drive passes write
  kPublished,  // the last complete output, what the user reads
  // How each body looks, from the .arow -- per joint, read by a camera at
  // every body (quantity::Visual*, OwnInput):
  kVisualPose,     // the seen shape's frame, in the body's
  kVisualExtents,  // its half-extents, m, or zero to be unseen
  kVisualColor,    // rgb in [0, 1]; zero lets the camera pick one
  kVisualShape,    // which shape, a domain::geometry::VisualShape code
  kFirstInput,  // then one per AttachmentInputs entry, read at the mount joint
                // or, by a scanning kind, at every body

  kCount = kFirstInput + util::kSizeV<attachment_kinds::AttachmentInputs>
};
static_assert(engine::spec::FieldEnumLike<AttachmentField>);

// How each AttachmentField is stored (the specializations below).
// Example: AttachmentFieldTraits<AttachmentField::kOutput>::Buffering
template <AttachmentField F>
struct AttachmentFieldTraits;

// Each attachment itself. The record type differs per kind, so the record
// fields use SegmentedLayout: each kind's rows take its own record's size.
// Example: auto config = view.Field<AttachmentField::kConfig>();
template <>
struct AttachmentFieldTraits<AttachmentField::kConfig> {
  using Assembler = util::ApplyT<
      engine::assembly::LeafAssembler,
      attachment_kinds::AttachmentKinds>;
  using Ordering = attachment_kinds::AttachmentOrdering;
  using Layout = policy::layout::SegmentedLayout;
};
// Each attachment's latest Command from the caller.
// Example: auto command = view.Field<AttachmentField::kCommand>();
template <>
struct AttachmentFieldTraits<AttachmentField::kCommand> {
  using Assembler = util::ApplyT<
      engine::assembly::LeafAssembler,
      attachment_kinds::AttachmentCommands>;
  using Ordering = attachment_kinds::AttachmentOrdering;
  using Layout = policy::layout::SegmentedLayout;
};
// Each attachment's State.
// Example: auto state = view.Field<AttachmentField::kState>();
template <>
struct AttachmentFieldTraits<AttachmentField::kState> {
  using Assembler = util::ApplyT<
      engine::assembly::LeafAssembler,
      attachment_kinds::AttachmentStates>;
  using Ordering = attachment_kinds::AttachmentOrdering;
  using Layout = policy::layout::SegmentedLayout;
};
// The sim's side of the output, the only double-buffered record, since it's
// what the user is handed. ReadStep flips it into kPublished once its passes
// are done.
// Example: auto output = view.Field<AttachmentField::kOutput>();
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
// The user's side: the last complete output, read between ticks, and carried
// forward by the passes when no output is due.
// Example: auto published = view.Field<AttachmentField::kPublished>();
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
// Each body's seen shape frame, loaded; nothing writes it.
// Example: auto pose = view.Field<AttachmentField::kVisualPose>();
template <>
struct AttachmentFieldTraits<AttachmentField::kVisualPose> {
  using Assembler = algorithms::TransformAssembler<ScalarOperationT>;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
  static constexpr std::string_view kName = "visual_pose";
};
// Each body's seen half-extents, loaded.
// Example: auto extents = view.Field<AttachmentField::kVisualExtents>();
template <>
struct AttachmentFieldTraits<AttachmentField::kVisualExtents> {
  using Assembler = algorithms::Vector3Assembler<ScalarOperationT>;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
  static constexpr std::string_view kName = "visual_extents";
};
// Each body's seen color, loaded.
// Example: auto color = view.Field<AttachmentField::kVisualColor>();
template <>
struct AttachmentFieldTraits<AttachmentField::kVisualColor> {
  using Assembler = algorithms::Vector3Assembler<ScalarOperationT>;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
  static constexpr std::string_view kName = "visual_color";
};
// Each body's seen shape code, loaded.
// Example: auto shape = view.Field<AttachmentField::kVisualShape>();
template <>
struct AttachmentFieldTraits<AttachmentField::kVisualShape> {
  using Assembler = algorithms::ScalarAssembler<ScalarOperationT>;
  using Ordering = policy::ordering::TopologicalOrdering;
  using Layout = policy::layout::PlanarLayout;
  static constexpr std::string_view kName = "visual_shape";
};
// An input's source field exactly as its Algorithm declared it, through the
// same SharedAs slot, so it's the source's block, minus any kName.
// Example: auto x_world = view.Field<AttachmentField::kFirstInput>();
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

// The attachments' View.
using AttachmentView =
    engine::view::ViewFactory<AttachmentField, AttachmentFieldTraits>;
static_assert(engine::spec::ViewLike<AttachmentView, AttachmentField>);

// The attachments, as hosted (registry.hpp).
using AttachmentAlgorithm =
    engine::Algorithm<AttachmentField, AttachmentFieldTraits>;
static_assert(engine::AlgorithmLike<AttachmentAlgorithm>);

}  // namespace achilles::algorithms::attachment
