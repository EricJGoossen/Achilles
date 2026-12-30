// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Maps each joint to its sorted row and back.

#pragma once

#include <cassert>
#include <cstddef>
#include <span>

#include "domain/layout/joint_records.hpp"

namespace achilles::domain::layout {

// Where every joint lives, the twin of JointTopology (each row's parent): maps
// a real joint -- its global instance and local index -- to the sorted row
// its ordering placed it at, and back. Rows no joint holds are padding. A
// view over arrays it doesn't own (OrderingPlan builds them; SimAllocator
// copies them into the arena), so it's trivially copyable.
// Example: std::size_t row = layout.ToSorted(instance, joint);
class JointLayout {
 private:
  // Marks a padding row's entry in `joints`.
  static constexpr std::size_t kNoInstance = kNoParent;

 public:
  // A layout over the three arrays an ordering plan holds.
  //
  // instance_offsets: where each global instance's joints start in
  //   `sorted_rows`, plus a final end offset.
  // sorted_rows: one sorted row per real joint.
  // joints: one entry per padded row: the joint there, or {kNoInstance,
  //   kNoInstance} for padding.
  // Requires: instance_offsets ends at sorted_rows.size().
  // Example: JointLayout layout(offsets, plan.sorted_rows, plan.joints);
  JointLayout(
      std::span<const std::size_t> instance_offsets,
      std::span<const std::size_t> sorted_rows,
      std::span<const JointRef> joints
  )
      : instance_offsets_(instance_offsets),
        sorted_rows_(sorted_rows),
        joints_(joints) {
    assert(
        !instance_offsets_.empty() &&
        instance_offsets_.back() == sorted_rows_.size() &&
        "JointLayout: instance_offsets must end at sorted_rows.size()."
    );
  }

  // The row a real joint sits at: ToPhysical's inverse.
  //
  // instance: the global instance.
  // joint: the joint, local to its archetype.
  // Returns: its sorted row.
  // Requires: a real instance and joint.
  // Example: std::size_t row = layout.ToSorted(2, 0);
  std::size_t ToSorted(std::size_t instance, std::size_t joint) const {
    assert(instance + 1 < instance_offsets_.size());
    std::size_t first = instance_offsets_[instance];
    assert(first + joint < instance_offsets_[instance + 1]);
    return sorted_rows_[first + joint];
  }
  // The joint at `row`, or {kNoInstance, kNoInstance} for padding: ToSorted's
  // inverse on real rows.
  //
  // row: a padded row.
  // Returns: the joint there.
  // Example: JointRef joint = layout.ToPhysical(row);
  JointRef ToPhysical(std::size_t row) const { return joints_[row]; }

  // Whether no real joint sits at `row`.
  //
  // row: a padded row.
  // Returns: true for padding.
  // Example: if (layout.IsPadding(row)) { ... }
  bool IsPadding(std::size_t row) const {
    return joints_[row].instance_index == kNoInstance;
  }

  // Real plus padding rows, excluding the reserved base row.
  std::size_t PaddedSize() const { return joints_.size(); }

  // The row every root instance's root joint, and every padding row, names as
  // its parent: one past the last padded row.
  std::size_t BaseRowIndex() const { return PaddedSize(); }

  // How many global instances there are.
  std::size_t InstanceCount() const { return instance_offsets_.size() - 1; }

  // Where each instance's joints begin among the sorted entries, then their
  // total: instance i's are [offsets[i], offsets[i + 1]). A list ordering
  // numbers list k as instance k, so for it these are its segments
  // (domain::topology::SegmentedTopology).
  //
  // Returns: InstanceCount() + 1 offsets.
  // Example: auto offsets = layout.InstanceOffsets();
  std::span<const std::size_t> InstanceOffsets() const {
    return instance_offsets_;
  }

 private:
  std::span<const std::size_t> instance_offsets_;  // per instance, then end
  std::span<const std::size_t> sorted_rows_;       // per real joint
  std::span<const JointRef> joints_;               // per padded row
};

}  // namespace achilles::domain::layout
