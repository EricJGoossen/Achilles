// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Checks algorithms/attachment/attachment_data.hpp: the output is one
// double-buffered block seen from both sides, and every input field is its
// source's own block. Compile-time only.
#include <type_traits>

#include "algorithms/attachment/attachment_data.hpp"
#include "algorithms/clock/clock_data.hpp"
#include "algorithms/shared_slots.hpp"
#include "policy/buffering/base_buffering.hpp"
#include "policy/buffering/double_buffering.hpp"
#include "support/shared_block.hpp"

using achilles::algorithms::AttachmentOutputSlot;
using achilles::algorithms::attachment::AttachmentField;
using achilles::algorithms::attachment::AttachmentFieldTraits;
using achilles::algorithms::clock::ClockField;
using achilles::algorithms::clock::ClockFieldTraits;
using achilles::policy::buffering::BufferSide;
using achilles::policy::buffering::DoubleBuffering;
using achilles::test_support::SameBlock;

// The sim writes kOutput; the user reads kPublished, the other half.
static_assert(std::is_same_v<
              AttachmentFieldTraits<AttachmentField::kOutput>::Buffering,
              DoubleBuffering<AttachmentOutputSlot, BufferSide::kWrite>>);
static_assert(std::is_same_v<
              AttachmentFieldTraits<AttachmentField::kPublished>::Buffering,
              DoubleBuffering<AttachmentOutputSlot, BufferSide::kRead>>);

// The first input, the clock every attachment reads, is the clock's block.
static_assert(SameBlock<
              AttachmentField,
              AttachmentFieldTraits,
              AttachmentField::kFirstInput,
              ClockField,
              ClockFieldTraits,
              ClockField::kClock>::value);
