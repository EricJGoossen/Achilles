// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Checks algorithms/registry.hpp: every Algorithm is hosted once, ABA first so
// it carves the slots the others share, and the attachments last, since
// their inputs are everyone else's. Compile-time only.
#include <type_traits>

#include "algorithms/aba/aba_data.hpp"
#include "algorithms/attachment/attachment_data.hpp"
#include "algorithms/broad_phase/broad_phase_data.hpp"
#include "algorithms/narrow_phase/narrow_phase_data.hpp"
#include "algorithms/registry.hpp"
#include "engine/context/sim_context.hpp"
#include "util/tmp.hpp"

using achilles::algorithms::RegisteredAlgorithms;
using achilles::algorithms::RegisteredSimContext;
using achilles::algorithms::aba::ABAAlgorithm;
using achilles::algorithms::attachment::AttachmentAlgorithm;
using achilles::algorithms::broad_phase::BroadPhaseAlgorithm;
using achilles::algorithms::narrow_phase::NarrowPhaseAlgorithm;
using achilles::util::kIndexOfV;
using achilles::util::kSizeV;

static_assert(std::is_same_v<
              achilles::util::UniqueT<RegisteredAlgorithms>,
              RegisteredAlgorithms>);
static_assert(kIndexOfV<ABAAlgorithm, RegisteredAlgorithms> == 0);
static_assert(kIndexOfV<BroadPhaseAlgorithm, RegisteredAlgorithms> < kIndexOfV<NarrowPhaseAlgorithm, RegisteredAlgorithms>);
static_assert(
    kIndexOfV<AttachmentAlgorithm, RegisteredAlgorithms> ==
    kSizeV<RegisteredAlgorithms> - 1
);
static_assert(achilles::engine::context::SimContextLike<RegisteredSimContext>);
