// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Checks algorithms/attachment_kinds/attachment_kinds.hpp: every kind is
// hosted once, sensors before actuators, each record tagged with its kind at
// no cost, and the filters SegmentOps uses tell kinds apart. Compile-time
// only.
#include <type_traits>

#include "algorithms/attachment_kinds/attachment_kinds.hpp"
#include "domain/actuation/dc_motor.hpp"
#include "domain/sensing/encoder.hpp"
#include "domain/sensing/lidar.hpp"
#include "util/tmp.hpp"

using achilles::algorithms::attachment_kinds::ActuatorKinds;
using achilles::algorithms::attachment_kinds::AttachmentKinds;
using achilles::algorithms::attachment_kinds::IsActuator;
using achilles::algorithms::attachment_kinds::IsSensor;
using achilles::algorithms::attachment_kinds::KindRecord;
using achilles::algorithms::attachment_kinds::ScansScene;
using achilles::algorithms::attachment_kinds::SensorKinds;
using achilles::domain::actuation::DcMotor;
using achilles::domain::sensing::Encoder;
using achilles::domain::sensing::Lidar;

static_assert(std::is_same_v<
              AttachmentKinds,
              achilles::util::ConcatT<SensorKinds, ActuatorKinds>>);
static_assert(std::is_same_v<
              achilles::util::UniqueT<AttachmentKinds>,
              AttachmentKinds>);

// A record costs exactly its value, tag and all.
static_assert(
    sizeof(KindRecord<Encoder, Encoder::State>) == sizeof(Encoder::State)
);

// The filters: a lidar scans and senses, an encoder senses, a motor drives.
static_assert(ScansScene<Lidar>::value);
static_assert(IsSensor<Lidar>::value);
static_assert(!ScansScene<Encoder>::value);
static_assert(IsSensor<Encoder>::value);
static_assert(IsActuator<DcMotor>::value);
static_assert(!IsSensor<DcMotor>::value);
