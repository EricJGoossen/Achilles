// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// Definitions for algorithms/euler/euler_ops.hpp.

#include "algorithms/euler/euler_ops.hpp"

#include "algorithms/sim_types.hpp"

namespace achilles::algorithms::euler {

void IntegrateVelocityOp::operator()(const Acceleration& qdd, Velocity* qd_out)
    const {
  *qd_out += qdd.Integrate(dt_);
}

void IntegratePositionOp::operator()(
    const MotionSubspace& S, const Velocity& qd, Transform* x_joint_out
) const {
  Velocity qd_spatial = S * qd;
  *x_joint_out *= Transform::Exp(qd_spatial * dt_);
  // See Transform::NormalizeRotationInPlace's own comment -- this is the
  // one place a joint's own rotation accumulates via repeated composition
  // across ticks, so it's the one place drift can actually build up.
  x_joint_out->NormalizeRotationInPlace();
}

}  // namespace achilles::algorithms::euler
