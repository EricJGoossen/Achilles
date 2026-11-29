// Copyright (c) 2026 Eric J. Goossen
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

#include "algorithms/vi/vi_ops.hpp"

#include "algorithms/conventions.hpp"

namespace achilles::algorithms::vi {

void IntegrateVelocityOp::operator()(const Acceleration& qdd, Velocity* qd_out)
    const {
  *qd_out += qdd.Integrate(dt_);
}

}  // namespace achilles::algorithms::vi