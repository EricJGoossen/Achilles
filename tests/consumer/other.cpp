// The second translation unit: including the facade here too is the test.
#include <stdexcept>

#include "interface/simulation.hpp"

bool StepUninitialized(achilles::interface::Simulation& sim) {
  try {
    sim.Step(0.01F);
  } catch (const std::runtime_error&) {
    return false;
  }
  return true;
}
